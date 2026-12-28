"""Phase 6: Deterministic simulation benchmarking, algorithm comparison, and CSV/JSON exports."""
from __future__ import annotations

import csv
import io
import json
import threading
import time
import uuid
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from .coordinator import FleetCoordinator
from .dispatch import OrderRequest, RobotState
from .facility_model import load_facility
from .order_service import OrderService
from .sim import LiveSimController
from .twin_benchmark_analytics import (
    DigitalTwinCollector,
    compute_performance_metrics,
    detect_bottlenecks,
)
from .twin_core import DEFAULT_ROBOT_CAPS

ROOT = Path(__file__).resolve().parents[3]


@dataclass(frozen=True)
class BenchmarkConfig:
    """Configuration for one reproducible digital-twin simulation benchmark."""

    name: str = "baseline"
    facility_path: str = "facilities/warehouse_ref.yaml"
    robot_count: int = 4
    task_count: int = 8
    allocation_algorithm: str = "weighted_intelligent"  # weighted_intelligent | baseline_nearest
    routing_algorithm: str = "astar"  # astar | dijkstra | congestion_astar
    charging_strategy: str = "proactive"  # proactive | reactive_low | disabled
    traffic_strategy: str = "deadlock_avoidance"  # deadlock_avoidance | fifo_basic
    sim_dt_s: float = 0.25
    max_sim_time_s: float = 180.0
    seed: int = 42

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _resolve_facility_path(raw_path: str) -> Path:
    p = Path(raw_path)
    if p.is_file():
        return p
    candidate = (ROOT / raw_path).resolve()
    try:
        candidate.relative_to(ROOT.resolve())
    except ValueError as exc:
        raise ValueError(f"facility_path escapes repository root: {raw_path!r}") from exc
    if not candidate.is_file():
        raise ValueError(f"facility_path not found: {raw_path!r}")
    return candidate


def _station_pairs(facility: Any) -> list[tuple[str, str]]:
    pickups = sorted(n.id for n in facility.nodes.values() if n.node_type == "pickup")
    dropoffs = sorted(n.id for n in facility.nodes.values() if n.node_type == "dropoff")
    if not pickups or not dropoffs:
        all_nodes = sorted(facility.nodes)
        if len(all_nodes) < 2:
            raise ValueError("facility must contain at least 2 nodes")
        return [(all_nodes[0], all_nodes[-1])]
    pairs: list[tuple[str, str]] = []
    for i in range(max(len(pickups), len(dropoffs))):
        pairs.append((pickups[i % len(pickups)], dropoffs[i % len(dropoffs)]))
    return pairs


def run_simulation_benchmark(config: BenchmarkConfig) -> dict[str, Any]:
    """Run one deterministic simulation benchmark and return a full report with KPIs & bottlenecks."""
    t_wall0 = time.perf_counter()
    fac_path = _resolve_facility_path(config.facility_path)
    facility = load_facility(fac_path)

    spawns = sorted(facility.nodes.values(), key=lambda n: (0 if n.node_type == "charging" else 1, n.id))
    robot_count = max(1, min(24, int(config.robot_count)))
    robots: dict[str, RobotState] = {}
    for i in range(robot_count):
        rid = f"amr_{i + 1:02d}"
        # Deterministic small battery offset so charging strategies differentiate cleanly.
        bat = max(0.35, 0.92 - (i % 3) * 0.12)
        robots[rid] = RobotState(
            robot_id=rid,
            at_node=spawns[i % len(spawns)].id,
            capabilities=dict(DEFAULT_ROBOT_CAPS),
            available=True,
            battery=bat,
        )

    resolve_deadlocks = config.traffic_strategy != "fifo_basic"
    avoid_occupied = config.traffic_strategy == "deadlock_avoidance"
    coord = FleetCoordinator(facility, robots, avoid_occupied_nodes=avoid_occupied)
    if config.charging_strategy == "disabled":
        coord.charge_threshold = 0.0
    elif config.charging_strategy == "reactive_low":
        coord.charge_threshold = 0.20
    else:
        coord.charge_threshold = 0.35

    sim = LiveSimController(coord, dt=config.sim_dt_s, speed=1.0, resolve_deadlocks=resolve_deadlocks)
    svc = OrderService(facility, coord, clock=sim.clock, sim_controller=sim)
    sim.attach_service(svc)
    if hasattr(svc, "twin") and svc.twin is not None:
        try:
            svc.twin.set_routing_algorithm(config.routing_algorithm)
        except ValueError:
            pass

    pairs = _station_pairs(facility)
    task_count = max(1, min(200, int(config.task_count)))
    for idx in range(task_count):
        pu, do = pairs[(idx + config.seed) % len(pairs)]
        coord.submit(
            OrderRequest(
                order_id=f"bench-{idx + 1:04d}",
                idempotency_key=f"bench:{config.name}:{idx + 1:04d}",
                task_type="move_pallet",
                required_capabilities=("navigation.autonomous", "traffic.route_following"),
                pickup_node=pu,
                dropoff_node=do,
                priority=1 + (idx % 3),
            )
        )

    collector = DigitalTwinCollector()
    steps = max(1, int(config.max_sim_time_s / max(0.05, config.sim_dt_s)))
    for step in range(steps):
        sim.step_once()
        if step % 4 == 0:
            collector.record_tick(svc)
        an_now = coord.analytics()
        done_now = int(an_now["orders"]["completed"]) + int(an_now["orders"]["failed"]) + int(an_now["orders"]["rejected"])
        if done_now >= task_count:
            break
    collector.record_tick(svc)

    metrics = compute_performance_metrics(svc, collector)
    bottlenecks = detect_bottlenecks(metrics)
    wall_ms = round((time.perf_counter() - t_wall0) * 1000.0, 2)

    return {
        "report_id": f"bench-{uuid.uuid4().hex[:10]}",
        "name": config.name,
        "configuration": config.to_dict(),
        "algorithm": f"{config.allocation_algorithm} + {config.routing_algorithm} + {config.charging_strategy} + {config.traffic_strategy}",
        "total_sim_duration_s": metrics["sim_duration_s"],
        "wall_time_ms": wall_ms,
        "robot_count": metrics["robot_count"],
        "task_count": metrics["total_tasks"],
        "completed_tasks": metrics["tasks_completed"],
        "completion_rate_pct": metrics["task_completion_rate_pct"],
        "avg_task_completion_time_s": metrics["avg_task_completion_time_s"],
        "total_throughput_per_hr": metrics["fleet_throughput_per_hr"],
        "avg_energy_consumption_wh": metrics["avg_energy_wh"],
        "total_energy_wh": metrics["total_energy_wh"],
        "robot_utilization_pct": metrics["robot_utilization_pct"],
        "failure_count": metrics["failed_tasks"],
        "avg_travel_distance_m": metrics["avg_travel_distance_m"],
        "robot_idle_time_s": metrics["robot_idle_time_s"],
        "charging_time_s": metrics["charging_time_s"],
        "waiting_time_s": metrics["waiting_time_s"],
        "congestion_events": metrics["congestion_events"],
        "bottlenecks": bottlenecks,
        "bottleneck_count": len(bottlenecks),
        "robots": metrics["robots"],
        "time_series": [
            {
                "sim_time_s": s.sim_time_s,
                "completed_tasks": s.completed_tasks,
                "active_tasks": s.active_tasks,
                "charging_robots": s.charging_robots,
                "congestion_events": s.congestion_events,
            }
            for s in collector.samples[-60:]
        ],
    }


def compare_benchmarks(configs: list[BenchmarkConfig]) -> dict[str, Any]:
    """Execute multiple benchmark configs and produce a ranked performance comparison."""
    if not configs:
        raise ValueError("at least one BenchmarkConfig is required")
    reports = [run_simulation_benchmark(c) for c in configs]
    baseline = reports[0]
    ranked = sorted(
        reports,
        key=lambda r: (
            -float(r["completion_rate_pct"]),
            -float(r["total_throughput_per_hr"]),
            float(r["avg_task_completion_time_s"]),
        ),
    )
    comparisons: list[dict[str, Any]] = []
    for idx, r in enumerate(ranked, 1):
        comparisons.append(
            {
                "rank": idx,
                "report_id": r["report_id"],
                "name": r["name"],
                "algorithm": r["algorithm"],
                "robot_count": r["robot_count"],
                "completed_tasks": r["completed_tasks"],
                "completion_rate_pct": r["completion_rate_pct"],
                "throughput_per_hr": r["total_throughput_per_hr"],
                "throughput_delta_vs_baseline": round(
                    float(r["total_throughput_per_hr"]) - float(baseline["total_throughput_per_hr"]), 2
                ),
                "avg_completion_time_s": r["avg_task_completion_time_s"],
                "avg_energy_wh": r["avg_energy_consumption_wh"],
                "utilization_pct": r["robot_utilization_pct"],
                "failure_count": r["failure_count"],
                "bottleneck_count": r["bottleneck_count"],
            }
        )
    return {
        "suite_id": f"suite-{uuid.uuid4().hex[:10]}",
        "baseline_name": baseline["name"],
        "winner_name": ranked[0]["name"],
        "comparison": comparisons,
        "reports": reports,
    }


def export_report_json(payload: dict[str, Any]) -> str:
    """Serialize a benchmark report or comparison suite as formatted JSON."""
    return json.dumps(payload, indent=2, sort_keys=False)


_CSV_FIELDS = (
    "report_id",
    "name",
    "algorithm",
    "robot_count",
    "task_count",
    "completed_tasks",
    "completion_rate_pct",
    "total_sim_duration_s",
    "avg_task_completion_time_s",
    "total_throughput_per_hr",
    "avg_energy_consumption_wh",
    "robot_utilization_pct",
    "failure_count",
    "avg_travel_distance_m",
    "robot_idle_time_s",
    "charging_time_s",
    "waiting_time_s",
    "congestion_events",
    "bottleneck_count",
)


def export_report_csv(reports: list[dict[str, Any]]) -> str:
    """Export one or more benchmark reports as RFC-4180 CSV."""
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=_CSV_FIELDS, extrasaction="ignore")
    writer.writeheader()
    for rep in reports:
        writer.writerow({k: rep.get(k, "") for k in _CSV_FIELDS})
    return buf.getvalue()


class BenchmarkHistoryStore:
    """Thread-safe bounded history of recent benchmark reports for dashboard viewing."""

    def __init__(self, maxlen: int = 50) -> None:
        self._lock = threading.Lock()
        self._reports: deque[dict[str, Any]] = deque(maxlen=maxlen)

    def add(self, report: dict[str, Any]) -> None:
        with self._lock:
            self._reports.appendleft(report)

    def list_reports(self, limit: int = 25) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._reports)[: max(1, limit)]


BENCHMARK_HISTORY = BenchmarkHistoryStore()
