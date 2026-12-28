"""HTTP route mixin for Phase 6 Digital Twin Analytics & Simulation Benchmarking."""
from __future__ import annotations

from typing import TYPE_CHECKING, Any

from .api_common import ApiError, _float_value, _int_value
from .twin_benchmark_analytics import compute_performance_metrics, detect_bottlenecks
from .twin_benchmarking import (
    BENCHMARK_HISTORY,
    BenchmarkConfig,
    compare_benchmarks,
    export_report_csv,
    export_report_json,
    run_simulation_benchmark,
)

if TYPE_CHECKING:
    from .api_handler_base import FleetApiHandlerBase as _Host
else:
    _Host = object


def _parse_config(raw: dict[str, Any], default_name: str = "custom") -> BenchmarkConfig:
    return BenchmarkConfig(
        name=str(raw.get("name") or default_name)[:60],
        facility_path=str(raw.get("facility_path") or "facilities/warehouse_ref.yaml"),
        robot_count=_int_value(raw.get("robot_count", 4), "robot_count", low=1, high=24),
        task_count=_int_value(raw.get("task_count", 8), "task_count", low=1, high=200),
        allocation_algorithm=str(raw.get("allocation_algorithm") or "weighted_intelligent"),
        routing_algorithm=str(raw.get("routing_algorithm") or "astar"),
        charging_strategy=str(raw.get("charging_strategy") or "proactive"),
        traffic_strategy=str(raw.get("traffic_strategy") or "deadlock_avoidance"),
        sim_dt_s=_float_value(raw.get("sim_dt_s", 0.25), "sim_dt_s"),
        max_sim_time_s=_float_value(raw.get("max_sim_time_s", 120.0), "max_sim_time_s"),
        seed=_int_value(raw.get("seed", 42), "seed", low=0, high=1_000_000),
    )


class V2BenchmarkRoutesMixin(_Host):
    """Phase 6 Digital Twin Analytics & Benchmarking routes under ``/api/v1/v2/benchmark``."""

    def get_v2_benchmark_analytics(self, match: Any, body: Any, query: Any) -> dict[str, Any]:
        metrics = compute_performance_metrics(self.service)
        bottlenecks = detect_bottlenecks(metrics)
        clean_metrics = {k: v for k, v in metrics.items() if k != "raw_bottlenecks"}
        return {
            "metrics": clean_metrics,
            "bottlenecks": bottlenecks,
            "bottleneck_count": len(bottlenecks),
        }

    def get_v2_benchmark_reports(self, match: Any, body: Any, query: Any) -> dict[str, Any]:
        reports = BENCHMARK_HISTORY.list_reports(limit=25)
        return {"reports": reports, "count": len(reports)}

    def post_v2_benchmark_run(self, match: Any, body: Any, query: Any) -> tuple[int, dict[str, Any]]:
        try:
            cfg = _parse_config(body if isinstance(body, dict) else {})
            report = run_simulation_benchmark(cfg)
            BENCHMARK_HISTORY.add(report)
            return 201, {"report": report}
        except ValueError as exc:
            raise ApiError(400, "INVALID_REQUEST", str(exc)) from exc

    def post_v2_benchmark_compare(self, match: Any, body: Any, query: Any) -> dict[str, Any]:
        raw_cfgs = body.get("configs") if isinstance(body, dict) else None
        if not isinstance(raw_cfgs, list) or not raw_cfgs:
            cfgs = [
                BenchmarkConfig(name="baseline_nearest", allocation_algorithm="baseline_nearest", routing_algorithm="dijkstra", traffic_strategy="fifo_basic", robot_count=3, task_count=6),
                BenchmarkConfig(name="weighted_astar", allocation_algorithm="weighted_intelligent", routing_algorithm="astar", traffic_strategy="deadlock_avoidance", robot_count=3, task_count=6),
                BenchmarkConfig(name="congestion_scaled", allocation_algorithm="weighted_intelligent", routing_algorithm="congestion_astar", traffic_strategy="deadlock_avoidance", robot_count=4, task_count=6),
            ]
        else:
            try:
                cfgs = [_parse_config(item, default_name=f"cfg_{i + 1}") for i, item in enumerate(raw_cfgs[:8])]
            except (TypeError, ValueError) as exc:
                raise ApiError(400, "INVALID_REQUEST", str(exc)) from exc
        try:
            suite = compare_benchmarks(cfgs)
        except ValueError as exc:
            raise ApiError(400, "INVALID_REQUEST", str(exc)) from exc
        for rep in suite["reports"]:
            BENCHMARK_HISTORY.add(rep)
        return suite

    def get_v2_benchmark_export(self, match: Any, body: Any, query: Any) -> None:
        fmt = query.get("format", ["json"])[0].strip().lower()
        reports = BENCHMARK_HISTORY.list_reports(limit=25)
        if fmt == "csv":
            payload = export_report_csv(reports).encode("utf-8")
            self._send_raw(
                200,
                payload,
                "text/csv; charset=utf-8",
                headers={"Content-Disposition": 'attachment; filename="benchmark_reports.csv"'},
            )
            return None
        payload = export_report_json({"reports": reports, "count": len(reports)}).encode("utf-8")
        self._send_raw(
            200,
            payload,
            "application/json; charset=utf-8",
            headers={"Content-Disposition": 'attachment; filename="benchmark_reports.json"'},
        )
        return None
