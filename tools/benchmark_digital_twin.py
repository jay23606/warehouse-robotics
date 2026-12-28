#!/usr/bin/env python3
"""Phase 6 reproducible Digital Twin Analytics & Simulation Benchmarking CLI.

Compares task allocation algorithms, fleet sizes, warehouse layouts, task loads,
charging strategies, and traffic management strategies, writing JSON and CSV reports.

Usage:
  python tools/benchmark_digital_twin.py
  python tools/benchmark_digital_twin.py --quick
  python tools/benchmark_digital_twin.py --out-json generated/dt_bench.json --out-csv generated/dt_bench.csv
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC_FACILITY = ROOT / "src" / "valtoryn_facility"
if str(SRC_FACILITY) not in sys.path:
    sys.path.insert(0, str(SRC_FACILITY))

from valtoryn_facility.twin_benchmarking import (  # noqa: E402
    BenchmarkConfig,
    compare_benchmarks,
    export_report_csv,
    export_report_json,
)


def build_suite_configs(*, quick: bool = False) -> list[BenchmarkConfig]:
    tasks = 4 if quick else 8
    max_t = 90.0 if quick else 160.0
    return [
        BenchmarkConfig(
            name="baseline_nearest_fifo",
            facility_path="facilities/warehouse_ref.yaml",
            robot_count=3,
            task_count=tasks,
            allocation_algorithm="baseline_nearest",
            routing_algorithm="dijkstra",
            charging_strategy="reactive_low",
            traffic_strategy="fifo_basic",
            max_sim_time_s=max_t,
        ),
        BenchmarkConfig(
            name="intelligent_astar_proactive",
            facility_path="facilities/warehouse_ref.yaml",
            robot_count=3,
            task_count=tasks,
            allocation_algorithm="weighted_intelligent",
            routing_algorithm="astar",
            charging_strategy="proactive",
            traffic_strategy="deadlock_avoidance",
            max_sim_time_s=max_t,
        ),
        BenchmarkConfig(
            name="scaled_fleet_6_robots",
            facility_path="facilities/warehouse_ai2.yaml",
            robot_count=6,
            task_count=tasks + 2,
            allocation_algorithm="weighted_intelligent",
            routing_algorithm="congestion_astar",
            charging_strategy="proactive",
            traffic_strategy="deadlock_avoidance",
            max_sim_time_s=max_t,
        ),
        BenchmarkConfig(
            name="narrow_corridor_stress",
            facility_path="facilities/single_lane_corridor.yaml",
            robot_count=2,
            task_count=max(2, tasks // 2),
            allocation_algorithm="weighted_intelligent",
            routing_algorithm="congestion_astar",
            charging_strategy="proactive",
            traffic_strategy="deadlock_avoidance",
            max_sim_time_s=max_t,
        ),
    ]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Digital Twin Analytics & Simulation Benchmark")
    parser.add_argument("--quick", action="store_true", help="Run reduced-task quick benchmark")
    parser.add_argument("--out-json", default="generated/digital_twin_benchmark.json")
    parser.add_argument("--out-csv", default="generated/digital_twin_benchmark.csv")
    args = parser.parse_args(argv)

    suite = compare_benchmarks(build_suite_configs(quick=args.quick))
    out_json = ROOT / args.out_json
    out_csv = ROOT / args.out_csv
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(export_report_json(suite), encoding="utf-8")
    out_csv.write_text(export_report_csv(suite["reports"]), encoding="utf-8")

    print(f"Suite {suite['suite_id']} | Winner: {suite['winner_name']} (baseline: {suite['baseline_name']})")
    for row in suite["comparison"]:
        print(
            f"  #{row['rank']} {row['name']}: done={row['completed_tasks']} "
            f"rate={row['completion_rate_pct']}% thr={row['throughput_per_hr']}/hr "
            f"util={row['utilization_pct']}% energy={row['avg_energy_wh']}Wh bottlenecks={row['bottleneck_count']}"
        )
    print(f"Wrote JSON -> {out_json}")
    print(f"Wrote CSV  -> {out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
