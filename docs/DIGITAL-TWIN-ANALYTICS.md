# Digital Twin Analytics & Simulation Benchmarking (Phase 6)

## Language & Framework Choices

- **Python (`src/valtoryn_facility/valtoryn_facility/` & `tools/`):** Already powers `FleetCoordinator`, `OrderService`, `LiveSimController`, `TwinEngine`, `AnalyticsMixin`, and all simulation benchmarks. Using Python avoids cross-language serialization overhead and lets the analytics collector and benchmark runner call existing coordinator and energy models directly.
- **TypeScript + React + Tailwind (`frontend/src/`):** Already powers the 3D Digital Twin dashboard and `AnalyticsPanel.tsx`. Extending it in TypeScript preserves strict compile-time contracts (`tsc`) and existing UI conventions without adding a second frontend stack.

## Architecture

1. **Data Collection & KPI Engine (`twin_benchmark_analytics.py`):**
   - `DigitalTwinCollector` records per-tick snapshots of robot positions, travel distances, battery SoC, energy consumption (Wh), active/completed/failed tasks, charging occupancy, navigation failures, and task reassignments.
   - `compute_performance_metrics()` aggregates fleet completion rate, average/max cycle time, utilization %, average distance, throughput (tasks/hr), idle time, charging time, energy consumption, failed/delayed tasks, and congestion wait time.
   - `detect_bottlenecks()` flags `congested_area`, `underutilized_robot`, `overloaded_robot`, `charging_bottleneck`, `long_task_wait`, and `high_failure_rate` with clear explanations and suggested improvements.
2. **Simulation Benchmarking (`twin_benchmarking.py`):**
   - `BenchmarkConfig`, `run_simulation_benchmark()`, `compare_benchmarks()` compare task allocation strategies, routing algorithms, fleet sizes, warehouse layouts, task loads, charging strategies, and traffic policies.
   - Exports structured reports in JSON (`export_report_json`) and CSV (`export_report_csv`) and tracks recent runs in `BenchmarkHistoryStore`.
3. **HTTP API (`api_routes_v2_benchmark.py`):**
   - `GET /api/v1/v2/benchmark/analytics`
   - `GET /api/v1/v2/benchmark/reports`
   - `POST /api/v1/v2/benchmark/run` (`operator` scope)
   - `POST /api/v1/v2/benchmark/compare` (`operator` scope)
   - `GET /api/v1/v2/benchmark/export?format=csv|json`
4. **Dashboard (`frontend/src/components/AnalyticsPanel.tsx`):** Displays bottleneck alerts, energy/idle/charging/wait metrics, interactive comparison runner, simulation history, and CSV/JSON exports.

## Setup, CLI & Test Commands

```bash
# Run Phase 6 reproducible benchmark suite
python tools/benchmark_digital_twin.py --quick

# Run automated tests
python -m pytest -q tests/test_digital_twin_analytics.py tests/test_module_sizes.py tests/test_typing_ratchet.py tests/test_api_scopes.py
```

## Limitations

- Simulation benchmarks measure software coordinator, routing, charging, and traffic logic using deterministic step physics (`LiveSimController`); they do not validate physical hardware, RF latency, or Gazebo sensor physics.
