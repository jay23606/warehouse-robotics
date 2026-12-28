"""Thread-safe HTTP service helpers for battery monitoring and charging scheduling.

Kept separate from ``order_commands.py`` so every coordinator and API module
stays well within the repository module-size budget.
"""
from __future__ import annotations

from typing import Any

from .api_common import ApiError, _mutating


def get_charging_state(service: Any) -> dict[str, Any]:
    with service._lock:
        return service.coordinator.charging_snapshot(service.now())


@_mutating
def run_charging_schedule(service: Any, body: dict[str, Any]) -> dict[str, Any]:
    with service._lock:
        t = service._time(body)
        res = service.coordinator.evaluate_charging_and_energy(t)
        service._persist()
        return {"result": res, "charging": service.coordinator.charging_snapshot(t)}


@_mutating
def charging_station_action(service: Any, body: dict[str, Any]) -> dict[str, Any]:
    with service._lock:
        action = service._string(body, "action", required=True).lower()
        station_id = service._string(body, "station_id", required=True)
        t = service._time(body)
        try:
            if action == "register":
                node_id = service._string(body, "node_id", required=True)
                raw_rate = body.get("charge_rate")
                if raw_rate is not None and (isinstance(raw_rate, bool) or not isinstance(raw_rate, (int, float))):
                    raise ApiError(400, "INVALID_REQUEST", "'charge_rate' must be a number")
                rate = None if raw_rate is None else float(raw_rate)
                available = body.get("available", True)
                if not isinstance(available, bool):
                    raise ApiError(400, "INVALID_REQUEST", "'available' must be a boolean")
                res = service.coordinator.register_charging_station(
                    station_id, node_id, charge_rate=rate, available=available
                )
            elif action == "fail":
                reason = service._string(body, "reason", required=False) or "station fault"
                if station_id not in service.coordinator.charging_scheduler.stations:
                    raise ApiError(404, "NOT_FOUND", f"unknown charging station {station_id!r}")
                res = service.coordinator.fail_charging_station(station_id, t, reason=reason)
            elif action == "recover":
                if station_id not in service.coordinator.charging_scheduler.stations:
                    raise ApiError(404, "NOT_FOUND", f"unknown charging station {station_id!r}")
                res = service.coordinator.recover_charging_station(station_id, t)
            else:
                raise ApiError(400, "INVALID_REQUEST", "'action' must be 'register', 'fail', or 'recover'")
        except KeyError as exc:
            raise ApiError(404, "NOT_FOUND", str(exc)) from exc
        except (TypeError, ValueError) as exc:
            raise ApiError(400, "INVALID_REQUEST", str(exc)) from exc
        service._persist()
        return {"result": res, "charging": service.coordinator.charging_snapshot(t)}
