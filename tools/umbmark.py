#!/usr/bin/env python3
"""UMBmark-style systematic odometry calibration for commissioning.

Estimates the systematic odometry error parameters of a drive train from
recorded runs, following the UMBmark error model:

  corrected_forward  = Kx * encoder_forward
  corrected_lateral  = Ky * encoder_lateral
  corrected_dtheta   = A  * encoder_dtheta

Encoder increments are expressed in the robot frame at each step
(forward along heading, lateral perpendicular). The corrected
increments are integrated to a final pose which is compared with the
measured (tape/protractor) final pose of each run. Parameters are fit
by Gauss-Newton least squares over all runs.

Observability
-------------
- Kx (forward scale) and A (angular scale) are observable on any path.
- Ky (lateral scale) is only observable when lateral encoder increments
  are non-zero (omnidirectional/steered platforms). For a pure
  differential drive all lateral increments are ~0, so Ky is fixed at
  1.0 and reported as unobservable — matching UMBmark practice where the
  lateral parameter degenerates for Ackermann/diff geometry.

Input format (JSON)::

  {"runs": [
    {"name": "cw_1",
     "initial_pose": {"x": 0.0, "y": 0.0, "theta": 0.0},
     "steps": [{"fwd": 0.5, "lat": 0.0, "dtheta": 0.0}, ...],
     "actual_final": {"x": .., "y": .., "theta": ..}}, ...]}

``steps`` are encoder-measured increments per control tick (metres,
metres, radians). ``actual_final`` is the hand-measured final pose.
A plain list of runs, without the ``runs`` key, is accepted too.

A run without steps, a run without movement and a value that is not a
finite number are refused, because the fit would return the ideal
factors (1.0) or NaN for them.

Evidence label: commissioning tool — consumes E2 component data
(encoder logs + surveyed endpoints); outputs [CALC] parameters for the
registry. Not a substitute for the documented UMBmark field procedure
(path selection, measurement protocol) in VALIDATION_STRATEGY.md.

Usage:
  python tools/umbmark.py runs.json --out calibration.json
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

# Encoder increments up to this size (metres or radians) count as no movement.
MIN_INCREMENT = 1e-9


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def integrate(steps: list[dict], init: dict, kx: float, ky: float, a: float) -> dict:
    """Integrate corrected encoder increments to a final pose."""
    x, y, th = init["x"], init["y"], init["theta"]
    for s in steps:
        fwd = kx * s["fwd"]
        lat = ky * s.get("lat", 0.0)
        dth = a * s["dtheta"]
        # increment in world frame: rotate robot-frame (fwd, lat) by theta
        c, sn = math.cos(th), math.sin(th)
        x += c * fwd - sn * lat
        y += sn * fwd + c * lat
        th += dth
    return {"x": x, "y": y, "theta": wrap_angle(th)}


def residuals(params: list[float], runs: list[dict], estimate_ky: bool) -> list[float]:
    kx, ky, a = (params[0], params[1] if estimate_ky else 1.0, params[-1])
    res = []
    for run in runs:
        pred = integrate(run["steps"], run["initial_pose"], kx, ky, a)
        act = run["actual_final"]
        res.append(pred["x"] - act["x"])
        res.append(pred["y"] - act["y"])
        # heading residual weighted by a nominal lever arm (0.3 m) so it is
        # commensurate with position residuals in metres.
        res.append(0.3 * wrap_angle(pred["theta"] - act["theta"]))
    return res


def solve(runs: list[dict], estimate_ky: bool, iters: int = 50) -> dict:
    """Gauss-Newton fit of (Kx, [Ky,] A) minimising pose residuals."""
    n_par = 3 if estimate_ky else 2
    p = [1.0] * n_par  # Kx, (Ky), A — start at ideal
    lam = 1e-3

    def unpack(v):
        return (v[0], v[1] if estimate_ky else 1.0, v[-1])

    def cost(v):
        r = residuals(list(v), runs, estimate_ky)
        return sum(e * e for e in r)

    for _ in range(iters):
        base = cost(p)
        # numeric Jacobian
        J = []
        eps = 1e-6
        for j in range(n_par):
            pj = list(p)
            pj[j] += eps
            r0 = residuals(list(p), runs, estimate_ky)
            r1 = residuals(pj, runs, estimate_ky)
            J.append([(b - a) / eps for a, b in zip(r0, r1)])
        # normal equations J^T J dp = -J^T r  (J stored param-major)
        m = len(runs) * 3
        n = n_par
        A = [[0.0] * n for _ in range(n)]
        g = [0.0] * n
        r0 = residuals(list(p), runs, estimate_ky)
        for i in range(m):
            for a_ in range(n):
                g[a_] += J[a_][i] * r0[i]
                for b_ in range(n):
                    A[a_][b_] += J[a_][i] * J[b_][i]
        for i in range(n):
            A[i][i] += lam
        # solve A dp = -g by Gaussian elimination
        dp = solve_linear(A, [-x for x in g])
        if dp is None:
            break
        cand = [p[i] + dp[i] for i in range(n)]
        if cost(cand) < base:
            p = cand
            lam = max(lam * 0.5, 1e-9)
        else:
            lam *= 4
            if lam > 1e3:
                break
    kx, ky, a = unpack(p)
    return {
        "kx": kx,
        "ky": ky if estimate_ky else None,
        "a": a,
        "ky_observable": estimate_ky,
        "rms_residual_m": math.sqrt(cost(p) / max(len(runs) * 3, 1)),
        "runs_used": len(runs),
    }


def solve_linear(A: list[list[float]], b: list[float]) -> list[float] | None:
    """Gaussian elimination with partial pivoting; None if singular."""
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[piv][col]) < 1e-12:
            return None
        M[col], M[piv] = M[piv], M[col]
        for r in range(col + 1, n):
            f = M[r][col] / M[col][col]
            for c in range(col, n + 1):
                M[r][c] -= f * M[col][c]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (M[i][n] - sum(M[i][j] * x[j] for j in range(i + 1, n))) / M[i][i]
    return x


def _check_finite(value: object, where: str, field: str) -> None:
    """Refuse a field that is not a finite number (bools, blanks, strings, NaN/Inf)."""
    if not isinstance(value, bool) and isinstance(value, (int, float)):
        try:
            if math.isfinite(value):
                return
        except OverflowError:  # JSON integers can be too large for a float
            pass
    raise ValueError(f"{where}: '{field}' must be a finite number")


def _check_fields(obj: object, where: str, required: tuple[str, ...]) -> dict:
    """Return obj if it is an object whose required fields are finite numbers."""
    if not isinstance(obj, dict):
        raise ValueError(f"{where}: expected an object, got {type(obj).__name__}")
    for key in required:
        if key not in obj:
            raise ValueError(f"{where}: missing '{key}'")
        _check_finite(obj[key], where, key)
    return obj


def _check_run(run: object, index: int) -> None:
    """Refuse a run that cannot support a calibration, naming the run."""
    where = f"run {index}"
    if not isinstance(run, dict):
        raise ValueError(f"{where}: expected an object, got {type(run).__name__}")
    if "name" in run:
        where += f" ({run['name']!r})"
    for key in ("steps", "actual_final", "initial_pose"):
        if key not in run:
            raise ValueError(f"{where}: missing '{key}'")
    for key in ("initial_pose", "actual_final"):
        _check_fields(run[key], f"{where} {key}", ("x", "y", "theta"))

    steps = run["steps"]
    if not isinstance(steps, list) or not steps:
        raise ValueError(f"{where}: 'steps' must be a non-empty list")
    moved = False
    for i, raw in enumerate(steps):
        step = _check_fields(raw, f"{where} step {i}", ("fwd", "dtheta"))
        lat = step.get("lat", 0.0)
        _check_finite(lat, f"{where} step {i}", "lat")
        moved = moved or any(abs(v) > MIN_INCREMENT for v in (step["fwd"], lat, step["dtheta"]))
    if not moved:
        raise ValueError(f"{where}: the steps contain no movement")


def load_runs(path: Path) -> list[dict]:
    """Load runs from {"runs": [...]} or a plain list, refusing unusable ones."""
    doc = json.loads(path.read_text(encoding="utf-8"))
    runs = doc.get("runs") if isinstance(doc, dict) else doc
    if not isinstance(runs, list) or not runs:
        raise ValueError("input must contain a non-empty 'runs' list")
    for i, run in enumerate(runs):
        _check_run(run, i)
    return runs


def calibrate(path: Path) -> dict:
    runs = load_runs(path)
    has_lat = any(
        abs(s.get("lat", 0.0)) > MIN_INCREMENT for r in runs for s in r["steps"]
    )
    return solve(runs, estimate_ky=has_lat)


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description="UMBmark-style odometry calibration")
    ap.add_argument("input", type=Path, help="runs JSON file")
    ap.add_argument("--out", type=Path, help="write calibration JSON here")
    args = ap.parse_args(argv)
    try:
        result = calibrate(args.input)
        result["tool"] = "umbmark"
        result["input"] = str(args.input)
        # finite but huge inputs can still overflow in the fit
        text = json.dumps(result, indent=2, allow_nan=False)
    except (OSError, ValueError, OverflowError) as exc:
        raise SystemExit(f"error: {exc}") from exc
    if args.out:
        args.out.write_text(text + "\n")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
