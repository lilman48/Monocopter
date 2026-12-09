"""Command line: ``python -m monocopter_sim {report,design}``.

Run from the repository root (the defaults are repo-relative paths).
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from .controller import Setpoint
from .dynamics import PITCH, ROLL, hover_trim
from .export import params_hash, render_gains_header, write_header
from .lqr import design_gains
from .params import load_controller_config, load_vehicle_params
from .simulate import simulate
from .sizing import sizing_report

DEFAULT_HEADER = Path("firmware/include/gains_generated.h")
DEFAULT_FIGURES = Path("docs/images/sim")


def _load(params_dir: Path):
    p = load_vehicle_params(params_dir / "vehicle.yaml")
    cfg = load_controller_config(params_dir / "controller.yaml")
    return p, cfg


def _report(args) -> int:
    p, _ = _load(args.params_dir)
    ok = True
    print(f"{'check':<20}{'value':>10}  {'unit':<9}{'minimum':>8}  result")
    for c in sizing_report(p):
        minimum = "" if c.threshold is None else f"{c.threshold:.2f}"
        result = {True: "PASS", False: "FAIL", None: "info"}[c.passed]
        print(f"{c.name:<20}{c.value:>10.2f}  {c.unit:<9}{minimum:>8}  {result}")
        ok = ok and c.passed is not False
    return 0 if ok else 1


def _scenarios(p):
    x_hover, _ = hover_trim(p)
    tilted = x_hover.copy()
    tilted[ROLL] = math.radians(10)
    tilted[PITCH] = math.radians(-5)
    return [
        ("altitude_step", "Altitude step: 0 -> 0.5 m", x_hover, 8.0,
         lambda t: Setpoint(z=0.5 if t >= 1.0 else 0.0)),
        ("attitude_recovery", "Recovery from a 10 deg roll / -5 deg pitch upset", tilted, 5.0,
         lambda t: Setpoint()),
        ("position_step", "Position step: x 0 -> 0.5 m", x_hover, 15.0,
         lambda t: Setpoint(x=0.5 if t >= 1.0 else 0.0)),
    ]


def _design(args) -> int:
    p, cfg = _load(args.params_dir)
    gains = design_gains(p, cfg)
    text = render_gains_header(gains, p, cfg, params_hash(args.params_dir))

    if args.check:
        on_disk = (
            args.header.read_bytes().replace(b"\r\n", b"\n").decode("utf-8")
            if args.header.exists()
            else None
        )
        if on_disk != text:
            print(f"{args.header.name} is stale — run: python -m monocopter_sim design")
            return 1
        print(f"{args.header} is up to date")
        return 0

    write_header(text, args.header)
    print(f"wrote {args.header}")

    from .plots import plot_result  # matplotlib only needed here

    for name, title, x0, t_end, sp_fn in _scenarios(p):
        result = simulate(p, cfg, gains, x0, t_end, sp_fn)
        path = args.figures / f"{name}.png"
        plot_result(result, title, path)
        flag = "  (DIVERGED)" if result.diverged else ""
        print(f"wrote {path}{flag}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m monocopter_sim")
    sub = parser.add_subparsers(dest="command", required=True)

    rep = sub.add_parser("report", help="print the sizing checks")
    rep.add_argument("--params-dir", type=Path, default=Path("params"))

    des = sub.add_parser("design", help="design gains, write header and figures")
    des.add_argument("--params-dir", type=Path, default=Path("params"))
    des.add_argument("--header", type=Path, default=DEFAULT_HEADER)
    des.add_argument("--figures", type=Path, default=DEFAULT_FIGURES)
    des.add_argument("--check", action="store_true",
                     help="write nothing; exit 1 if the header is out of date")

    args = parser.parse_args(argv)
    return _report(args) if args.command == "report" else _design(args)
