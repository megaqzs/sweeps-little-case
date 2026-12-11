"""Command line: uv run case <command>. Run from the project folder."""

import argparse
import dataclasses
import sys
from pathlib import Path

import shapely
from shapely.geometry import Polygon

from . import svg
from .layout import DesignError
from .model import PARTS, Model
from .outline import Outline
from .params import Params


def _sweep(params: Params, out: Path, force: bool):
    from .sweep.cache import cached_optimize

    sweep = params.sweep
    board = svg.read_layer(sweep.object_svg, sweep.object_layer, sweep.flatten_tolerance)
    if not isinstance(board, Polygon):
        raise ValueError(f"{sweep.object_svg}: layer {sweep.object_layer!r} must hold one outline, not {board.geom_type}")
    return cached_optimize(board, sweep, out / "cache", force=force)


def _outline(args, params: Params) -> Outline:
    if args.outline_svg:
        return Outline.from_svg(args.outline_svg, args.outline_layer)
    result = _sweep(params, args.out, force=False)
    return Outline.from_sweep(result, params.case.simplify_tolerance)


def cmd_sweep(args, params: Params) -> int:
    from .sweep.render import write_gif, write_svg

    result = _sweep(params, args.out, force=args.force)
    outline = Outline.from_sweep(result, params.case.simplify_tolerance)
    print(f"{'Converged' if result.success else 'Did not converge'}: {result.message}")
    print(f"Swept area {result.swept.area:.1f} mm², objective {result.objective:.1f}, "
          f"{result.evaluations} evaluations in {result.seconds:.0f} s")
    print(f"Outline: {shapely.get_num_coordinates(outline.swept)} points after simplifying")
    print(f"Wrote {write_svg(result, outline, args.out / 'sweep.svg')}")
    if not args.no_gif:
        print(f"Wrote {write_gif(result, args.out / 'sweep.gif')}")
    return 0


def cmd_check(args, params: Params) -> int:
    model = Model(params, _outline(args, params))
    print(f"Outline: {model.outline.source}")
    problems = model.problems()
    if not problems:
        lay = model.layout
        bb = model.body.bounding_box()
        print(f"Opening: Y {lay.lid_offset:.3f} to {lay.lid_offset + lay.lid_width:.3f} ({lay.lid_width:.3f} mm wide)")
        print(f"Lid: Y {lay.lid_y0:.3f} to {lay.lid_y1:.3f} ({lay.lid_y1 - lay.lid_y0:.3f} mm long)")
        print(f"Body: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
        print("All checks pass")
        return 0
    print("Problems:")
    for problem in problems:
        print(f"  - {problem}")
    return 1


def cmd_build(args, params: Params) -> int:
    from build123d import export_step, export_stl

    model = Model(params, _outline(args, params))
    if problems := model.problems():
        raise DesignError(problems)
    args.out.mkdir(parents=True, exist_ok=True)
    for name in args.parts or ["body", "lid"]:
        shape = model.part(name)
        for fmt in args.format:
            path = args.out / f"{name}.{fmt}"
            if fmt == "stl":
                export_stl(shape, path, tolerance=0.01, angular_tolerance=0.1)
            else:
                export_step(shape, path)
            print(f"Wrote {path}")
    return 0


def cmd_show(args, params: Params) -> int:
    try:
        from ocp_vscode import show
    except ImportError:
        print("The viewer isn't installed: run `uv sync` to install the dev dependencies", file=sys.stderr)
        return 1
    model = Model(params, _outline(args, params))
    show(model.part(args.part))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="case", description="Build the keyboard case and its sliding lid.")
    parser.add_argument("--out", type=Path, default=Path("out"), help="folder for output files (default: out)")
    commands = parser.add_subparsers(dest="command", required=True)

    outline = argparse.ArgumentParser(add_help=False)
    outline.add_argument("--outline-svg", type=Path, metavar="SVG",
                         help="build around an outline drawn in this SVG instead of the optimized sweep")
    outline.add_argument("--outline-layer", default="swept_area", help="layer of --outline-svg (default: swept_area)")
    outline.add_argument("--max-iterations", type=int, help="override the optimizer's iteration limit")

    sweep = commands.add_parser("sweep", help="optimize the path out of the case and draw it (out/sweep.svg, out/sweep.gif)")
    sweep.add_argument("--force", action="store_true", help="optimize again even if a cached result exists")
    sweep.add_argument("--max-iterations", type=int, help="override the optimizer's iteration limit")
    sweep.add_argument("--no-gif", action="store_true", help="skip the animation")
    sweep.set_defaults(run=cmd_sweep)

    check = commands.add_parser("check", parents=[outline], help="check the design rules and the fit")
    check.set_defaults(run=cmd_check)

    build = commands.add_parser("build", parents=[outline], help="export parts (the lid comes laid flat for printing)")
    build.add_argument("parts", nargs="*", metavar="PART",
                       help=f"any of {', '.join(PARTS)} (default: body lid)")
    build.add_argument("--format", nargs="+", choices=["stl", "step"], default=["stl", "step"])
    build.set_defaults(run=cmd_build)

    show = commands.add_parser("show", parents=[outline], help="show a part in the OCP CAD Viewer")
    show.add_argument("part", nargs="?", default="assembly", choices=PARTS)
    show.set_defaults(run=cmd_show)

    args = parser.parse_args(argv)
    params = Params()
    if getattr(args, "max_iterations", None):
        params = dataclasses.replace(params, sweep=dataclasses.replace(params.sweep, max_iterations=args.max_iterations))
    try:
        return args.run(args, params)
    except (DesignError, ValueError, FileNotFoundError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
