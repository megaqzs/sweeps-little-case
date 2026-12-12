"""Keep optimizer results, keyed by everything that affects them."""

import hashlib
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import Polygon

from ..params import Sweep
from .gradient import optimize_gradient
from .optimizer import SweepResult, optimize

# Bump when a change to the optimizer gives different results for the same inputs
VERSION = 2

# Settings that only say where the board comes from: the board itself is hashed instead
_SOURCE_SETTINGS = ("object_svg", "object_layer", "flatten_tolerance")


def cache_key(board: Polygon, params: Sweep) -> str:
    settings = {k: v for k, v in asdict(params).items() if k not in _SOURCE_SETTINGS}
    if settings["method"] == "cobyqa":
        del settings["method"]      # keeps keys from before there was a choice
    digest = hashlib.sha256()
    digest.update(json.dumps({"version": VERSION, "settings": settings}, sort_keys=True).encode())
    digest.update(shapely.to_wkb(board))
    return digest.hexdigest()[:16]


def save(result: SweepResult, path: Path, key: str, params: Sweep) -> None:
    data = {
        "key": key,
        "version": VERSION,
        "settings": json.loads(json.dumps(asdict(params), default=str)),
        "board": shapely.to_wkb(result.board, hex=True),
        "pivot": result.pivot.tolist(),
        "direction": result.direction.tolist(),
        "open_end": result.open_end,
        "waypoints": result.waypoints.tolist(),
        "max_step": result.max_step,
        "min_samples": result.min_samples,
        "success": result.success,
        "objective": result.objective,
        "message": result.message,
        "evaluations": result.evaluations,
        "seconds": result.seconds,
        "swept_area": result.swept.area,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=1), encoding="utf-8")


def load(path: Path) -> SweepResult:
    data = json.loads(path.read_text(encoding="utf-8"))
    return SweepResult(
        board=shapely.from_wkb(data["board"]),
        pivot=np.array(data["pivot"]),
        direction=np.array(data["direction"]),
        open_end=data["open_end"],
        waypoints=np.array(data["waypoints"]),
        max_step=data["max_step"],
        min_samples=data["min_samples"],
        success=data["success"],
        objective=data["objective"],
        message=data["message"],
        evaluations=data["evaluations"],
        seconds=data["seconds"],
    )


def cached_optimize(board: Polygon, params: Sweep, cache_dir: Path, force: bool = False, log=print) -> SweepResult:
    """The optimizer's result for this board and settings, run only if not cached."""
    key = cache_key(board, params)
    path = Path(cache_dir) / f"sweep-{key}.json"
    if path.exists() and not force:
        log(f"Using cached sweep {path}")
        return load(path)
    run = {"cobyqa": optimize, "gradient": optimize_gradient}[params.method]
    result = run(board, params, log=log)
    save(result, path, key, params)
    log(f"Saved sweep to {path}")
    return result
