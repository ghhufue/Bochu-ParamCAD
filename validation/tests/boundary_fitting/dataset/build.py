"""Sample an unordered planar point cloud strictly inside closed face regions."""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import stat
import sys
from tempfile import TemporaryDirectory

DATASET_DIR = Path(__file__).resolve().parent
TESTS_ROOT = DATASET_DIR.parents[1]
if str(TESTS_ROOT) not in sys.path:
    sys.path.insert(0, str(TESTS_ROOT))

from utils.planar_sampling import sample_planar_regions
from utils.surface_sampling import NoiseOptions, SamplingOptions, perturb_positions, write_cloud_metadata, write_ply


def write_xy(points, path):
    with path.open("w", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("x", "y"))
        writer.writerows((f"{x:.17g}", f"{y:.17g}") for x, y, _ in points)


def build_case(case, output, truth_step):
    sampling = dict(case.get("sampling", {}))
    if "seed" in sampling:
        sampling.setdefault("sampling_seed", sampling.pop("seed"))
    options = SamplingOptions(**sampling)
    noise_spec = case.get("noise", {})
    noise = NoiseOptions(sigma_mm=noise_spec.get("sigma_mm", 0), seed=noise_spec.get("seed", options.sampling_seed),
                         axes="xy")
    sample = sample_planar_regions(case["contours"], options, truth_step)
    output.mkdir(parents=True, exist_ok=True)
    cloud = output / "cloud.ply"
    metadata = {"source": "planar_region_sampling", **options.metadata(sample.area_mm2, len(sample.positions))}
    write_ply(cloud, sample.positions)
    write_cloud_metadata(cloud, metadata)
    observed = sample.positions
    if noise.sigma_mm:
        write_xy(sample.positions, output / "points-clean.csv")
        observed = list(perturb_positions(sample.positions, noise))
        target = output / "cloud-noisy.ply"
        write_ply(target, observed)
        write_cloud_metadata(target, {**metadata, **noise.metadata()})
    write_xy(observed, output / "points.csv")
    result = {"schema": "paramcad.point-cloud-boundary.truth", "version": 1, "unit": "mm",
              "case": case, "point_count": len(sample.positions), "truth_step": truth_step, "contours": sample.contours}
    (output / "truth.json").write_text(json.dumps(result, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")


def with_sampling_overrides(case, density, sampling_seed, noise_sigma, noise_seed):
    case = dict(case)
    if density is not None or sampling_seed is not None:
        sampling = dict(case.get("sampling", {}))
        if density is not None:
            sampling.pop("count", None)
            sampling.pop("spacing_mm", None)
            sampling["density_points_per_mm2"] = density
        if sampling_seed is not None:
            sampling.pop("seed", None)
            sampling["sampling_seed"] = sampling_seed
        case["sampling"] = sampling
    if noise_sigma is not None or noise_seed is not None:
        noise = dict(case.get("noise", {}))
        if noise_sigma is not None:
            noise["sigma_mm"] = noise_sigma
        if noise_seed is not None:
            noise["seed"] = noise_seed
        case["noise"] = noise
    return case


def build_dataset(specification, output, selected=(), *, density=None, sampling_seed=None,
                  noise_sigma=None, noise_seed=None, truth_step=None):
    spec = json.loads(specification.read_text(encoding="utf-8"))
    if (spec.get("schema"), spec.get("version"), spec.get("unit")) != ("paramcad.point-cloud-boundary.cases", 1, "mm"):
        raise ValueError("Expected point-cloud boundary case schema v1 in millimetres")
    cases = spec["cases"]
    ids = [case["id"] for case in cases]
    if not ids or len(set(ids)) != len(ids) or any(not re.fullmatch(r"[a-z0-9_][a-z0-9_-]*", value) for value in ids):
        raise ValueError("Case IDs must be unique lowercase names made of letters, digits, underscores and hyphens")
    missing = set(selected) - set(ids)
    if missing:
        raise ValueError(f"Unknown cases: {', '.join(sorted(missing))}")
    selected_cases = [
        with_sampling_overrides(case, density, sampling_seed, noise_sigma, noise_seed)
        for case in cases if not selected or case["id"] in selected
    ]
    if truth_step is None:
        truth_step = float(spec.get("truth_step", .06))
    if not math.isfinite(truth_step) or truth_step <= 0:
        raise ValueError("Truth sampling step must be positive")
    for case in selected_cases:
        build_case(case, output / case["id"], truth_step)
    return selected_cases


def replace_generated_dataset(specification, selected, **overrides):
    output = DATASET_DIR / "generated"
    with TemporaryDirectory(dir=DATASET_DIR, prefix=".generated-") as temporary:
        staging = Path(temporary) / "next"
        previous = Path(temporary) / "previous"
        cases = build_dataset(specification, staging, selected, **overrides)
        try:
            existing = output.lstat()
        except FileNotFoundError:
            existing = None
        if existing is not None:
            is_reparse_point = getattr(existing, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT
            if not stat.S_ISDIR(existing.st_mode) or is_reparse_point or output.resolve() != output:
                raise ValueError(f"Expected a local generated dataset directory: {output}")
            output.rename(previous)
        try:
            staging.rename(output)
        except OSError:
            if existing is not None and not output.exists():
                previous.rename(output)
            raise
    return output, cases


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from result_paths import new_run_directory

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, default=DATASET_DIR / "cases.json")
    destination = parser.add_mutually_exclusive_group()
    destination.add_argument("--output", type=Path, help="Defaults to a new run under validation/results/boundary_fitting/runs.")
    destination.add_argument("--replace-generated", action="store_true",
                             help="Replace dataset/generated with a fresh build.")
    parser.add_argument("--case", action="append", default=[], help="Case ID. Repeat to generate several cases.")
    parser.add_argument("--require-cases", action="store_true", help="Require at least one selected case.")
    parser.add_argument("--density", type=float, default=0, help="Points per mm². Use 0 for the case preset.")
    parser.add_argument("--sampling-seed", type=int, default=-1, help="Point sampling seed. Use -1 for the case preset.")
    parser.add_argument("--noise-sigma", type=float, help="XY Gaussian noise standard deviation in mm. Use 0 for clean points.")
    parser.add_argument("--noise-seed", type=int, default=-1, help="Noise seed. Use -1 for the case preset.")
    parser.add_argument("--truth-step", type=float, help="Reference contour sampling step in mm.")
    args = parser.parse_args()
    selected = [case for case in args.case if case]
    if args.require_cases and not selected:
        parser.error("Select at least one case.")
    overrides = {
        "density": args.density if args.density != 0 else None,
        "sampling_seed": args.sampling_seed if args.sampling_seed != -1 else None,
        "noise_sigma": args.noise_sigma,
        "noise_seed": args.noise_seed if args.noise_seed != -1 else None,
        "truth_step": args.truth_step,
    }
    if args.replace_generated:
        output, cases = replace_generated_dataset(args.spec, selected, **overrides)
    else:
        output = args.output or new_run_directory()
        cases = build_dataset(args.spec, output, selected, **overrides)
    for item in cases:
        print(output / item["id"])
