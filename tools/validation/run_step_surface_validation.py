#!/usr/bin/env python3
"""Sample a STEP assembly and verify every face through core and Studio analysis.

Reference face/solid membership is a separate evaluation oracle. Neither detector
receives STEP topology or labels. This checks surface recognition, not CAD export.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "validation" / "tests"))

from utils.step_sampling import DEFAULT_ENGINE, step_cloud_metadata, step_sample_arguments
from utils.surface_sampling import (DEFAULT_SAMPLING_SEED, NoiseOptions, SamplingOptions, add_ply_noise,
                                    validate_seed, write_cloud_metadata)


def write_json(path: Path, value: dict) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run_stage(engine: Path, output: Path, mode: str, arguments: list[str]) -> dict:
    started = time.monotonic()
    print(f"{mode}: running", flush=True)
    with (output / f"{mode}.log").open("w", encoding="utf-8") as log:
        process = subprocess.Popen([str(engine), mode, *arguments], stdout=log, stderr=subprocess.STDOUT,
                                   creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
        while process.poll() is None:
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                print(f"{mode}: {time.monotonic() - started:.0f}s elapsed", flush=True)
    if process.returncode:
        raise RuntimeError(f"{mode} exited with {process.returncode}; see {output / (mode + '.log')}")
    # All supported modes place report.json in the second positional argument.
    report = json.loads(Path(arguments[1]).read_text(encoding="utf-8"))
    print(f"{mode}: {report['status']} ({time.monotonic() - started:.1f}s)", flush=True)
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--executable", type=Path, default=DEFAULT_ENGINE)
    density = parser.add_mutually_exclusive_group()
    density.add_argument("--spacing", type=float, help="Nominal point spacing in mm. Defaults to 0.5.")
    density.add_argument("--density", type=float, help="Nominal points per square millimetre.")
    parser.add_argument("--tolerance", type=float, default=0.05)
    parser.add_argument("--noise", type=float, default=0.0, help="Seeded position noise sigma in mm")
    parser.add_argument("--seed", type=int, default=4500, help="Recognition seed and default noise seed")
    parser.add_argument("--sampling-seed", type=int, default=DEFAULT_SAMPLING_SEED)
    parser.add_argument("--noise-seed", type=int)
    parser.add_argument("--skip-client", action="store_true")
    parser.add_argument("--replay", action="store_true", help="Reuse saved samples and archive previous reports")
    args = parser.parse_args()
    try:
        if not math.isfinite(args.tolerance) or args.tolerance <= 0:
            raise ValueError("Invalid tolerance")
        validate_seed(args.seed)
        sampling = SamplingOptions(spacing_mm=args.spacing, density_points_per_mm2=args.density,
                                   sampling_seed=args.sampling_seed)
        noise = NoiseOptions(args.noise, args.seed if args.noise_seed is None else args.noise_seed)
        model, engine, output = args.model.resolve(), args.executable.resolve(), args.output.resolve()
        if not model.is_file() or not engine.is_file():
            raise ValueError("STEP model and validation executable must exist")
        if model.suffix.lower() not in {".step", ".stp"}:
            raise ValueError("Expected a STEP/STP model")
        output.relative_to((ROOT / "outputs").resolve())
        if not args.replay and output.exists() and any(output.iterdir()):
            raise ValueError("Output directory must be new or empty")
        output.mkdir(parents=True, exist_ok=True)
        cloud, reference = output / "cloud.ply", output / "reference.json"
        if args.replay:
            previous = json.loads((output / "summary.json").read_text(encoding="utf-8"))
            if (previous["source_sha256"] != sha256(model) or previous["noise_sigma_mm"] != noise.sigma_mm
                    or previous["ransac_seed"] != args.seed
                    or previous.get("sampling_seed", DEFAULT_SAMPLING_SEED) != sampling.sampling_seed
                    or previous.get("noise_seed", previous["ransac_seed"]) != noise.seed):
                raise ValueError("Replay source, noise and seed must match the saved case")
            cloud = output / ("cloud-noisy.ply" if noise.sigma_mm else "cloud.ply")
            if previous["cloud_sha256"] != sha256(cloud):
                raise ValueError("Saved replay cloud has changed")
            sampled = json.loads(reference.read_text(encoding="utf-8"))
            if not math.isclose(sampled.get("spacing_mm", math.nan), sampling.nominal_spacing_mm):
                raise ValueError("Replay sampling spacing does not match; regenerate the validation cloud")
            if sampled.get("edge_fidelity_enabled", False):
                raise ValueError("Showcase edge-fidelity samples cannot be used for correctness validation")
            clean_hash = previous["clean_cloud_sha256"]
            archive = output / "history" / str(time.time_ns())
            archive.mkdir(parents=True)
            for name in ("summary.json", "README.md", "analyze.json", "analyze.log", "analyze.segmented.ply", "analyze.segmented.json",
                         "analyze-client.json", "analyze-client.log", "analyze-client.segmented.ply", "analyze-client.segmented.json"):
                source = output / name
                if source.is_file():
                    source.rename(archive / name)
        else:
            sampled = run_stage(engine, output, "sample", step_sample_arguments(model, reference, cloud, sampling))
            clean_hash = sha256(cloud)
        metadata = step_cloud_metadata(sampled, sampling)
        if not args.replay:
            write_cloud_metadata(cloud, metadata)
            if noise.sigma_mm:
                noisy = output / "cloud-noisy.ply"
                add_ply_noise(cloud, noisy, noise, {**metadata, "source": "noisy_step_samples", "sigma_mm": noise.sigma_mm})
                cloud = noisy
        os.environ["PCAD_RANSAC_SEED"] = str(args.seed)
        reports = {}
        for mode in (["analyze"] if args.skip_client else ["analyze", "analyze-client"]):
            reports[mode] = run_stage(engine, output, mode,
                [str(cloud), str(output / f"{mode}.json"), str(reference), str(args.tolerance)])
        passed = all(report.get("complete_surface_recognition", False) for report in reports.values())
        summary = {
            "schema": "paramcad.step-surface-validation", "version": 1,
            "status": "passed" if passed else "failed", "complete_cad_fit": False,
            "reference_labels_used_by_recognition": False,
            "source_step": str(model), "source_sha256": sha256(model),
            "cloud": str(cloud), "clean_cloud_sha256": clean_hash, "cloud_sha256": sha256(cloud),
            "unit": "mm", "noise_sigma_mm": noise.sigma_mm, "noise_seed": noise.seed, "ransac_seed": args.seed,
            "sampling_seed": sampling.sampling_seed, "sampling": metadata,
            "required_per_face_coverage": 0.98, "tolerance_mm": args.tolerance,
            "points": sampled["points"], "solid_instances": sampled["solid_count"], "faces": sampled["face_count"],
            "results": {mode: {key: report[key] for key in
                ("status", "recognized_faces", "total_faces", "recognized_solids", "total_solids", "point_coverage", "elapsed_seconds", "segmented_cloud")}
                for mode, report in reports.items()},
        }
        write_json(output / "summary.json", summary)
        rows = [f"| {mode} | {r['recognized_faces']}/{r['total_faces']} | {r['recognized_solids']}/{r['total_solids']} | {r['point_coverage']:.4%} |"
                for mode, r in reports.items()]
        (output / "README.md").write_text(
            "# STEP surface validation\n\n"
            f"Source: `{model}`. Cloud: `{cloud.name}`, {sampled['points']:,} points in mm.\n\n"
            "| Path | Recognized faces | Solids with all faces recognized | Point coverage |\n"
            "| --- | --- | --- | --- |\n" + "\n".join(rows) + "\n\n"
            "Each face requires at least 98% correctly typed support and displayed point labels. "
            "The reference topology is read only after detection. Solid counts summarize reference "
            "face completeness; they do not assert independent assembly-instance segmentation.\n\n"
            "This validates analytic surfaces and segmentation. It does not certify a closed, "
            "editable CAD model or a reconstructed STEP.\n", encoding="utf-8")
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 0 if passed else 1
    except (OSError, ValueError, RuntimeError, KeyError) as error:
        print(str(error), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
