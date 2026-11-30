"""Sample trimmed STEP B-Rep faces with the native validation executable."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess

if __package__:
    from .surface_sampling import DEFAULT_SAMPLING_SEED, NoiseOptions, SamplingOptions, add_ply_noise, write_cloud_metadata
else:
    from surface_sampling import DEFAULT_SAMPLING_SEED, NoiseOptions, SamplingOptions, add_ply_noise, write_cloud_metadata

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_ENGINE = ROOT / "apps" / "ParamCAD Studio" / "build" / "msvc-debug" / "Release" / "cad_reconstruction_validation.exe"


def step_sample_arguments(model, reference, cloud, options, preserve_edges=False):
    if options.count is not None:
        raise ValueError("STEP sampling requires an area density or nominal spacing")
    arguments = [str(model), str(reference), str(cloud), format(options.nominal_spacing_mm, ".17g")]
    if preserve_edges:
        arguments.append("--preserve-edges")
    if options.sampling_seed != DEFAULT_SAMPLING_SEED:
        arguments.extend(("--seed", str(options.sampling_seed)))
    return arguments


def step_cloud_metadata(report, options):
    faces = report["faces"]
    area = sum(face["area_mm2"] for face in faces)
    count = sum(face.get("interior_point_count", face["point_count"] - face.get("edge_point_count", 0))
                for face in faces)
    actual_seed = int(report.get("sampling_seed", DEFAULT_SAMPLING_SEED))
    if actual_seed != options.sampling_seed:
        raise RuntimeError("Native STEP sampling used a different random seed")
    return {"source": "analytic_step_sampling", "spacing_mm": report["spacing_mm"],
            "edge_fidelity_enabled": report.get("edge_fidelity_enabled", False),
            "edge_point_count": report.get("edge_point_count", 0), **options.metadata(area, count)}


def sample_step(model, output, options=SamplingOptions(), noise=NoiseOptions(),
                executable=DEFAULT_ENGINE, preserve_edges=False):
    model, output, executable = (Path(path).resolve() for path in (model, output, executable))
    if not model.is_file() or model.suffix.lower() not in {".step", ".stp"}:
        raise ValueError("Expected an existing STEP/STP model")
    if not executable.is_file():
        raise ValueError(f"Build the cad_reconstruction_validation target or pass --executable: {executable}")
    cloud, reference = output / "cloud.ply", output / "reference.json"
    arguments = step_sample_arguments(model, reference, cloud, options, preserve_edges)
    if output.exists() and any(output.iterdir()):
        raise ValueError("Sampling output directory must be new or empty")
    output.mkdir(parents=True, exist_ok=True)
    log_path = output / "sample.log"
    with log_path.open("w", encoding="utf-8") as log:
        result = subprocess.run([str(executable), "sample", *arguments], stdout=log, stderr=subprocess.STDOUT)
    report = json.loads(reference.read_text(encoding="utf-8")) if reference.is_file() else {}
    if result.returncode or report.get("status") != "sampled" or not cloud.is_file():
        raise RuntimeError(f"STEP sampling failed with exit {result.returncode}. See {log_path}")
    metadata = step_cloud_metadata(report, options)
    write_cloud_metadata(cloud, metadata)
    observed = cloud
    if noise.sigma_mm:
        observed = output / "cloud-noisy.ply"
        add_ply_noise(cloud, observed, noise, metadata)
    return observed, reference


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--executable", type=Path, default=DEFAULT_ENGINE)
    density = parser.add_mutually_exclusive_group()
    density.add_argument("--spacing", type=float, help="Nominal point spacing in mm. Defaults to 0.5.")
    density.add_argument("--density", type=float, help="Nominal points per square millimetre.")
    parser.add_argument("--sampling-seed", type=int, default=DEFAULT_SAMPLING_SEED)
    parser.add_argument("--noise", type=float, default=0., help="Independent XYZ Gaussian noise sigma in mm.")
    parser.add_argument("--noise-seed", type=int, default=DEFAULT_SAMPLING_SEED)
    parser.add_argument("--preserve-edges", action="store_true")
    args = parser.parse_args()
    output = args.output or ROOT / "validation" / "results" / "step_sampling" / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    try:
        observed, reference = sample_step(args.model, output,
            SamplingOptions(spacing_mm=args.spacing, density_points_per_mm2=args.density, sampling_seed=args.sampling_seed),
            NoiseOptions(args.noise, args.noise_seed), args.executable, args.preserve_edges)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(2, f"{error}\n")
    print(observed)
    print(reference)
