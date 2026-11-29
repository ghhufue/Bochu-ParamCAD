"""Rebuild the core executable and test point-cloud boundary extraction and engineering fitting."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

from dataset.build import build_dataset
from result_paths import ROOT, new_run_directory
from visualization.compare import compare

SUITE = Path(__file__).resolve().parent
CORE = ROOT / "core" / "geometric_reconstruction" / "src" / "contour_fitting"
DEFAULT_BUILD = ROOT / "artifacts" / "validation" / "boundary_fitting" / "build"


def cmake_cache(path):
    if not path.is_file():
        return {}
    return {key.split(":", 1)[0]: value for line in path.read_text(encoding="utf-8").splitlines()
            if line and not line.startswith(("//", "#")) and "=" in line
            for key, value in [line.split("=", 1)]}


def configure_args(build, supplied):
    if (build / "CMakeCache.txt").is_file():
        return supplied
    donor = {}
    for cache in (ROOT / "apps" / "ParamCAD Studio" / "build" / "msvc-debug" / "CMakeCache.txt",
                  ROOT / "artifacts" / "build-release" / "CMakeCache.txt"):
        donor = cmake_cache(cache)
        if donor.get("CMAKE_TOOLCHAIN_FILE") and Path(donor["CMAKE_TOOLCHAIN_FILE"]).is_file():
            break
    defaults = []
    toolchain = os.environ.get("CMAKE_TOOLCHAIN_FILE")
    if not toolchain:
        roots = [os.environ.get(key) for key in ("VCPKG_ROOT", "VCPKG_INSTALLATION_ROOT")]
        for path in [Path(root) / "scripts" / "buildsystems" / "vcpkg.cmake" for root in roots if root] + [
            Path(donor.get("CMAKE_TOOLCHAIN_FILE", ""))
        ]:
            if path.is_file():
                toolchain = str(path)
                break
    if toolchain and not any("CMAKE_TOOLCHAIN_FILE" in option or option.startswith("--toolchain") for option in supplied):
        defaults.append(f"-DCMAKE_TOOLCHAIN_FILE={toolchain}")
    if toolchain and donor.get("VCPKG_TARGET_TRIPLET") and not any("VCPKG_TARGET_TRIPLET" in x for x in supplied):
        defaults.append(f"-DVCPKG_TARGET_TRIPLET={donor['VCPKG_TARGET_TRIPLET']}")
    if (os.name == "nt" and donor.get("CMAKE_GENERATOR", "").startswith("Visual Studio")
            and not os.environ.get("CMAKE_GENERATOR") and not any(option.startswith("-G") for option in supplied)):
        defaults += ["-G", donor["CMAKE_GENERATOR"]]
        if donor.get("CMAKE_GENERATOR_PLATFORM") and not any(option.startswith("-A") for option in supplied):
            defaults += ["-A", donor["CMAKE_GENERATOR_PLATFORM"]]
    return defaults + supplied


def build_target(build, config, supplied):
    subprocess.run(["cmake", "-S", str(CORE), "-B", str(build), f"-DCMAKE_BUILD_TYPE={config}",
                    *configure_args(build, supplied)], check=True)
    subprocess.run(["cmake", "--build", str(build), "--config", config, "--target", "fit_contour",
                    "--parallel", "4"], check=True)
    location = build / f"fit_contour-{config}.path"
    if not location.is_file():
        raise RuntimeError(f"CMake did not generate the executable location for configuration {config}")
    executable = Path(location.read_text(encoding="utf-8").strip())
    if not executable.is_absolute() or not executable.is_file():
        raise RuntimeError(f"Build did not produce {executable}")
    return executable


def run_case(executable, case, directory):
    extraction = case.get("extraction", {})
    engineering = case.get("engineering", {})
    arguments = [str(executable), "--engineering", "points.csv", "contours.json", "engineering.json"]
    arguments += [str(extraction.get(key, "auto")) for key in ("alpha_radius", "simplification_tolerance")]
    arguments += [str(engineering.get(key, "auto")) for key in
                  ("spacing", "tolerance", "line_tolerance", "circle_tolerance", "maximum_edges")]
    completed = subprocess.run(arguments, cwd=directory, capture_output=True, text=True, encoding="utf-8",
                               errors="replace", timeout=120)
    if completed.returncode not in (0, 2, 3):
        raise RuntimeError(f"fit_contour exit {completed.returncode}: {completed.stderr.strip()}")
    extracted = json.loads((directory / "contours.json").read_text(encoding="utf-8"))
    fitted = json.loads((directory / "engineering.json").read_text(encoding="utf-8"))
    if ((completed.returncode != 2) != bool(extracted["contours"])
            or (completed.returncode == 0) != bool(fitted["contours"])
            or (completed.returncode == 0) != (fitted["status"] == "ok")
            or (completed.returncode == 2) != (fitted["status"] == "no_input_boundary")):
        raise RuntimeError("Native exit code and output statuses disagree")
    return compare(directory, directory)


def write_summary(output, build, results):
    summary = {"schema": "paramcad.point-cloud-boundary.run", "version": 1, "build": build, "cases": results}
    (output / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    rows = [
        "# Point-cloud boundary and engineering contour validation", "", f"Executable `{build['executable']}`", "",
        f"Build configuration `{build['configuration']}` and SHA-256 `{build['sha256']}`", "",
        "| Case visualization | Result | Points | Regions | Holes | Extracted max (mm) | Engineering max (mm) | Engineering status | Lines / arcs / circles |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |",
    ]
    for case in results:
        case_id = case["id"]
        link = case_id
        if "error" not in case:
            link = f"[{case_id}]({case_id}/comparison.png)"
        holes = case.get("extracted_holes_by_region")
        topology = f"{len(holes)} | {sum(holes)}" if holes is not None else "— | —"
        engineering = case.get("engineering", {})
        primitives = "—"
        if engineering.get("status") == "ok":
            edges, arcs, circles = (engineering[key] for key in ("edges", "arcs", "circles"))
            primitives = f"{edges - arcs - circles} / {arcs} / {circles}"
        maxima = [f"{result['max_truth_deviation']:.4g}" if "max_truth_deviation" in result else "—"
                  for result in (case, engineering)]
        rows.append(f"| {link} | {case['verdict']} | {case.get('points', '—')} | {topology} | "
                    f"{maxima[0]} | {maxima[1]} | {engineering.get('status', '—')} | {primitives} |")
    (output / "summary.md").write_text("\n".join(rows) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, default=SUITE / "dataset" / "cases.json")
    parser.add_argument("--case", action="append", default=[], help="Case ID to run. Repeat for several cases.")
    parser.add_argument("--build-dir", type=Path, default=DEFAULT_BUILD)
    parser.add_argument("--config", default="Release")
    parser.add_argument("--cmake-arg", action="append", default=[], help="Additional CMake configure argument.")
    parser.add_argument("--output", type=Path, help="Results directory. Defaults to a new run under validation/results/boundary_fitting/runs.")
    args = parser.parse_args()
    output = (args.output or new_run_directory()).resolve()
    if output.exists() and any(output.iterdir()):
        parser.error(f"Output directory already contains files: {output}")
    try:
        executable = build_target(args.build_dir.resolve(), args.config, args.cmake_arg)
        build = {"executable": str(executable), "configuration": args.config,
                 "sha256": hashlib.sha256(executable.read_bytes()).hexdigest()}
        cases = build_dataset(args.spec, output, args.case)
        results = []
        for case in cases:
            case_id = case["id"]
            try:
                result = run_case(executable, case, output / case_id)
            except (OSError, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as error:
                result = {"id": case_id, "verdict": "execution_error", "error": str(error)}
            results.append(result)
            print(f"{case_id}: {result['verdict']}" + (f" ({result['error']})" if "error" in result else ""), flush=True)
        write_summary(output, build, results)
        print(output / "summary.md")
        return int(any(result["verdict"] not in ("ok", "expected_no_boundary") for result in results))
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
