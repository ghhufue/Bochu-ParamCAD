"""Compare extracted and engineering contours against ground truth."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

CONTOUR_STYLES = {
    "truth": ("Ground truth", "#c36124", "--", 1.35),
    "extracted": ("Extracted contour", "#007f91", "-", 2.2),
    "engineering": ("Engineering contour", "#6939ac", "-.", 1.8),
}


def dense_ring(ring, step):
    chunks = []
    for a, b in zip(ring, np.roll(ring, -1, axis=0)):
        count = max(1, math.ceil(np.linalg.norm(b - a) / step))
        local = np.linspace(0, 1, count, endpoint=False)[:, None]
        chunks.append(a + local * (b - a))
    return np.concatenate(chunks)


def sample_circle(circle, start, sweep, step, minimum):
    count = max(minimum, math.ceil(abs(sweep) * circle["radius"] / step))
    angles = start + np.linspace(0, sweep, count, endpoint=False)
    return np.asarray(circle["center"]) + circle["radius"] * np.column_stack((np.cos(angles), np.sin(angles)))


def engineering_ring(ring, step):
    if ring["circle"] is not None:
        return sample_circle(ring["circle"], 0, 2 * math.pi, step, 16)
    vertices = np.asarray(ring["polyline"])
    arcs = ring["arcs"] or [None] * len(vertices)
    if len(vertices) < 2 or len(arcs) != len(vertices):
        raise ValueError("Invalid engineering polyline or arc indexing")
    return np.concatenate([
        sample_circle(arc, arc["start_angle"], arc["sweep"], step, 2) if arc else a[None, :]
        for a, arc in zip(vertices, arcs)
    ])


def rings_of(contours, convert):
    rings = [convert(ring) for contour in contours for ring in [contour["outer"], *contour["holes"]]]
    if any(ring.ndim != 2 or ring.shape[1] != 2 or len(ring) < 3 or not np.isfinite(ring).all() for ring in rings):
        raise ValueError("Invalid closed ring")
    return rings


def directed_distances(source, rings):
    """Return distances to the nearest segment across several independently closed rings."""
    target = np.concatenate(rings)
    direction = np.concatenate([np.roll(ring, -1, axis=0) - ring for ring in rings])
    length2 = np.sum(direction ** 2, axis=1)
    safe_length2 = np.where(length2 > 0, length2, 1)
    distances, nearest = [], []
    for start in range(0, len(source), 128):
        offsets = source[start:start + 128, None, :] - target
        fraction = np.clip(np.einsum("ijk,jk->ij", offsets, direction) / safe_length2, 0, 1)
        delta = offsets - fraction[..., None] * direction
        distance2 = np.einsum("ijk,ijk->ij", delta, delta)
        indexes = np.argmin(distance2, axis=1)
        rows = np.arange(len(indexes))
        distances.append(np.sqrt(distance2[rows, indexes]))
        nearest.append(target[indexes] + fraction[rows, indexes, None] * direction[indexes])
    return np.concatenate(distances), np.concatenate(nearest)


def statistics(distances):
    return {"max": float(np.max(distances)), "p95": float(np.percentile(distances, 95)),
            "rms": float(np.sqrt(np.mean(distances ** 2)))}


def measure(truth_rings, candidate_rings, step):
    reference = np.concatenate(truth_rings)
    dense = np.concatenate([dense_ring(ring, step) for ring in candidate_rings])
    forward, nearest_candidate = directed_distances(reference, candidate_rings)
    reverse, nearest_truth = directed_distances(dense, truth_rings)
    i, j = int(np.argmax(forward)), int(np.argmax(reverse))
    worst_pair = ((reference[i], nearest_candidate[i]) if forward[i] >= reverse[j]
                  else (dense[j], nearest_truth[j]))
    return {"forward": forward, "reverse": reverse, "maximum": float(max(forward[i], reverse[j])),
            "worst_pair": worst_pair}


def draw_rings(axes, key, rings, solid=False):
    label, color, style, width = CONTOUR_STYLES[key]
    for index, ring in enumerate(rings):
        axes.plot(*np.vstack((ring, ring[0])).T, "-" if solid else style, color=color,
                  linewidth=width, label=label if index == 0 else None)


def configure_geometry_axes(axes, lower, upper):
    axes.set(xlim=(lower[0], upper[0]), ylim=(lower[1], upper[1]), xlabel="X (mm)", ylabel="Y (mm)")
    axes.set_aspect("equal", adjustable="box")
    axes.set_axisbelow(True)
    axes.grid(color="#e9edf0")


def plot_comparison(output, case, truth_rings, extracted_rings, engineered_rings,
                    sample_points, extracted_measure, engineering_measure, engineering_status, verdict):
    vertices = np.concatenate([*truth_rings, *extracted_rings, *engineered_rings])
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    margin = .06 * np.max(upper - lower)
    limits = (lower - margin, upper + margin)
    fig = plt.figure(figsize=(14, 8.6), layout="constrained")
    grid = fig.add_gridspec(2, 3, height_ratios=[1, 1.27])
    fig.suptitle(case["id"].replace("_", " ").title(), x=.025, ha="left", fontsize=18, fontweight="semibold")
    layers = (
        ("truth", truth_rings, ""),
        ("extracted", extracted_rings, "No closed boundary extracted"),
        ("engineering", engineered_rings, {
            "not_run": "Engineering fit was not run",
            "no_input_boundary": "No extracted boundary to fit",
        }.get(engineering_status, engineering_status.replace("_", " ").capitalize())),
    )
    for column, (key, rings, empty_message) in enumerate(layers):
        axes = fig.add_subplot(grid[0, column])
        label, color, _, _ = CONTOUR_STYLES[key]
        axes.set_title(label, loc="left", color=color)
        configure_geometry_axes(axes, *limits)
        if rings:
            draw_rings(axes, key, rings, solid=True)
        else:
            axes.text(.5, .5, empty_message, transform=axes.transAxes, ha="center", va="center", color="#4d5660")

    geometry = fig.add_subplot(grid[1, :2])
    distance_plot = fig.add_subplot(grid[1, 2])
    geometry.set_title("Contour overlay", loc="left")
    configure_geometry_axes(geometry, *limits)
    geometry.scatter(*sample_points.T, s=4, color="#7a8288", alpha=.35, label="Interior point cloud", linewidths=0)
    # Draw the dashed reference last so exact agreement remains visible.
    draw_rings(geometry, "extracted", extracted_rings)
    draw_rings(geometry, "engineering", engineered_rings)
    draw_rings(geometry, "truth", truth_rings)
    if extracted_measure:
        for label, measurements, color in (
            ("Extracted", extracted_measure, "#007f91"),
            ("Engineering", engineering_measure, "#6939ac"),
        ):
            if not measurements:
                continue
            ordered = np.sort(np.r_[measurements["forward"], measurements["reverse"]])
            distance_plot.plot(ordered, np.linspace(0, 100, len(ordered)), color=color, linewidth=2,
                               label=f"{label} · max {measurements['maximum']:.3g} mm")
        marked = engineering_measure or extracted_measure
        if marked["maximum"] > 1e-8:
            first, last = marked["worst_pair"]
            geometry.plot(*np.vstack((first, last)).T, color="#a31c45", marker="o", markersize=3,
                          linewidth=2, label="Largest engineering gap" if engineering_measure else "Largest extracted gap")
        distance_plot.set_xlabel("Distance (mm)")
        distance_plot.set_ylabel("Cumulative samples (%)")
        distance_plot.set_ylim(0, 101)
        maximum = max(extracted_measure["maximum"], (engineering_measure or extracted_measure)["maximum"])
        distance_plot.set_xlim(left=0, right=max(.005, 1.06 * maximum))
        distance_plot.grid(color="#e8e8e8")
        distance_plot.legend(loc="lower right", frameon=False)
        distance_plot.set_title("Bidirectional distances to truth", loc="left")
        if engineering_status not in ("ok", "not_run"):
            distance_plot.text(.04, .94, f"Engineering · {engineering_status.replace('_', ' ')}",
                               transform=distance_plot.transAxes, va="top")
    else:
        distance_plot.set_axis_off()
        distance_plot.text(.04, .75, verdict.replace("_", " "), fontsize=13, transform=distance_plot.transAxes, wrap=True)
    geometry.legend(loc="upper center", bbox_to_anchor=(.5, -.19), ncol=3, frameon=False)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def compare(case_directory, output):
    truth = json.loads((case_directory / "truth.json").read_text(encoding="utf-8"))
    extracted = json.loads((case_directory / "contours.json").read_text(encoding="utf-8"))
    engineering_path = case_directory / "engineering.json"
    engineering = json.loads(engineering_path.read_text(encoding="utf-8")) if engineering_path.is_file() else None
    if (truth.get("schema"), truth.get("version")) != ("paramcad.point-cloud-boundary.truth", 1):
        raise ValueError("Unsupported point-cloud boundary truth schema")
    case = truth["case"]
    step = truth["truth_step"]
    truth_rings = rings_of(truth["contours"], np.asarray)
    extracted_rings = rings_of(extracted["contours"], np.asarray)
    true_holes = [len(shape["holes"]) for shape in truth["contours"]]
    extracted_holes = [len(shape["holes"]) for shape in extracted["contours"]]
    ring_ids = [(region, ring) for region, holes in enumerate(true_holes) for ring in range(holes + 1)]
    expected = case.get("expected_status", "closed_boundary")
    status = "closed_boundary" if extracted_rings else "no_closed_boundary"
    result = {"id": case["id"], "points": truth["point_count"], "unique_points": extracted["unique_points"],
              "status": status, "expected_status": expected, "expected_holes_by_region": true_holes,
              "extracted_holes_by_region": extracted_holes, "boundary_vertices": sum(map(len, extracted_rings)),
              "alpha_radius": extracted["alpha_radius"], "simplification_tolerance": extracted["simplification_tolerance"]}
    extracted_measure = None
    verdict = "ok"
    if extracted_rings:
        extracted_measure = measure(truth_rings, extracted_rings, step)
        forward, reverse, maximum = (extracted_measure[key] for key in ("forward", "reverse", "maximum"))
        offsets = np.cumsum([0, *map(len, truth_rings)])
        ring_metrics = [{"region": region_id, "ring": ring_id,
                         "truth_to_extracted": statistics(forward[offsets[i]:offsets[i + 1]])}
                        for i, (region_id, ring_id) in enumerate(ring_ids)]
        result.update(truth_to_extracted=statistics(forward), extracted_to_truth=statistics(reverse),
                      max_truth_deviation=maximum, truth_rings=ring_metrics)
        if sorted(true_holes) != sorted(extracted_holes):
            verdict = "topology_mismatch"
        elif maximum > case.get("max_truth_deviation", math.inf):
            verdict = "truth_error_limit"
    if status != expected:
        verdict = "unexpected_extraction_status"
    elif status == "no_closed_boundary":
        verdict = "expected_no_boundary"
    engineered_rings, engineering_measure = [], None
    engineering_status = "not_run"
    if engineering is not None:
        if (engineering.get("schema"), engineering.get("version")) != ("paramcad.engineering-contours", 1):
            raise ValueError("Unsupported engineering contour schema")
        engineering_status = engineering["status"]
        expected_engineering = case.get("expected_engineering_status",
                                        "ok" if expected == "closed_boundary" else "no_input_boundary")
        engineered_holes = [len(shape["holes"]) for shape in engineering["contours"]]
        result["engineering"] = {
            "status": engineering_status, "expected_status": expected_engineering, "holes_by_region": engineered_holes,
            "options": engineering["options"], "edges": engineering["edge_count"],
            "circles": engineering["circle_count"], "arcs": engineering["arc_count"],
            "core_maximum_deviation_from_extracted": engineering["maximum_deviation"],
            "core_p95_deviation_from_extracted": engineering["p95_deviation"],
        }
        engineering_verdict = "ok"
        if engineering_status != expected_engineering:
            engineering_verdict = "unexpected_engineering_status"
        if engineering_status == "ok":
            engineered_rings = rings_of(engineering["contours"], lambda ring: engineering_ring(ring, step))
            engineering_measure = measure(truth_rings, engineered_rings, step)
            result["engineering"].update(truth_to_engineering=statistics(engineering_measure["forward"]),
                                         engineering_to_truth=statistics(engineering_measure["reverse"]),
                                         max_truth_deviation=engineering_measure["maximum"])
            if engineered_holes != extracted_holes:
                engineering_verdict = "engineering_topology_mismatch"
            elif engineering_measure["maximum"] > case.get("engineering", {}).get("max_truth_deviation", math.inf):
                engineering_verdict = "engineering_truth_error_limit"
        if verdict in ("ok", "expected_no_boundary") and engineering_verdict != "ok":
            verdict = engineering_verdict
    result["verdict"] = verdict
    with (case_directory / "points.csv").open(encoding="ascii", newline="") as stream:
        points = np.asarray([(float(row["x"]), float(row["y"])) for row in csv.DictReader(stream)])
    output.mkdir(parents=True, exist_ok=True)
    plot_comparison(output / "comparison.png", case, truth_rings, extracted_rings, engineered_rings, points,
                    extracted_measure, engineering_measure, engineering_status, verdict)
    (output / "metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return result


if __name__ == "__main__":
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from result_paths import new_run_directory

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case_directory", type=Path)
    parser.add_argument("--output", type=Path, help="Defaults to a new run under validation/results/boundary_fitting/runs.")
    args = parser.parse_args()
    output = args.output or new_run_directory() / args.case_directory.resolve().name
    print(json.dumps(compare(args.case_directory, output), indent=2))
    print(output / "comparison.png", file=sys.stderr)
