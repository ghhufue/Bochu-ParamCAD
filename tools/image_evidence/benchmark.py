"""Evaluate all adapters against the same visible geometric references."""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
import time

import cv2
import numpy as np

from .contract import load_request, read_json, save_response, write_json, write_png


def near(mask, tolerance):
    y, x = np.ogrid[-tolerance:tolerance+1, -tolerance:tolerance+1]
    kernel = (x*x+y*y <= tolerance*tolerance).astype(np.uint8)
    return cv2.dilate(mask.astype(np.uint8), kernel) != 0


def boundary_score(prediction, truth, tolerance):
    predicted_count, truth_count = int(prediction.sum()), int(truth.sum())
    if not truth_count and not predicted_count:
        return None
    precision = (prediction & near(truth, tolerance)).sum()/max(1, predicted_count)
    recall = (truth & near(prediction, tolerance)).sum()/max(1, truth_count)
    return {
        "precision": float(precision), "recall": float(recall),
        "f1": float(2*precision*recall/(precision+recall)) if precision+recall else 0.,
    }


def mean_plane_iou(predictions, truth, valid):
    ious = []
    for region in truth:
        target = region & valid
        if target.sum() < 100:
            continue
        best = 0.
        for proposal in predictions:
            proposal = proposal & valid
            best = max(best, (proposal & target).sum()/(proposal | target).sum())
        ious.append(best)
    return float(np.mean(ious)) if ious else None


@lru_cache(maxsize=3)
def cloud_positions(path: Path):
    # The Studio structured-light writer stores one binary little-endian row
    # per vertex with the named float positions and byte colours.
    types = {"float": "<f4", "float32": "<f4", "uchar": "u1", "uint8": "u1", "double": "<f8"}
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply":
            raise ValueError(f"Invalid PLY {path}")
        props, count, section, encoding = [], 0, None, None
        for line in stream:
            tokens = line.decode("ascii").split()
            if not tokens:
                continue
            if tokens[0] == "format":
                encoding = tokens[1]
            if tokens[0] == "element":
                section = tokens[1]
                if section == "vertex":
                    count = int(tokens[2])
            if tokens[0] == "property" and section == "vertex":
                props.append((tokens[2], types[tokens[1]]))
            if tokens[0] == "end_header":
                break
        if encoding != "binary_little_endian" or count <= 0:
            raise ValueError(f"Unsupported structured-light PLY {path}")
        data = np.fromfile(stream, dtype=np.dtype(props), count=count)
    return np.column_stack([data[name] for name in ("x", "y", "z")])


def fused_overlap(path, request):
    pose, K, depth = request.camera_to_world, request.K, request.depth_mm
    h, w = depth.shape
    local = (cloud_positions(path)-pose[:3, 3]) @ pose[:3, :3]
    local = local[local[:, 2] > 0]
    uv = np.floor((local @ K.T)[:, :2]/local[:, 2, None]).astype(int)
    in_image = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    uv = uv[in_image]
    reprojected = np.full((h, w), np.inf)
    np.minimum.at(reprojected, (uv[:, 1], uv[:, 0]), local[in_image, 2])
    matched = np.zeros((h, w), dtype=bool)
    padded = np.pad(reprojected, 1, constant_values=np.inf)
    for dy in range(3):
        for dx in range(3):
            matched |= np.abs(padded[dy:dy+h, dx:dx+w]-depth) <= .8
    valid = np.isfinite(depth)
    return float((matched & valid).sum()/max(1, valid.sum()))


def evaluate(dataset: Path, output: Path, name: str, detector, tolerance: int = 2,
             keep_examples: bool = False) -> None:
    spec = read_json(dataset)
    if spec.get("schema") != "paramcad.image-evidence.dataset" or spec.get("version") != 1:
        raise ValueError("Unsupported image evidence dataset")
    output.mkdir(parents=True, exist_ok=False)
    rows = []
    examples = set()
    for item in spec["items"]:
        if name == "opencv-rgbd" and item["modality"] != "rgbd":
            continue
        request = load_request(dataset.parent / item["request"])
        with np.load(dataset.parent / item["reference"], allow_pickle=False) as bundle:
            depth, truth_normals, silhouette, internal, regions = (
                bundle[key] for key in ("depth", "normals", "silhouette", "internal", "regions"))
        start = time.perf_counter()
        evidence = detector(request)
        elapsed = (time.perf_counter()-start)*1000
        pred = np.zeros(depth.shape, dtype=bool)
        for kind, mask in evidence.edge_maps.items():
            if kind in ("unclassified", "crease", "occlusion"):
                pred |= mask
        # Score inner geometry separately from the external silhouette.
        interior = ~near(silhouette, tolerance)
        has_depth = name == "opencv-rgbd"
        valid = np.isfinite(request.depth_mm) if has_depth else np.ones(depth.shape, dtype=bool)
        row = {"id": item["id"], "case": item["case"], "modality": item["modality"], "ms": elapsed}
        if not has_depth:
            row["edges"] = boundary_score(pred, silhouette | internal, tolerance)
            row["silhouette_recall"] = float((silhouette & near(pred, tolerance)).sum()/silhouette.sum())
        covered = near(valid, 1) if has_depth else valid
        row["interior"] = boundary_score(pred & interior, internal & interior & covered, tolerance)
        if has_depth:
            visible = np.isfinite(depth)
            row["visible_depth_coverage"] = float((visible & valid).sum()/visible.sum())
            row["plane_iou_where_measured"] = mean_plane_iou(evidence.regions, regions, valid)
            row["plane_iou_full_image"] = mean_plane_iou(evidence.regions, regions, np.ones_like(valid))
            row["fused_depth_overlap"] = fused_overlap(dataset.parent / item["fused_cloud"], request)
        if evidence.normals is not None:
            good = np.isfinite(depth) & (np.linalg.norm(evidence.normals, axis=-1) > .5)
            dot = (evidence.normals*truth_normals).sum(axis=-1)[good]
            if dot.size:
                row["normal_error_deg"] = float(np.mean(np.degrees(np.arccos(np.clip(dot, -1, 1)))))
        rows.append(row)
        group = (item["case"], item["modality"])
        # The first RGB oblique view and the first scan station are fixed examples.
        if keep_examples and group not in examples:
            examples.add(group)
            example = output / "examples" / item["id"]
            save_response(example, name, evidence, depth.shape)
            overlay = cv2.cvtColor(request.image, cv2.COLOR_RGB2BGR)
            overlay[near(silhouette | internal, 1)] = (80, 170, 250)
            overlay[pred] = (70, 245, 70)
            write_png(example / "comparison.png", overlay)
    report = {"name": name, "tolerance_px": tolerance, "views": rows,
              "summary": {modality: summarize([r for r in rows if r["modality"] == modality])
                          for modality in sorted({r["modality"] for r in rows})}}
    write_json(output / "metrics.json", report)
    print(report["summary"], flush=True)


def summarize(rows):
    summary = {"views": len(rows), "median_ms": float(np.median([row["ms"] for row in rows]))}
    for key in ("edges", "interior", "silhouette_recall", "normal_error_deg",
                "visible_depth_coverage", "fused_depth_overlap",
                "plane_iou_where_measured", "plane_iou_full_image"):
        values = [row[key] for row in rows if row.get(key) is not None]
        if values:
            summary[key] = ({metric: float(np.mean([v[metric] for v in values])) for metric in values[0]}
                            if isinstance(values[0], dict) else float(np.mean(values)))
    return summary
