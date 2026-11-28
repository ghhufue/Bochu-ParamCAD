"""Stable on-disk protocol for calibrated image evidence."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path

import cv2
import numpy as np

REQUEST = "paramcad.image-evidence.request"
RESPONSE = "paramcad.image-evidence.response"
EDGE_KINDS = {"unclassified", "occlusion", "crease", "reflectance", "illumination"}


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8-sig"))


def write_json(path: Path, value) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def read_rgb(path: Path) -> np.ndarray:
    image = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if image is None:
        raise ValueError(f"Cannot read image {path}")
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def write_png(path: Path, image: np.ndarray) -> None:
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise ValueError(f"Cannot encode {path}")
    encoded.tofile(path)


@dataclass(frozen=True)
class Request:
    image: np.ndarray
    K: np.ndarray
    distortion: np.ndarray
    camera_to_world: np.ndarray
    depth_mm: np.ndarray | None = None
    roi: tuple[int, int, int, int] | None = None
    inside_seeds: tuple[tuple[float, float], ...] = ()


@dataclass
class Evidence:
    edge_maps: dict[str, np.ndarray] = field(default_factory=dict)
    regions: list[np.ndarray] = field(default_factory=list)
    normals: np.ndarray | None = None


def load_request(path: Path) -> Request:
    spec = read_json(path)
    if spec.get("schema") != REQUEST or spec.get("version") != 1:
        raise ValueError("Unsupported image evidence request")
    camera = spec["camera"]
    image = read_rgb(path.parent / spec["image"])
    h, w = image.shape[:2]
    K = np.asarray(camera["K"], dtype=np.float64)
    pose = np.asarray(camera["camera_to_world"], dtype=np.float64)
    distortion = np.asarray(camera.get("distortion", [0, 0, 0, 0]), dtype=np.float64)
    if (w, h) != (camera["width"], camera["height"]) or K.shape != (3, 3) or pose.shape != (4, 4):
        raise ValueError("Inconsistent calibrated image dimensions or matrices")
    if (distortion.shape != (4,) or not np.isfinite(distortion).all() or
            not np.isfinite(K).all() or not np.isfinite(pose).all() or min(K[0, 0], K[1, 1]) <= 0 or
            not np.allclose(K[2], [0, 0, 1]) or K[0, 1] != 0 or K[1, 0] != 0 or
            not np.allclose(pose[3], [0, 0, 0, 1]) or
            not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-6) or
            not np.isclose(np.linalg.det(pose[:3, :3]), 1, atol=1e-6)):
        raise ValueError("Expected a calibrated right-handed perspective camera")
    depth = None
    if spec.get("depth") is not None:
        depth_spec = spec["depth"]
        if depth_spec.get("unit") != "mm" or depth_spec.get("definition") != "camera_z":
            raise ValueError("Depth must be camera-Z millimetres")
        depth = np.load(path.parent / depth_spec["path"], allow_pickle=False)
        if depth.shape != (h, w) or depth.dtype != np.float32 or np.isinf(depth).any() or (depth <= 0).any():
            raise ValueError("Depth must be float32, positive where measured and NaN when absent")
    roi = spec.get("roi_xywh")
    if roi is not None:
        x, y, rw, rh = roi
        if any(type(v) is not int for v in roi) or x < 0 or y < 0 or min(rw, rh) <= 0 or x+rw > w or y+rh > h:
            raise ValueError("ROI must be inside the original image")
    seeds = tuple(tuple(p) for p in spec.get("inside_seeds", []))
    if any(len(p) != 2 or not (0 <= p[0] < w and 0 <= p[1] < h) for p in seeds):
        raise ValueError("Seeds must be inside the original image")
    return Request(image, K, distortion, pose, depth, tuple(roi) if roi is not None else None, seeds)


def apply_roi(request: Request, result: Evidence) -> Evidence:
    if request.roi is None:
        return result
    x, y, w, h = request.roi
    inside = np.zeros(request.image.shape[:2], dtype=bool)
    inside[y:y+h, x:x+w] = True
    maps = {kind: mask & inside for kind, mask in result.edge_maps.items()}
    regions = [mask & inside for mask in result.regions]
    normals = None if result.normals is None else np.where(inside[..., None], result.normals, 0)
    return Evidence(maps, [mask for mask in regions if mask.any()], normals)


def trace_edges(mask: np.ndarray):
    """Emit a path between each pair of junctions, plus isolated closed loops."""
    points = {tuple(pixel) for pixel in np.argwhere(mask).tolist()}
    neighbors = {}
    for y, x in points:
        adjacent = []
        for dy, dx in ((-1, 0), (0, -1), (0, 1), (1, 0), (-1, -1), (-1, 1), (1, -1), (1, 1)):
            other = y+dy, x+dx
            if other in points and (not dx or not dy or
                                    ((y+dy, x) not in points and (y, x+dx) not in points)):
                adjacent.append(other)
        neighbors[(y, x)] = adjacent
    used = set()
    # First trace open fragments. Remaining degree-two pixels belong to loops.
    starts = sorted(points, key=lambda point: (len(neighbors[point]) == 2, point))
    for start in starts:
        for other in neighbors[start]:
            if (start, other) in used:
                continue
            path = [start]
            previous, current = start, other
            while (previous, current) not in used:
                used.update(((previous, current), (current, previous)))
                path.append(current)
                if current == start or len(neighbors[current]) != 2:
                    break
                follow = next(point for point in neighbors[current] if point != previous)
                previous, current = current, follow
            yield [[x+.5, y+.5] for y, x in path]


def save_response(output: Path, detector: str, evidence: Evidence, shape: tuple[int, int]) -> None:
    output.mkdir(parents=True, exist_ok=False)
    edge_maps, edges = {}, []
    for kind, mask in evidence.edge_maps.items():
        if kind not in EDGE_KINDS or mask.shape != shape or mask.dtype != np.bool_:
            raise ValueError(f"Invalid edge map {kind}")
        name = f"edges-{kind}.png"
        raster = mask.astype(np.uint8)*255
        write_png(output / name, raster)
        edge_maps[kind] = name
        for pixels in trace_edges(mask):
            edges.append({"kind": kind, "pixels": pixels, "confidence": None})
    regions = []
    for index, mask in enumerate(evidence.regions):
        if mask.shape != shape or mask.dtype != np.bool_:
            raise ValueError("Invalid region mask")
        name = f"region-{index:03}.png"
        write_png(output / name, mask.astype(np.uint8)*255)
        regions.append({"mask": name, "confidence": None})
    normals = None
    if evidence.normals is not None:
        if evidence.normals.shape != (*shape, 3) or not np.isfinite(evidence.normals).all():
            raise ValueError("Invalid normal field")
        normals = "normals.npy"
        np.save(output / normals, evidence.normals.astype(np.float32), allow_pickle=False)
    write_json(output / "response.json", {
        "schema": RESPONSE, "version": 1, "detector": detector,
        "width": shape[1], "height": shape[0], "edges": edges, "edge_maps": edge_maps,
        "regions": regions, "camera_normals": normals,
    })
