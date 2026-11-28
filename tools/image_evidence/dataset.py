"""Build calibrated test requests and independent tessellation references."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import numpy as np

from .contract import REQUEST, read_json, write_json
from .geometry import planar_regions, quaternion_rotation, reference, reference_edges

REPOSITORY = Path(__file__).resolve().parents[2]
MODELS = {
    "box": "level-01/box-through-hole/model.step",
    "u-channel": "level-04/u-channel-stepped-blind-hole/model.step",
    "cylinder": "level-01/cylinder/model.step",
}


def capture_studio(client: Path, output: Path, cases: list[str]) -> None:
    """Capture without texture through Studio and decode with its normal backend."""
    output.mkdir(parents=True, exist_ok=False)
    settings = {"image_width": 640, "image_height": 480,
                "ring1_shots": 4, "ring1_elevation_deg": -45, "ring2_shots": 0,
                "ring3_shots": 4, "ring4_shots": 4, "ring4_elevation_deg": 35,
                "ring5_shots": 0, "ring6_shots": 1, "ring7_shots": 0}
    overrides = [arg for k, v in settings.items() for arg in ("--set", f"capture.{k}={v}")]
    startupinfo = None
    if os.name == "nt":
        startupinfo = subprocess.STARTUPINFO()
        startupinfo.dwFlags |= subprocess.STARTF_USESHOWWINDOW

    def run(command, name, window=False):
        log = output / f"{name}.log"
        with log.open("wb") as stream:
            result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT,
                                    startupinfo=startupinfo if window else None, timeout=180)
        if result.returncode:
            raise RuntimeError(f"{name} failed ({result.returncode}); see {log}")

    for case in cases:
        model = REPOSITORY / "data/performance-validation" / MODELS[case]
        rgb = output / f"{case}-rgb"
        scan = output / f"{case}-scan"
        run([client, "--performance-capture", model, "--output", rgb, *overrides], f"{case}-rgb", window=True)
        run([client, "--structured-light-capture", model, "--output", scan, "--scan-stations", "6",
             "--scan-size", "640x480", "--projector-size", "256x256", "--scan-renderer", "vtk"],
            f"{case}-scan", window=True)
        run([sys.executable, REPOSITORY / "core/reconstruction/reconstruct_structured_light.py",
             "--capture", scan / "capture", "--output", scan / "decoded"], f"{case}-decode")
        print(f"{case}: Studio RGB and structured-light capture completed", flush=True)


def calibrated_views(rgb, capture, decode):
    info = read_json(rgb / "camera_info.json")
    for row in info["images"]:
        intrinsic = info["cameras"][row["camera"]]
        if intrinsic["model"] != "PINHOLE":
            raise ValueError("Studio benchmark requires pinhole captures")
        fx, fy, cx, cy = intrinsic["params"]
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
        pose = np.eye(4)
        pose[:3, :3] = quaternion_rotation(row["camera_to_world"]["qvec"])
        pose[:3, 3] = row["camera_to_world"]["position"]
        image = rgb / "images" / row["name"]
        yield image.stem, "rgb", image, K, pose, (intrinsic["height"], intrinsic["width"]), None

    scan = read_json(capture / "capture.json")
    devices = read_json(capture / scan["calibration"])["devices"]
    for station in scan["stations"]:
        camera = devices[station["camera_id"]]
        pose = np.array(station["rig_to_world"]) @ np.array(camera["device_to_rig"])
        white = next(frame for frame in station["frames"] if frame["pattern_id"] == "white")
        depth = decode / "stations" / station["id"] / "depth_camera_z_mm.npy"
        if not depth.is_file():
            raise FileNotFoundError(depth)
        yield (station["id"], "rgbd", capture / white["image"], np.array(camera["K"]), pose,
               (camera["height"], camera["width"]), depth)


def build_dataset(captures: Path, output: Path, cases: list[str]) -> None:
    output.mkdir(parents=True, exist_ok=False)
    items = []
    for case in cases:
        rgb = captures / f"{case}-rgb"
        capture = captures / f"{case}-scan" / "capture"
        decode = capture.parent / "decoded"
        scan = read_json(capture / "capture.json")
        geometry = read_json(capture / scan["scene"])["geometry"]
        vertices = np.asarray(geometry["positions"], dtype=np.float64)
        triangles = np.asarray(geometry["triangles"], dtype=np.int32)
        normals = np.asarray(geometry["normals"], dtype=np.float64)
        for name, modality, image, K, pose, shape, depth_path in calibrated_views(rgb, capture, decode):
            directory = output / case / modality / name
            directory.mkdir(parents=True)
            relative = lambda file: Path(os.path.relpath(file, directory)).as_posix()
            spec = {"schema": REQUEST, "version": 1, "image": relative(image), "camera": {
                "width": shape[1], "height": shape[0], "K": K.tolist(), "camera_to_world": pose.tolist(),
            }}
            if depth_path is not None:
                spec["depth"] = {"path": relative(depth_path), "unit": "mm", "definition": "camera_z"}
            write_json(directory / "request.json", spec)
            depth, hits, ray_normals = reference(vertices, triangles, normals, K, pose, shape)
            silhouette, internal = reference_edges(depth, ray_normals, K)
            if not silhouette.any() or not np.isfinite(depth).any():
                raise ValueError(f"Reference missing from {case}/{name}")
            np.savez_compressed(directory / "reference.npz", depth=depth, normals=ray_normals,
                                silhouette=silhouette, internal=internal,
                                regions=planar_regions(vertices, triangles, hits))
            item = {"id": f"{case}/{modality}/{name}", "case": case, "modality": modality,
                    "request": (directory / "request.json").relative_to(output).as_posix(),
                    "reference": (directory / "reference.npz").relative_to(output).as_posix()}
            if depth_path is not None:
                item["fused_cloud"] = Path(os.path.relpath(decode / "cloud.ply", output)).as_posix()
            items.append(item)
        print(f"{case}: {sum(item['case'] == case for item in items)} calibrated views", flush=True)
    write_json(output / "dataset.json", {"schema": "paramcad.image-evidence.dataset", "version": 1,
                                        "reference": "occt-tessellation-zbuffer", "items": items})
