"""Compare a STEP solid to decoded structured-light camera-Z observations."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from core.reconstruction.structured_light.capture import load_capture, read_json, schema, sha256
from core.reconstruction.structured_light.geometry import rigid_transform
from tools.image_evidence.geometry import reference


def tessellate(path, deflection):
    from OCP.BRep import BRep_Tool
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
    from OCP.TopExp import TopExp
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.TopTools import TopTools_IndexedMapOfShape

    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError(f"cannot read STEP: {path}")
    reader.SetSystemLengthUnit(1.0)  # transfer to millimetres
    if not reader.TransferRoots():
        raise ValueError("STEP has no transferable roots")
    shape = reader.OneShape()
    solids = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_SOLID, solids)
    metadata = dict(solid_count=solids.Extent(), kernel_valid=BRepCheck_Analyzer(shape).IsValid())
    mesher = BRepMesh_IncrementalMesh(shape, deflection, False, 0.25)
    if not mesher.IsDone():
        raise ValueError("STEP meshing failed")
    faces = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, faces)
    vertices, triangles, face_ids = [], [], []
    for face_id in range(1, faces.Extent() + 1):
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(TopoDS.Face_s(faces.FindKey(face_id)), location)
        if mesh is None or not mesh.NbTriangles():
            raise ValueError(f"cannot tessellate face {face_id}")
        offset = len(vertices) - 1
        transform = location.Transformation()
        for i in range(1, mesh.NbNodes() + 1):
            vertices.append(mesh.Node(i).Transformed(transform).Coord())
        for i in range(1, mesh.NbTriangles() + 1):
            triangles.append([v + offset for v in mesh.Triangle(i).Get()])
            face_ids.append(face_id)
    if not triangles:
        raise ValueError("STEP contains no faces")
    return np.asarray(vertices), np.asarray(triangles), np.asarray(face_ids), metadata


def compare(measured, predicted, mask, confidence, tolerance, min_confidence):
    valid = (mask != 0) & np.isfinite(measured) & (measured > 0)
    valid &= np.isfinite(confidence) & (confidence > 0) & (confidence >= min_confidence)
    # Exclude both sides of measured depth jumps where mixed pixels are common.
    border = np.zeros_like(valid)
    for a, b in [(np.s_[1:, :], np.s_[:-1, :]), (np.s_[:, 1:], np.s_[:, :-1])]:
        jump = valid[a] & valid[b] & (np.abs(measured[a] - measured[b]) > 2 * tolerance)
        border[a] |= jump
        border[b] |= jump
    usable = valid & ~border
    hit = np.isfinite(predicted)
    delta = np.where(usable & hit, measured - predicted, np.nan)
    classes = np.zeros(valid.shape, np.uint8)
    classes[usable & hit] = 1
    classes[delta > tolerance] = 2
    classes[delta < -tolerance] = 3
    classes[usable & ~hit] = 4
    classes[border] = 5
    return delta, classes


def run(args, out):
    root = args.decoded.resolve()
    result = read_json(root / "result.json")
    schema(result, "paramcad.structured-light.result")
    if result.get("status") != "complete" or result.get("unit") != "mm":
        raise ValueError("expected completed millimetre reconstruction")
    manifest = args.capture or Path(result["capture"])
    if manifest.is_dir():
        manifest = manifest / "capture.json"
    if sha256(manifest) != result["capture_sha256"]:
        raise ValueError("decoded data and capture fingerprint differ")
    capture = load_capture(manifest)
    vertices, triangles, face_ids, metadata = tessellate(args.step, args.deflection_mm)
    pose = np.eye(4)
    if args.step_to_capture:
        pose = rigid_transform(json.loads(args.step_to_capture.read_text(encoding="utf-8-sig")), "STEP to capture")
    vertices = vertices @ pose[:3, :3].T + pose[:3, 3]
    dummy_normals = np.zeros_like(vertices)
    palette = np.array([[24, 24, 24], [70, 130, 85], [255, 55, 30],
                        [40, 120, 255], [255, 200, 55], [110, 110, 110]], np.uint8)
    views, face_views = {}, defaultdict(dict)
    totals = Counter()
    names = ["unknown", "agreement", "intrusion", "behind", "missing", "depth_jump"]
    for station in capture.stations:
        cam = station.camera
        directory = root / "stations" / station.id
        measured, mask, confidence = (np.load(directory / name) for name in
            ("depth_camera_z_mm.npy", "valid_mask.npy", "decode_confidence.npy"))
        shape = (cam.height, cam.width)
        if any(array.shape != shape for array in (measured, mask, confidence)):
            raise ValueError(f"{station.id}: array and camera dimensions differ")
        predicted, hits, _ = reference(vertices, triangles, dummy_normals, cam.K, cam.to_world, shape)
        labels = np.where(hits >= 0, face_ids[hits], 0).astype(np.int32)
        delta, classes = compare(measured, predicted, mask, confidence, args.tolerance_mm, args.min_confidence)
        counts = dict(zip(names, np.bincount(classes.ravel(), minlength=len(names)).tolist()))
        totals.update(counts)
        views[station.id] = dict(counts=counts, camera_center_mm=cam.to_world[:3, 3].tolist())
        compared = (classes >= 1) & (classes <= 3)
        for i in np.unique(labels[compared]):
            region = compared & (labels == i)
            conflicts = region & (classes == 2)
            face_views[int(i)][station.id] = dict(compared=int(region.sum()), intrusion=int(conflicts.sum()),
                intrusion_p95_mm=float(np.percentile(delta[conflicts], 95)) if conflicts.any() else None)
        np.savez_compressed(out / f"{station.id}.npz", measured_z_mm=measured, predicted_z_mm=predicted,
                            measured_minus_predicted_mm=delta, face_id=labels, classification=classes)
        Image.fromarray(palette[classes]).save(out / f"{station.id}.png")
    report = dict(step=str(args.step.resolve()), step_sha256=sha256(args.step), step_to_capture=pose.tolist(), **metadata,
                  capture_sha256=result["capture_sha256"], decoded=str(root), tolerance_mm=args.tolerance_mm,
                  min_confidence=args.min_confidence, deflection_mm=args.deflection_mm, counts=dict(totals),
                  classes=names, stations=views, faces=face_views)
    (out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--decoded", type=Path, required=True)
    parser.add_argument("--capture", type=Path, help="relocated original capture manifest")
    parser.add_argument("--step", type=Path, required=True)
    parser.add_argument("--step-to-capture", type=Path, help="JSON 4x4 rigid matrix from STEP mm to capture world mm")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--tolerance-mm", type=float, required=True)
    parser.add_argument("--deflection-mm", type=float, default=0.03)
    parser.add_argument("--min-confidence", type=float, default=0.0)
    args = parser.parse_args()
    if not (0 < args.deflection_mm < args.tolerance_mm < np.inf and 0 <= args.min_confidence < np.inf):
        parser.error("require 0 < deflection < tolerance and finite nonnegative confidence")
    if args.output.exists():
        parser.error("output directory already exists")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output.parent) as temp:
        out = Path(temp) / "result"
        out.mkdir()
        run(args, out)
        out.rename(args.output)
    print(args.output / "report.json")


if __name__ == "__main__":
    main()
