"""Internal Studio worker: compare captured stage meshes against measured optical Z."""
import json
from pathlib import Path
import re
import sys

import numpy as np

from structured_light.capture import PIXEL_CONVENTION, asset, read_json, schema, sha256
from structured_light.geometry import Device, rigid_transform


def cameras(manifest):
    result = read_json(manifest)
    schema(result, "paramcad.structured-light.result")
    if (result["unit"] != "mm" or result["status"] != "complete"
            or result["coordinate_system"] != "right-handed; capture world frame"):
        raise ValueError("Expected completed capture-world millimetre observations")
    path = Path(result["capture"])
    if sha256(path) != result["capture_sha256"]:
        raise ValueError("Capture fingerprint differs from the decoded observations")
    capture = read_json(path)
    schema(capture, "paramcad.structured-light.capture")
    if (capture["pixel_convention"] != PIXEL_CONVENTION or capture["unit"] != "mm"
            or capture["status"] != "complete"):
        raise ValueError("Unsupported capture coordinates")
    calibration = read_json(asset(path.parent, capture["calibration"], capture["calibration_sha256"]))
    schema(calibration, "paramcad.structured-light.calibration")
    if calibration["unit"] != "mm":
        raise ValueError("Expected millimetre calibration")
    seen = set()
    for station in capture["stations"]:
        name = station["id"]
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name) or name in seen:
            raise ValueError("Invalid station ID")
        seen.add(name)
        device = calibration["devices"][station["camera_id"]]
        pose = rigid_transform(station["rig_to_world"], name) @ rigid_transform(device["device_to_rig"], name)
        yield name, Device.from_dict(device, pose, name)


def observation(directory, cam, tolerance):
    depth, mask, confidence = (np.load(directory / name, allow_pickle=False) for name in
                               ("depth_camera_z_mm.npy", "valid_mask.npy", "decode_confidence.npy"))
    if any(a.shape != (cam.height, cam.width) for a in (depth, mask, confidence)):
        raise ValueError(f"Station dimensions differ: {directory.name}")
    valid = (mask != 0) & np.isfinite(depth) & (depth > 0) & np.isfinite(confidence) & (confidence > 0)
    edge = np.zeros_like(valid)
    for a, b in [(np.s_[1:, :], np.s_[:-1, :]), (np.s_[:, 1:], np.s_[:, :-1])]:
        jump = valid[a] & valid[b] & (abs(depth[a] - depth[b]) > 2 * tolerance)
        edge[a] |= jump
        edge[b] |= jump
    return depth, valid & ~edge, int(edge.sum())


def clip_to_camera(local, owners):
    near = 1e-6  # millimetres, used only to avoid the pinhole singularity
    visible = local[:, :, 2] >= near
    whole = visible.all(axis=1)
    if whole.all():
        return local, owners
    clipped, labels = [], []
    for index in np.flatnonzero(visible.any(axis=1) & ~whole):
        polygon = []
        for a, b in zip(np.roll(local[index], 1, axis=0), local[index]):
            if (a[2] >= near) != (b[2] >= near):
                polygon.append(a + (b-a) * ((near-a[2]) / (b[2]-a[2])))
            if b[2] >= near:
                polygon.append(b)
        for i in range(1, len(polygon)-1):
            clipped.append([polygon[0], polygon[i], polygon[i+1]])
            labels.append(owners[index])
    return (np.concatenate([local[whole], np.asarray(clipped).reshape(-1, 3, 3)]),
            np.concatenate([owners[whole], np.asarray(labels, dtype=owners.dtype)]))


def fragments(triangles, owners, cam):
    """Yield measured-pixel indices, optical Z and owners, including occluded fragments."""
    local = (triangles - cam.to_world[:3, 3]) @ cam.to_world[:3, :3]
    local, owners = clip_to_camera(local, owners)
    z = local[:, :, 2]
    uv = (local @ cam.K.T)[:, :, :2] / z[:, :, None]
    left = np.maximum(0, np.ceil(uv.min(axis=1) - .5)).astype(np.int64)
    right = np.minimum([cam.width-1, cam.height-1], np.floor(uv.max(axis=1) - .5)).astype(np.int64)
    sizes = np.maximum(0, right-left+1)
    offsets = np.r_[0, np.cumsum(sizes.prod(axis=1))]
    # Bound peak memory even for a single triangle covering a whole image.
    for start in range(0, int(offsets[-1]), 131072):
        idx = np.arange(start, min(start + 131072, offsets[-1]))
        tri = np.searchsorted(offsets, idx, side="right") - 1
        pixel = idx - offsets[tri]
        x = left[tri, 0] + pixel % sizes[tri, 0]
        y = left[tri, 1] + pixel // sizes[tri, 0]
        a, b, c = uv[tri].transpose(1, 0, 2)
        ab, ac = b-a, c-a
        dx, dy = x+.5-a[:, 0], y+.5-a[:, 1]
        det = ab[:, 0]*ac[:, 1] - ab[:, 1]*ac[:, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (dx*ac[:, 1]-dy*ac[:, 0])/det
            t = (ab[:, 0]*dy-ab[:, 1]*dx)/det
            d = 1 / ((1-s-t)/z[tri, 0] + s/z[tri, 1] + t/z[tri, 2])
        keep = (abs(det) > 1e-12) & (s >= -1e-9) & (t >= -1e-9) & (s+t <= 1+1e-9)
        yield y[keep]*cam.width+x[keep], d[keep].astype(np.float32), owners[tri[keep]]


def update_nearest(buffer, pixel, distance, owner):
    # Positive IEEE floats sort by unsigned bits; owner breaks exact ties.
    bits = distance.view(np.uint32).astype(np.uint64)
    np.minimum.at(buffer, pixel, (bits << 32) | owner)


def rasterize(triangles, owners, cam):
    shape = (cam.height, cam.width)
    empty = np.iinfo(np.uint64).max
    buffer = np.full(cam.width * cam.height, empty, dtype=np.uint64)
    for pixel, z, face in fragments(triangles, owners, cam):
        update_nearest(buffer, pixel, z, face)
    buffer = buffer.reshape(shape)
    depth = (buffer >> 32).astype(np.uint32).view(np.float32)
    depth[buffer == empty] = np.nan
    return depth, np.where(buffer == empty, 0, buffer & 0xffffffff).astype(np.uint32)


def inspect_missing_boundary(missing, measured, unused_mesh, cam, tolerance):
    """Test if any unused partition interface could explain a lost observed ray."""
    total = int(missing.sum())
    result = dict(lost_to_missing=total, supported_by_unused_interface=0,
                  no_matching_shared_face=total, witnesses=[])
    if not total or unused_mesh is None:
        return result
    empty = np.iinfo(np.uint64).max
    nearest = np.full(missing.size, empty, dtype=np.uint64)
    for pixel, z, owner in fragments(*unused_mesh, cam):
        error = abs(z - measured.ravel()[pixel])
        keep = missing.ravel()[pixel] & (error <= tolerance)
        update_nearest(nearest, pixel[keep], error[keep].astype(np.float32), owner[keep])
    found = np.flatnonzero(nearest != empty)
    groups, first, counts = np.unique(nearest[found] & 0xffffffff, return_index=True, return_counts=True)
    for group, i, count in zip(groups, first, counts):
        y, x = np.unravel_index(found[i], missing.shape)
        result["witnesses"].append(dict(group=int(group), pixels=int(count), pixel_xy=[int(x),int(y)]))
    result.update(supported_by_unused_interface=len(found), no_matching_shared_face=total-len(found))
    return result


def compare(depth, usable, predicted, owner, tolerance):
    delta = depth - predicted
    agree = usable & (abs(delta) <= tolerance)
    front = usable & (delta > tolerance)
    behind = usable & (delta < -tolerance)
    missing = usable & ~np.isfinite(predicted)
    groups = []
    mismatch = front | behind
    # Include a reproducible witness for each visible conflicting face.
    ids, first, counts = np.unique(owner[mismatch], return_index=True, return_counts=True)
    flat = np.flatnonzero(mismatch)
    fronts = np.bincount(owner[front].astype(int))
    for group, index, count in zip(ids, first, counts):
        y, x = np.unravel_index(flat[index], depth.shape)
        intrudes = int(fronts[group]) if group < len(fronts) else 0
        groups.append(dict(group=int(group), intrusion=intrudes, behind=int(count)-intrudes,
                           pixel_xy=[int(x), int(y)], measured_z_mm=float(depth[y,x]),
                           predicted_z_mm=float(predicted[y,x])))
    return dict(agreement=int(agree.sum()), intrusion=int(front.sum()), behind=int(behind.sum()),
                missing=int(missing.sum()), conflicts=groups), agree


def diagnose(manifest, directory):
    spec = read_json(directory / "request.json")
    triangles = np.fromfile(directory / "triangles.bin", dtype="<f8").reshape(-1, 3, 3)
    groups = spec.pop("groups")
    stages = {}
    for i, group in enumerate(groups, 1):
        group["id"] = i
        stage = group["stage"]
        start, count = group.pop("start"), group.pop("count")
        stages.setdefault(stage, []).append((triangles[start:start+count], np.full(count, i, dtype=np.uint64)))
    meshes = {k: (np.concatenate([x for x, _ in v]), np.concatenate([y for _, y in v]))
              for k, v in stages.items()}
    unused_mesh = meshes.pop("unused_shared_faces", None)
    if spec["classified"] and "classified_boundary" not in meshes:
        meshes["classified_boundary"] = (np.empty((0,3,3)), np.empty(0, dtype=np.uint64))
    views = {}
    tol = spec["tolerance_mm"]
    biggest = (0, "")
    largest_loss = (0, "")
    for name, cam in cameras(manifest):
        depth, usable, excluded = observation(manifest.parent / "stations" / name, cam, tol)
        view = dict(usable=int(usable.sum()), excluded_depth_jump=excluded, stages={})
        views[name] = view
        previous = None
        for stage in ("observed_domains", "classified_boundary", "before_quality_check"):
            if stage not in meshes:
                continue
            predicted, owner = rasterize(*meshes[stage], cam)
            stats, agree = compare(depth, usable, predicted, owner, tol)
            view["stages"][stage] = stats
            if previous is not None:
                prev_stage, prev_agree, prev_owner = previous
                worse = prev_agree & ~agree
                if stage == "classified_boundary" and prev_stage == "observed_domains":
                    stats["partition_evidence"] = inspect_missing_boundary(
                        prev_agree & (owner == 0), depth, unused_mesh, cam, tol)
                stats["previous_stage"] = prev_stage
                stats["lost_agreement"] = int(worse.sum())
                stats["gained_agreement"] = int((agree & ~prev_agree).sum())
                if worse.any():
                    pairs, counts = np.unique(np.column_stack([prev_owner[worse],owner[worse]]), axis=0, return_counts=True)
                    idx = counts.argmax()
                    old, new = map(int,pairs[idx])
                    y,x = np.argwhere(worse & (prev_owner == old) & (owner == new))[0]
                    stats["largest_loss"] = dict(previous_group=old, current_group=new, pixels=int(counts[idx]),
                                                 pixel_xy=[int(x),int(y)])
                    if stage == "classified_boundary" and prev_stage == "observed_domains" and counts[idx] > largest_loss[0]:
                        patch = groups[old-1]["patch"]
                        target = "无材料边界" if new == 0 else f"共享面 {groups[new-1]['shared_face']}"
                        largest_loss = (int(counts[idx]), f"{name} 面片 {patch} 在分类边界失去 {counts[idx]} 个匹配，"
                                        f"对应{target}，示例像素 ({x}, {y})")
            previous = (stage, agree, owner)
            if stage == "classified_boundary":
                for c in stats["conflicts"]:
                    count = c["intrusion"] + c["behind"]
                    group = groups[c["group"]-1]
                    if count > biggest[0]:
                        biggest = (count, f"{name} 共享面 {group['shared_face']}，Cell {group['cells']}，"
                                   f"切分面 {group['cutters']}，提前 {c['intrusion']} / 落后 {c['behind']} 像素")
    if not views:
        raise ValueError("No calibrated stations")
    totals = {}
    for stage in meshes:
        totals[stage] = {key: sum(v["stages"][stage][key] for v in views.values())
                         for key in ("agreement","intrusion","behind","missing")}
    names = {"observed_domains":"已测面域","classified_boundary":"分类边界","before_quality_check":"质检前"}
    parts = [f"{names[k]} 提前/落后/缺失 {v['intrusion']}/{v['behind']}/{v['missing']}" for k,v in totals.items()]
    if not any(v["usable"] for v in views.values()):
        parts.append("各站均无可比较深度")
    if not spec["classified"]:
        stages = ["切分面准备", "空间划分", "Cell 分类", "Cell 合并", "最终表面构建", "质检通过"]
        reached = spec["reached_stage"]
        parts.append(f"到达{stages[reached]}，无已分类的 Cell 边界" if 0 <= reached < len(stages)
                     else "尚未产生空间划分尝试")
    if largest_loss[1]:
        parts.append(largest_loss[1])
    partition = [v["stages"].get("classified_boundary", {}).get("partition_evidence") for v in views.values()]
    partition = [e for e in partition if e and e["lost_to_missing"]]
    if partition:
        supported = sum(e["supported_by_unused_interface"] for e in partition)
        absent = sum(e["no_matching_shared_face"] for e in partition)
        parts.append(f"消失的匹配中，{absent} 个在划分中没有对应共享面，{supported} 个有同标签共享面支持")
    if biggest[1]:
        parts.append(biggest[1])
    boundary = [g for g in groups if g["stage"] == "classified_boundary"]
    if len(boundary) <= 3 and boundary:
        parts.extend(f"共享面 {g['shared_face']} / Cell {g['cells']} / 切分面 {g['cutters']}" for g in boundary)
    if spec["unmeshed_accepted_patches"]:
        parts.append(f"缺少有限网格的面片 {spec['unmeshed_accepted_patches']}")
    return dict(status="complete", **spec, result_manifest=str(manifest), capture_sha256=read_json(manifest)["capture_sha256"],
                groups=groups, stations=views, totals=totals,
                summary=f"逐站深度 · 尝试 {spec['attempt']} · " + "；".join(parts))


if __name__ == "__main__":
    manifest, directory = map(Path, sys.argv[1:])
    report = diagnose(manifest, directory)
    (directory / "report.json").write_text(json.dumps(report, ensure_ascii=False, allow_nan=False), encoding="utf-8")
