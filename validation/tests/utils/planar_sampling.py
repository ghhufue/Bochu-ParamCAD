"""Uniform sampling inside planar regions defined by outer and hole rings."""

from dataclasses import dataclass
import math

from matplotlib.path import Path as PolygonPath
import numpy as np


@dataclass(frozen=True)
class PlanarSample:
    positions: np.ndarray
    contours: list
    area_mm2: float


def line(start, end):
    return {"type": "line", "start": start, "end": end}


def arc(center, radius, start_deg, sweep_deg):
    return {"type": "arc", "center": center, "radii": [radius, radius],
            "start_deg": start_deg, "sweep_deg": sweep_deg}


def segments_of(curve):
    kind = curve["type"]
    if kind == "polygon":
        vertices = curve["vertices"]
        if len(vertices) < 3:
            raise ValueError("A polygon needs at least three vertices")
        return [line(a, b) for a, b in zip(vertices, vertices[1:] + vertices[:1])]
    if kind == "ellipse":
        return [dict(curve, type="arc", start_deg=0, sweep_deg=360)]
    if kind == "segments":
        return curve["segments"]
    if kind == "rounded_rectangle":
        x, y = curve["origin"]
        w, h = curve["size"]
        r = curve["radius"]
        if not 0 < 2 * r < min(w, h):
            raise ValueError("Rounded rectangle radius must be below half the shorter side")
        return [
            line([x + r, y], [x + w - r, y]), arc([x + w - r, y + r], r, -90, 90),
            line([x + w, y + r], [x + w, y + h - r]), arc([x + w - r, y + h - r], r, 0, 90),
            line([x + w - r, y + h], [x + r, y + h]), arc([x + r, y + h - r], r, 90, 90),
            line([x, y + h - r], [x, y + r]), arc([x + r, y + r], r, 180, 90),
        ]
    raise ValueError(f"Unknown curve type: {kind}")


def evaluate(segment, t):
    if segment["type"] == "line":
        a, b = np.asarray([segment["start"], segment["end"]], dtype=float)
        return a + t[:, None] * (b - a)
    if segment["type"] != "arc":
        raise ValueError(f"Unknown segment type: {segment['type']}")
    rx, ry = segment["radii"]
    sweep = segment["sweep_deg"]
    if not 0 < abs(sweep) <= 360 or min(rx, ry) <= 0:
        raise ValueError("An arc needs positive radii and a nonzero sweep up to one revolution")
    angle = np.deg2rad(segment["start_deg"] + sweep * t)
    local = np.column_stack((rx * np.cos(angle), ry * np.sin(angle)))
    rotation = math.radians(segment.get("rotation_deg", 0))
    c, s = math.cos(rotation), math.sin(rotation)
    return local @ np.array([[c, s], [-s, c]]) + np.asarray(segment["center"])


def sample_ring(curve, spacing, clockwise):
    segments = segments_of(curve)
    if not segments:
        raise ValueError("An empty ring is not a closed curve")
    ends = [evaluate(segment, np.array([0., 1.])) for segment in segments]
    for current, following in zip(ends, ends[1:] + ends[:1]):
        if not np.allclose(current[1], following[0], rtol=0, atol=1e-8):
            raise ValueError("Curve segments must join into a closed ring")
    chunks = []
    for segment in segments:
        parameters = np.linspace(0, 1, 2049 if segment["type"] == "arc" else 2)
        sampled = evaluate(segment, parameters)
        distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(sampled, axis=0), axis=1))]
        length = distances[-1]
        if not math.isfinite(length) or length <= 0:
            raise ValueError("Curve segments must have positive finite length")
        count = max(3 if len(segments) == 1 else 1, math.ceil(length / spacing))
        positions = np.linspace(0, length, count, endpoint=False)
        chunks.append(evaluate(segment, np.interp(positions, distances, parameters)))
    ring = np.concatenate(chunks)
    following = np.roll(ring, -1, axis=0)
    twice_area = np.sum(ring[:, 0] * following[:, 1] - ring[:, 1] * following[:, 0])
    if len(ring) < 3 or abs(twice_area) < 1e-10:
        raise ValueError("A sampled closed ring must have nonzero area")
    return ring[::-1] if (twice_area < 0) != clockwise else ring


def containment_test(curve, truth_step, hole=False):
    kind = curve["type"]
    if kind == "ellipse":
        angle = math.radians(curve.get("rotation_deg", 0))
        c, s = math.cos(angle), math.sin(angle)
        inverse = np.array([[c, -s], [s, c]])
        center = np.array(curve["center"])
        radii = np.array(curve["radii"])
        return lambda points: np.sum((((points - center) @ inverse) / radii) ** 2, axis=1) < 1.
    if kind == "rounded_rectangle":
        half_size = np.array(curve["size"]) / 2
        center = np.array(curve["origin"]) + half_size
        radius = curve["radius"]
        inset = half_size - radius
        return lambda points: np.sum(np.maximum(np.abs(points - center) - inset, 0) ** 2, axis=1) < radius ** 2
    if kind == "polygon":
        vertices = np.asarray(curve["vertices"])
        margin = 0
    else:
        step = min(.06, truth_step)
        vertices = sample_ring(curve, step, clockwise=False)
        # Keep points away from the uncertainty between a segment and its sampled chord.
        margin = 2 * step if hole else -2 * step
    path = PolygonPath(np.vstack((vertices, vertices[0])), closed=True)
    return lambda points: path.contains_points(points, radius=margin)


def sample_interior(contours, truth, count, rng, truth_step):
    tests = [(containment_test(contour["outer"], truth_step),
              [containment_test(hole, truth_step, hole=True) for hole in contour.get("holes", [])])
             for contour in contours]
    exterior = np.concatenate([region["outer"] for region in truth])
    # Padding includes extrema that may fall between samples of a curved ring.
    lower = np.min(exterior, axis=0) - truth_step
    upper = np.max(exterior, axis=0) + truth_step
    accepted = []
    remaining = count
    proposals_left = max(10000, count * 1000)
    while remaining and proposals_left:
        batch = min(max(1024, 2 * remaining), 100000, proposals_left)
        candidates = rng.uniform(lower, upper, size=(batch, 2))
        valid = np.zeros(batch, dtype=bool)
        for inside_outer, inside_holes in tests:
            mask = inside_outer(candidates)
            for inside_hole in inside_holes:
                mask &= ~inside_hole(candidates)
            valid |= mask
        points = candidates[valid][:remaining]
        accepted.append(points)
        remaining -= len(points)
        proposals_left -= batch
    if remaining:
        raise ValueError("Could not sample the requested number of interior points from the face")
    return np.concatenate(accepted)


def curve_area(curve, reference):
    if curve["type"] == "ellipse":
        a, b = curve["radii"]
        return math.pi * a * b
    if curve["type"] == "rounded_rectangle":
        width, height = curve["size"]
        return width * height - (4 - math.pi) * curve["radius"] ** 2
    ring = np.asarray(curve["vertices"] if curve["type"] == "polygon" else reference)
    following = np.roll(ring, -1, axis=0)
    return float(abs(np.sum(ring[:, 0] * following[:, 1] - ring[:, 1] * following[:, 0])) / 2)


def sample_planar_regions(contours, options, truth_step=.06):
    """Sample disjoint planar regions, including trimmed holes, in the world XY plane."""
    if not contours:
        raise ValueError("At least one planar region is required")
    truth = [{"outer": sample_ring(region["outer"], truth_step, False).tolist(),
              "holes": [sample_ring(hole, truth_step, True).tolist() for hole in region.get("holes", [])]}
             for region in contours]
    area = 0.
    for region, reference in zip(contours, truth):
        region_area = curve_area(region["outer"], reference["outer"]) - sum(
            curve_area(hole, samples) for hole, samples in zip(region.get("holes", []), reference["holes"])
        )
        if not math.isfinite(region_area) or region_area <= 0:
            raise ValueError("A planar region must have positive surface area")
        area += region_area
    rng = np.random.default_rng(options.sampling_seed)
    points = sample_interior(contours, truth, options.count_for_area(area), rng, truth_step)
    return PlanarSample(np.column_stack((points, np.zeros(len(points)))), truth, area)
