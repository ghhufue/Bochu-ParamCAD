#include "ClosureInternal.h"

#include "reconstruction/surface/SurfaceFootprint.h"
#include <contour_fitting/ContourParameterization.h>
#include <modeling/SketchValidation.h>

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>

#include <unordered_set>

namespace reconstruction::detail::closure {
namespace {
constexpr double twoPi = 6.283185307179586;

struct Extents {
    double u0 = INFINITY, u1 = -INFINITY, v0 = INFINITY, v1 = -INFINITY;
    void add(double u, double v) {
        u0 = std::min(u0, u); u1 = std::max(u1, u);
        v0 = std::min(v0, v); v1 = std::max(v1, v);
    }
};

struct Revolution {
    const SurfacePatch* patch;
    Vec3 origin, axis;
    double radius, angle, low = INFINITY, high = -INFINITY;
    double signedSupport = 0;
    bool fullCircle = false;
    double radiusAt(double height) const { return radius + height * std::tan(angle); }
};

struct End {
    const SurfacePatch* patch = nullptr;
    double height = 0;
    enum Kind { Unknown, Mouth, Floor, Shoulder } kind = Unknown;
};

std::pair<Vec3, Vec3> frame(Vec3 n) {
    const auto x = normalized(cross(std::abs(n.z) < .8 ? Vec3{0, 0, 1} : Vec3{0, 1, 0}, n));
    return {x, cross(n, x)};
}

TopoDS_Face planeFace(const PlaneEvidence& plane, const SurfacePatch& patch,
                      const std::vector<const SurfacePatch*>& neighbors, const PointIndex& samples,
                      double margin, double spacing, double tolerance) {
    const auto n = plane.plane.normal;
    const auto o = subtract(patch.centroid, scale(n, dot(n, patch.centroid) + plane.plane.offset));
    const auto [x, y] = frame(n);
    const auto project = [&](const SurfacePatch& source) {
        Extents bounds;
        for (const auto id : source.supportPointIds) {
            const auto p = subtract(samples.at(id)->position, o);
            bounds.add(dot(p, x), dot(p, y));
        }
        return bounds;
    };
    auto b = project(patch);
    const double width = b.u1 - b.u0, height = b.v1 - b.v0;
    if (std::min(width, height) <= Precision::Confusion()) return {};
    const double minPad = std::max(4 * tolerance, 1.5 * spacing);
    const double uPad = std::max(minPad, width * margin);
    const double vPad = std::max(minPad, height * margin);
    const auto local = b;
    b = {b.u0 - uPad, b.u1 + uPad, b.v0 - vPad, b.v1 + vPad};
    for (const auto* adjacent : neighbors) {
        const auto projected = project(*adjacent);
        b.u0 = std::min(b.u0, std::max(local.u0 - 2 * uPad, projected.u0 - minPad));
        b.u1 = std::max(b.u1, std::min(local.u1 + 2 * uPad, projected.u1 + minPad));
        b.v0 = std::min(b.v0, std::max(local.v0 - 2 * vPad, projected.v0 - minPad));
        b.v1 = std::max(b.v1, std::min(local.v1 + 2 * vPad, projected.v1 + minPad));
    }
    BRepBuilderAPI_MakeFace make(gp_Pln(gp_Ax3(point(o), direction(n), direction(x))), b.u0, b.u1, b.v0, b.v1);
    return make.IsDone() ? make.Face() : TopoDS_Face{};
}

bool contains(const contour_fitting::FittedRing& ring, contour_fitting::Point2D p) {
    if (ring.circle) {
        const auto& c = *ring.circle;
        return std::hypot(p.x - c.center.x, p.y - c.center.y) <= c.radius;
    }
    bool inside = false;
    const auto& points = ring.polyline;
    if (points.empty()) return false;
    for (std::size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
        const auto a = points[j], b = points[i];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
            inside = !inside;
    }
    return inside;
}

using contour_fitting::Point2D;

struct PlanarContour {
    modeling::Plane3d plane;
    std::vector<contour_fitting::FittedContour> regions;

    Point2D project(Vec3 position) const {
        const auto p = subtract(position, plane.origin);
        return {dot(p, plane.xDirection), dot(p, cross(plane.normal, plane.xDirection))};
    }

    bool includes(Vec3 position) const {
        const auto p = project(position);
        return std::any_of(regions.begin(), regions.end(), [&](const auto& region) {
            return contains(region.outer, p) && std::none_of(region.holes.begin(), region.holes.end(),
                [p](const auto& hole) { return contains(hole, p); });
        });
    }
};

std::optional<PlanarContour> fitPlaneContour(const PlaneEvidence& evidence, const SurfacePatch& patch,
    const PointIndex& samples, const SurfaceMeshingSettings& settings, double tolerance, double planeTolerance,
    std::vector<TopoDS_Face>* engineeringFaces,
    const std::function<bool()>& cancelled) {
    const auto n = evidence.plane.normal;
    const auto first = samples.at(patch.supportPointIds.front())->position;
    PlanarContour contour{{subtract(first, scale(n, dot(n, first) + evidence.plane.offset)), n, frame(n).first}, {}};
    std::vector<PlanarSurfaceSample> projected;
    projected.reserve(patch.supportPointIds.size());
    for (const auto id : patch.supportPointIds) {
        const auto p = contour.project(samples.at(id)->position);
        projected.push_back({{p.x, p.y}, id});
    }
    const auto footprint = buildPlanarSurfaceFootprint(projected, settings);
    if (footprint.triangles.empty() || (cancelled && cancelled())) return {};
    std::vector<contour_fitting::Point2D> vertices;
    vertices.reserve(footprint.positions.size());
    for (const auto& p : footprint.positions) vertices.push_back({p[0], p[1]});
    std::vector<std::array<std::size_t, 3>> triangles;
    triangles.reserve(footprint.triangles.size());
    for (const auto& t : footprint.triangles)
        triangles.push_back({std::size_t(t[0]), std::size_t(t[1]), std::size_t(t[2])});
    const auto ring = [&vertices](const contour_fitting::IndexRing& indices) {
        contour_fitting::Ring points;
        points.reserve(indices.size());
        for (const auto index : indices) points.push_back(vertices[index]);
        return points;
    };
    std::vector<contour_fitting::Contour> contours;
    for (const auto& indices : contour_fitting::extractTriangleContours(vertices, triangles)) {
        auto& region = contours.emplace_back(contour_fitting::Contour{ring(indices.outer), {}});
        for (const auto& hole : indices.holes) region.holes.push_back(ring(hole));
    }
    if (contours.empty()) return {};
    if (engineeringFaces) {
        const auto engineering = contour_fitting::parameterizeContours(contours,
            brepEngineeringContourOptions(planeTolerance, brepContourSpacing(contours)), cancelled);
        if (engineering.failure == contour_fitting::FitFailure::None) {
            auto boundary = prepareBrepStepBoundary(patch.id,
                {brepContourSketches(contour.plane, engineering.contours, cancelled), {}});
            *engineeringFaces = std::move(boundary.faces);
        }
    }
    // Use the same constrained line/circle fit as contour inspection. The fit
    // must preserve all outer rings and holes before it can weigh wall support.
    auto fit = contour_fitting::parameterizeContours(contours, {tolerance, 256, true}, cancelled);
    if (fit.failure != contour_fitting::FitFailure::None || fit.contours.empty()) return {};
    contour.regions = std::move(fit.contours);
    return contour;
}

struct ContourSide {
    Point2D inward;
    double offset;
    Point2D start, end;
};

std::optional<ContourSide> supportedContourSide(const PlanarContour& contour, Point2D start, Point2D end,
    const SurfacePatch& patch, const std::vector<const SurfacePatch*>& planes,
    const SurfaceAnalysisResult& analysis, const PointIndex& samples, double reach) {
    const auto& frame = contour.plane;
    const auto y = cross(frame.normal, frame.xDirection);
    const Point2D edge{end.x - start.x, end.y - start.y};
    const double edgeLength = std::hypot(edge.x, edge.y);
    if (edgeLength <= Precision::Confusion()) return {};
    const Point2D tangent{edge.x / edgeLength, edge.y / edgeLength};
    std::optional<ContourSide> best;
    double bestError = reach;
    for (const auto* neighbor : planes) {
        if (neighbor == &patch) continue;
        const auto& plane = std::get<PlaneEvidence>(analysis.surfaces[neighbor->surfaceId - 1]).plane;
        const Point2D projected{dot(plane.normal, frame.xDirection), dot(plane.normal, y)};
        const double magnitude = std::hypot(projected.x, projected.y);
        if (magnitude < .15) continue;
        const double sign = projected.y * tangent.x - projected.x * tangent.y < 0 ? -1. : 1.;
        const Point2D inward{sign * projected.x / magnitude, sign * projected.y / magnitude};
        if (std::abs(inward.x * tangent.x + inward.y * tangent.y) > .25) continue;
        const double offset = -sign * (dot(plane.normal, frame.origin) + plane.offset) / magnitude;
        const double error = std::max(std::abs(inward.x * start.x + inward.y * start.y - offset),
                                      std::abs(inward.x * end.x + inward.y * end.y - offset));
        if (error >= bestError) continue;

        double low = INFINITY, high = -INFINITY;
        bool middle = false;
        for (const auto id : neighbor->supportPointIds) {
            const auto position = samples.at(id)->position;
            if (std::abs(dot(subtract(position, frame.origin), frame.normal)) > reach) continue;
            const auto p = contour.project(position);
            const double along = (p.x - start.x) * tangent.x + (p.y - start.y) * tangent.y;
            if (along < -reach || along > edgeLength + reach) continue;
            low = std::min(low, along);
            high = std::max(high, along);
            middle |= along >= edgeLength / 3 && along <= 2 * edgeLength / 3;
        }
        const double endReach = std::min(reach, .25 * edgeLength);
        if (low > endReach || high < edgeLength - endReach || (!middle && edgeLength > 2 * reach))
            continue;
        best = ContourSide{inward, offset, start, end};
        bestError = error;
    }
    return best;
}

std::vector<Point2D> snappedOutline(const PlanarContour& contour, const SurfacePatch& patch,
    const std::vector<const SurfacePatch*>& planes, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples, double reach, double overlap, const std::function<bool()>& cancelled) {
    const auto& ring = contour.regions.front().outer;
    if (ring.circle || !ring.arcs.empty()) return {};
    std::vector<ContourSide> sides;
    for (std::size_t i = 0; i < ring.polyline.size(); ++i) {
        if (cancelled && cancelled()) return {};
        const auto start = ring.polyline[i], end = ring.polyline[(i + 1) % ring.polyline.size()];
        const auto side = supportedContourSide(contour, start, end, patch, planes, analysis, samples, reach);
        if (side) sides.push_back(*side);
        // The triangulated footprint can chamfer a sharp corner by several samples.
        else if (std::hypot(end.x - start.x, end.y - start.y) > 2 * reach) return {};
    }
    if (sides.size() < 3) return {};
    std::vector<Point2D> outline;
    for (std::size_t i = 0; i < sides.size(); ++i) {
        const auto& before = sides[(i + sides.size() - 1) % sides.size()];
        const auto& after = sides[i];
        const auto a = before.inward, b = after.inward;
        const double det = a.x * b.y - a.y * b.x;
        if (std::abs(det) < .05) return {};
        const double u = before.offset - overlap, v = after.offset - overlap;
        const Point2D corner{(u * b.y - a.y * v) / det, (a.x * v - u * b.x) / det};
        if (std::hypot(corner.x - before.end.x, corner.y - before.end.y) > 2 * reach ||
            std::hypot(corner.x - after.start.x, corner.y - after.start.y) > 2 * reach)
            return {};
        outline.push_back(corner);
    }
    return outline;
}

std::optional<modeling::Circle2D> supportedContourHole(const PlanarContour& contour,
    const contour_fitting::FittedRing& ring, const std::vector<const Revolution*>& walls, double reach, double overlap) {
    const auto& frame = contour.plane;
    std::optional<modeling::Circle2D> match;
    double bestError = reach;
    for (const auto* wall : walls) {
        const double alignment = dot(wall->axis, frame.normal);
        if (wall->angle != 0 || !wall->fullCircle || wall->signedSupport > .25 ||
            std::abs(alignment) < 1 - 1e-7 || wall->radius <= reach) continue;
        const double height = dot(subtract(frame.origin, wall->origin), frame.normal) / alignment;
        if (std::min(std::abs(height - wall->low), std::abs(height - wall->high)) > reach) continue;
        const auto center = contour.project(add(wall->origin, scale(wall->axis, height)));
        double error = 0;
        if (ring.circle) {
            const auto& circle = *ring.circle;
            error = std::hypot(center.x - circle.center.x, center.y - circle.center.y) +
                std::abs(wall->radius - circle.radius);
        } else {
            if (ring.polyline.size() < 5 || !contains(ring, center)) continue;
            for (const auto p : ring.polyline)
                error = std::max(error, std::abs(std::hypot(p.x - center.x, p.y - center.y) - wall->radius));
        }
        if (error >= bestError) continue;
        match = modeling::Circle2D{center.x, center.y, wall->radius - overlap};
        bestError = error;
    }
    return match;
}

TopoDS_Face makeContourCutter(const PlanarContour& contour, const SurfacePatch& patch,
    const std::vector<const SurfacePatch*>& planes, const std::vector<const Revolution*>& walls,
    const SurfaceAnalysisResult& analysis, const PointIndex& samples, double spacing, double tolerance,
    const std::function<bool()>& cancelled) {
    if (contour.regions.size() != 1) return {};
    const auto& region = contour.regions.front();
    if (region.outer.polyline.size() <= 4 && region.holes.empty()) return {};
    const double reach = std::max(2 * spacing, 3 * tolerance);
    // Extend the cutter slightly past each matched wall so fuzzy intersection
    // can build a shared edge without relying on coincident input wires.
    const double overlap = std::max(10 * Precision::Confusion(), .1 * tolerance);
    const auto outline = snappedOutline(contour, patch, planes, analysis, samples, reach, overlap, cancelled);
    if (outline.empty()) return {};
    modeling::SketchFeatureParams sketch;
    sketch.plane = contour.plane;
    sketch.keepCoincidentEndpoints = true;
    for (std::size_t i = 0; i < outline.size(); ++i) {
        const auto a = outline[i], b = outline[(i + 1) % outline.size()];
        sketch.entities.push_back({i + 1, modeling::Line2D{a.x, a.y, b.x, b.y}});
    }
    for (const auto& hole : region.holes)
        if (const auto circle = supportedContourHole(contour, hole, walls, reach, overlap))
            sketch.entities.push_back({sketch.entities.size() + 1, *circle});
    if (outline.size() <= 4 && outline.size() == sketch.entities.size()) return {};
    TopoDS_Face face;
    std::string error;
    if (modeling::buildPlanarSketchFace(sketch, face, error)) return face;
    return {};
}

double supportAngle(Vec3 origin, Vec3 axis, const std::vector<PointId>& ids, const PointIndex& samples) {
    const auto [x, y] = frame(axis);
    std::vector<double> angles;
    angles.reserve(ids.size());
    for (const auto id : ids) {
        const auto delta = subtract(samples.at(id)->position, origin);
        angles.push_back(std::atan2(dot(delta, y), dot(delta, x)));
    }
    if (angles.empty()) return 0;
    std::sort(angles.begin(), angles.end());
    double maximumGap = angles.front() + twoPi - angles.back();
    for (std::size_t i = 1; i < angles.size(); ++i) maximumGap = std::max(maximumGap, angles[i] - angles[i - 1]);
    return twoPi - maximumGap;
}

bool planarNormals(Vec3 normal, const std::vector<PointId>& ids, const PointIndex& samples) {
    const auto [u, v] = frame(normal);
    const auto origin = samples.at(ids.front())->position;
    struct Observation { double x, y, a, b; };
    std::vector<Observation> observations;
    Observation mean{};
    for (const auto id : ids) {
        const auto& sample = *samples.at(id);
        const auto n = sampleNormal(sample);
        if (!n || sample.confidence < .5 || std::abs(dot(*n, normal)) < .94) continue;
        const auto p = subtract(sample.position, origin);
        const double sign = std::copysign(1., dot(*n, normal));
        const Observation row{dot(p, u), dot(p, v), sign * dot(*n, u), sign * dot(*n, v)};
        observations.push_back(row);
        mean.x += row.x; mean.y += row.y; mean.a += row.a; mean.b += row.b;
    }
    const double count = static_cast<double>(observations.size());
    if (count < std::max(12., .65 * ids.size())) return true;
    mean = {mean.x / count, mean.y / count, mean.a / count, mean.b / count};
    double xx = 0, xy = 0, yy = 0, xa = 0, xb = 0, ya = 0, yb = 0, variation = 0;
    for (const auto& row : observations) {
        const double x = row.x - mean.x, y = row.y - mean.y, a = row.a - mean.a, b = row.b - mean.b;
        xx += x * x; xy += x * y; yy += y * y;
        xa += x * a; xb += x * b; ya += y * a; yb += y * b;
        variation += a * a + b * b;
    }
    const double determinant = xx * yy - xy * xy;
    if (determinant <= 1e-12) return true;
    const double explained = (yy * (xa * xa + xb * xb) - 2 * xy * (xa * ya + xb * yb) +
                              xx * (ya * ya + yb * yb)) / determinant;
    // A coherent change of direction across the patch is evidence of a
    // curved surface that RANSAC has approximated by a local tangent plane.
    return explained <= .000225 * count || explained <= .55 * variation;
}

Vec3 seamAxis(const Revolution& wall, const std::vector<Vec3>& neighborDirections) {
    const auto [x, y] = frame(wall.axis);
    Vec3 axis = x;
    double best = -1;
    for (int i = 0; i < 32; ++i) {
        const auto theta = twoPi * (i + .37) / 32;
        const auto candidate = add(scale(x, std::cos(theta)), scale(y, std::sin(theta)));
        double score = 1;
        for (const auto adjacent : neighborDirections) {
            const auto across = cross(wall.axis, adjacent);
            if (length(across) < 1e-4) continue;
            score = std::min(score, std::min(std::abs(dot(candidate, normalized(across))),
                                            std::abs(dot(candidate, normalized(cross(across, wall.axis))))));
        }
        if (score > best) { best = score; axis = candidate; }
    }
    return axis;
}

End findEnd(const Revolution& wall, double expected, const std::vector<const SurfacePatch*>& planes,
            const SurfaceAnalysisResult& analysis, const PointIndex& samples, double spacing, double tolerance) {
    End best;
    const auto matchTolerance = std::max(4 * tolerance, 2.5 * spacing);
    double gap = matchTolerance;
    for (const auto* patch : planes) {
        const auto& plane = std::get<PlaneEvidence>(analysis.surfaces[patch->surfaceId - 1]).plane;
        const double alignment = dot(plane.normal, wall.axis);
        if (std::abs(alignment) < 1 - 1e-6) continue;
        const double height = -(dot(plane.normal, wall.origin) + plane.offset) / alignment;
        if (std::abs(height - expected) >= gap) continue;
        const double radius = wall.radiusAt(height);
        if (radius < 0) continue;
        const auto center = add(wall.origin, scale(wall.axis, height));
        const auto [x, y] = frame(wall.axis);
        Extents extents;
        unsigned sectors = 0;
        bool inner = false;
        double farthest = 0;
        for (const auto id : patch->supportPointIds) {
            const auto p = subtract(samples.at(id)->position, center);
            const double u = dot(p, x), v = dot(p, y);
            const double r = std::hypot(u, v);
            extents.add(u, v);
            farthest = std::max(farthest, r);
            inner |= r < radius * .55;
            if (std::abs(r - radius) <= matchTolerance) {
                const auto angle = std::atan2(v, u) + twoPi;
                sectors |= 1u << (static_cast<unsigned>(angle * 8 / twoPi) % 8);
            }
        }
        int occupied = 0;
        for (auto mask = sectors; mask; mask >>= 1) occupied += mask & 1;
        if (extents.u0 > 0 || extents.u1 < 0 || extents.v0 > 0 || extents.v1 < 0 || occupied < 6) continue;
        const bool local = farthest <= radius + std::max(.2 * radius, 2 * tolerance);
        const auto kind = local ? (inner ? End::Floor : End::Shoulder) : (inner ? End::Unknown : End::Mouth);
        if (kind == End::Unknown) continue;
        if (kind == End::Mouth) {
            // An opening whose circle reaches the edge of the adjacent
            // surface needs to participate in the partition.
            const double rim = radius - tolerance;
            if (extents.u0 > -rim || extents.u1 < rim || extents.v0 > -rim || extents.v1 < rim) continue;
        }
        best = {patch, height, kind};
        gap = std::abs(height - expected);
    }
    return best;
}

double adjacentStep(const Revolution& wall, const End& end, int outward, bool larger,
                    const std::vector<Revolution>& walls, double tolerance, double spacing) {
    for (const auto& other : walls) {
        if (&wall == &other || !other.fullCircle || other.signedSupport > .25 ||
            std::abs(dot(wall.axis, other.axis)) < 1 - 1e-6) continue;
        const auto delta = subtract(other.origin, wall.origin);
        if (length(cross(delta, wall.axis)) > tolerance) continue;
        for (const double height : {other.low, other.high}) {
            const auto toward = dot(wall.axis, add(delta, scale(other.axis, height)));
            const auto depth = dot(wall.axis, other.axis) * (height == other.low ? other.high - height : other.low - height);
            const auto radiusDifference = other.radiusAt(height) - wall.radiusAt(end.height);
            if (depth * outward > tolerance && std::abs(toward - end.height) <= std::max(3 * tolerance, 2 * spacing) &&
                (larger ? radiusDifference : -radiusDifference) > tolerance) return std::abs(depth);
        }
    }
    return 0;
}

TopoDS_Shape regularHoleTool(const Revolution& wall, const End& low, const End& high,
    const std::vector<Revolution>& walls, Vec3 x, double spacing, double tolerance,
    bool& lowStep, bool& highStep) {
    if (!wall.fullCircle || wall.signedSupport > .25 || low.kind == End::Unknown ||
        high.kind == End::Unknown || low.patch == high.patch) return {};
    const auto connects = [&](const End& end, int outward) {
        return end.kind != End::Shoulder || adjacentStep(wall, end, outward, false, walls, tolerance, spacing) > 0;
    };
    if (!connects(low, -1) || !connects(high, 1) || (low.kind == End::Floor && high.kind == End::Floor)) return {};
    const double overshoot = std::clamp(4 * tolerance, 2., 5.);
    const auto extend = [&](const End& end, int outward, bool& step) {
        const auto adjacentDepth = adjacentStep(wall, end, outward, true, walls, tolerance, spacing);
        step = adjacentDepth > 0;
        if (step) return std::min(overshoot, adjacentDepth * .25);
        return end.kind == End::Mouth ? overshoot : 0.;
    };
    double lower = low.height - extend(low, -1, lowStep);
    if (wall.angle > 0) lower = std::max(0., lower);
    const double upper = high.height + extend(high, 1, highStep);
    if (upper - lower <= tolerance) return {};
    const gp_Ax2 axis(point(add(wall.origin, scale(wall.axis, lower))), direction(wall.axis), direction(x));
    if (wall.angle == 0) return BRepPrimAPI_MakeCylinder(axis, wall.radius, upper - lower).Solid();
    return BRepPrimAPI_MakeCone(axis, wall.radiusAt(lower), wall.radiusAt(upper), upper - lower).Solid();
}

TopoDS_Face revolutionFace(const Revolution& wall, Vec3 x, double spacing, double tolerance) {
    const double pad = std::max({.18 * (wall.high - wall.low), 4 * tolerance, 2 * spacing,
                                 .3 * wall.radiusAt(wall.high)});
    const gp_Ax3 placement(point(wall.origin), direction(wall.axis), direction(x));
    if (wall.angle > 0) {
        const double cosine = std::cos(wall.angle);
        BRepBuilderAPI_MakeFace make(gp_Cone(placement, wall.angle, 0),
            0, twoPi, std::max(0., wall.low - pad) / cosine, (wall.high + pad) / cosine);
        return make.IsDone() ? make.Face() : TopoDS_Face{};
    }
    BRepBuilderAPI_MakeFace make(gp_Cylinder(placement, wall.radius), 0, twoPi, wall.low - pad, wall.high + pad);
    return make.IsDone() ? make.Face() : TopoDS_Face{};
}
} // namespace

bool supportedAnalyticPatch(const PrimitiveEvidence& evidence, const std::vector<PointId>& ids,
                            const PointIndex& samples) {
    if (ids.size() < 6) return false;
    if (const auto* plane = std::get_if<PlaneEvidence>(&evidence))
        return planarNormals(plane->plane.normal, ids, samples);
    if (const auto* sphere = std::get_if<SphereEvidence>(&evidence)) {
        Vec3 mean;
        for (const auto id : ids)
            mean = add(mean, scale(subtract(samples.at(id)->position, sphere->sphere.center), 1 / sphere->sphere.radius));
        return length(mean) < .79 * ids.size();
    }
    const auto kind = primitiveKind(evidence);
    if (kind == PrimitiveKind::Torus) return true;
    const auto axis = primitiveAxis(evidence), origin = primitiveCenter(evidence);
    if (supportAngle(origin, axis, ids, samples) < .24 * twoPi) return false;
    const auto anchor = samples.at(ids.front())->position;
    std::size_t normals = 0, inliers = 0;
    double z = 0, slope = 0, zz = 0, ss = 0, zs = 0;
    for (const auto id : ids) {
        const auto& sample = *samples.at(id);
        if (const auto n = sampleNormal(sample)) {
            ++normals;
            inliers += surfaceNormalAlignment(evidence, sample.position, *n) >= .993;
            const double height = dot(subtract(sample.position, anchor), axis);
            const double inclination = std::abs(dot(*n, axis));
            z += height;
            slope += inclination;
            zz += height * height;
            ss += inclination * inclination;
            zs += height * inclination;
        }
    }
    if (normals < 12) return true;
    if (inliers < .65 * normals) return false;
    zz -= z * z / normals;
    ss -= slope * slope / normals;
    zs -= z * slope / normals;
    // Axial inclination is constant on a circular cylinder or cone. A
    // systematic slope change along the axis leaves the patch in the residual.
    return zz <= 1e-12 || zs * zs <= zz * std::max(.0001 * normals, .6 * ss);
}

CuttingGeometry makeCuttingGeometry(const PointStore& points, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples, const KdTree& tree, double spacing, double tolerance,
    const BrepClosureOptions& options, ClosedBrepResult& result, const std::function<bool()>& cancelled) {
    CuttingGeometry output;
    std::vector<const SurfacePatch*> planes;
    std::vector<Revolution> walls;
    std::unordered_map<PatchId, const SurfacePatch*> patches;
    std::unordered_set<SurfaceId> completeSurfaces;
    for (const auto& patch : analysis.patches) {
        if (cancelled && cancelled()) return {};
        patches.emplace(patch.id, &patch);
        if (!patch.surfaceId || patch.surfaceId > analysis.surfaces.size() || patch.supportPointIds.size() < 6) continue;
        const auto& surface = analysis.surfaces[patch.surfaceId - 1];
        if (std::holds_alternative<PlaneEvidence>(surface)) {
            planes.push_back(&patch);
            continue;
        }
        Revolution wall{&patch, {}, {}, 0, 0};
        if (const auto* cylinder = std::get_if<CylinderEvidence>(&surface)) {
            wall.origin = cylinder->cylinder.axisPoint;
            wall.axis = cylinder->cylinder.axisDirection;
            wall.radius = cylinder->cylinder.radius;
        } else if (const auto* cone = std::get_if<ConeEvidence>(&surface)) {
            wall.origin = cone->cone.apex;
            wall.axis = cone->cone.axisDirection;
            wall.angle = cone->cone.openingAngleRadians;
        } else if (completeSurfaces.insert(patch.surfaceId).second) {
            TopoDS_Shape shape;
            if (const auto* sphere = std::get_if<SphereEvidence>(&surface))
                shape = BRepPrimAPI_MakeSphere(point(sphere->sphere.center), sphere->sphere.radius).Shape();
            if (const auto* torus = std::get_if<TorusEvidence>(&surface))
                shape = BRepPrimAPI_MakeTorus(gp_Ax2(point(torus->torus.center), direction(torus->torus.axisDirection)),
                    torus->torus.majorRadius, torus->torus.minorRadius).Shape();
            for (TopExp_Explorer face(shape, TopAbs_FACE); face.More(); face.Next())
                output.faces.push_back({TopoDS::Face(face.Current()),
                    std::holds_alternative<SphereEvidence>(surface) ? BrepCuttingFace::Kind::Sphere :
                        BrepCuttingFace::Kind::Torus, patch.id});
            continue;
        } else continue;
        std::size_t signedCount = 0;
        for (const auto id : patch.supportPointIds) {
            const auto& p = *samples.at(id);
            const auto d = subtract(p.position, wall.origin);
            const double height = dot(d, wall.axis);
            wall.low = std::min(wall.low, height);
            wall.high = std::max(wall.high, height);
            const auto n = sampleNormal(p);
            const auto radial = subtract(d, scale(wall.axis, height));
            if (n && p.normalOrientationKnown && length(radial) > Precision::Confusion()) {
                wall.signedSupport += dot(*n, normalized(radial));
                ++signedCount;
            }
        }
        if (signedCount) wall.signedSupport /= signedCount;
        wall.fullCircle = supportAngle(wall.origin, wall.axis, patch.supportPointIds, samples) > .86 * twoPi;
        if (wall.high - wall.low > Precision::Confusion()) walls.push_back(wall);
    }
    std::unordered_map<PatchId, std::vector<const SurfacePatch*>> adjacent;
    for (const auto& relation : analysis.relations) {
        if (relation.kind != SurfaceRelationKind::Adjacent && relation.kind != SurfaceRelationKind::Intersect) continue;
        const auto a = patches.find(relation.first), b = patches.find(relation.second);
        if (a != patches.end() && b != patches.end()) {
            adjacent[a->first].push_back(b->second);
            adjacent[b->first].push_back(a->second);
        }
    }
    std::unordered_set<PatchId> delayedCaps;
    std::vector<const Revolution*> partitionWalls;
    for (const auto& wall : walls) {
        if (cancelled && cancelled()) return {};
        std::vector<Vec3> directions;
        for (const auto* neighbor : adjacent[wall.patch->id]) {
            const auto& primitive = analysis.surfaces[neighbor->surfaceId - 1];
            if (const auto* plane = std::get_if<PlaneEvidence>(&primitive)) directions.push_back(plane->plane.normal);
            else if (const auto* cylinder = std::get_if<CylinderEvidence>(&primitive)) directions.push_back(cylinder->cylinder.axisDirection);
            else if (const auto* cone = std::get_if<ConeEvidence>(&primitive)) directions.push_back(cone->cone.axisDirection);
        }
        const auto x = seamAxis(wall, directions);
        auto low = findEnd(wall, wall.low, planes, analysis, samples, spacing, tolerance);
        auto high = findEnd(wall, wall.high, planes, analysis, samples, spacing, tolerance);
        if (options.separateRegularHoles) {
            bool lowStep = false, highStep = false;
            auto tool = regularHoleTool(wall, low, high, walls, x, spacing, tolerance, lowStep, highStep);
            if (!tool.IsNull()) {
                output.holeTools.push_back(tool);
                if (lowStep || low.kind != End::Mouth) delayedCaps.insert(low.patch->id);
                if (highStep || high.kind != End::Mouth) delayedCaps.insert(high.patch->id);
                continue;
            }
        }
        const auto face = revolutionFace(wall, x, spacing, tolerance);
        if (face.IsNull()) continue;
        partitionWalls.push_back(&wall);
        output.faces.push_back({face,
            wall.angle > 0 ? BrepCuttingFace::Kind::Cone : BrepCuttingFace::Kind::Cylinder, wall.patch->id});
    }
    std::vector<std::pair<const SurfacePatch*, TopoDS_Face>> planarCutters;
    std::vector<const SurfacePatch*> partitionPlanes;
    for (const auto* patch : planes) {
        if (cancelled && cancelled()) return {};
        if (delayedCaps.count(patch->id)) continue;
        const auto& evidence = std::get<PlaneEvidence>(analysis.surfaces[patch->surfaceId - 1]);
        auto face = planeFace(evidence, *patch, adjacent[patch->id], samples,
                              options.planeMarginFraction, spacing, tolerance);
        if (!face.IsNull()) {
            planarCutters.emplace_back(patch, std::move(face));
            partitionPlanes.push_back(patch);
        }
    }
    const bool fitEngineeringContours = options.automaticPlanarSewing && options.useObservedContourCutters &&
        options.planarBoundaries.empty();
    for (auto& [patch, face] : planarCutters) {
        if (cancelled && cancelled()) return {};
        const auto& evidence = std::get<PlaneEvidence>(analysis.surfaces[patch->surfaceId - 1]);
        std::vector<TopoDS_Face> engineeringFaces;
        auto contour = fitPlaneContour(evidence, *patch, samples, analysis.options.supportMeshing,
            std::min(tolerance, .5 * spacing), tolerance,
            fitEngineeringContours ? &engineeringFaces : nullptr, cancelled);
        CuttingGeometry::Face cutter{std::move(face), BrepCuttingFace::Kind::Plane, patch->id};
        if (contour) {
            if (options.useObservedContourCutters)
                cutter.contourShape = makeContourCutter(*contour, *patch, partitionPlanes, partitionWalls,
                    analysis, samples, spacing, tolerance, cancelled);
            cutter.contour = std::make_shared<const ContourMembership>(
                [contour = std::move(*contour)](Vec3 position) { return contour.includes(position); });
        }
        for (auto& engineeringFace : engineeringFaces) {
            CuttingGeometry::Face bounded{std::move(engineeringFace), BrepCuttingFace::Kind::Plane, patch->id};
            bounded.contour = cutter.contour;
            output.automaticPlanarFaces.push_back(std::move(bounded));
        }
        output.faces.push_back(std::move(cutter));
    }
    auto freeform = fitFreeformFaces(points, analysis, samples, tree, spacing, tolerance,
                                    options.freeformExtendFraction, result.diagnostics, cancelled);
    result.quality.freeformFaceCount = freeform.size();
    result.diagnostics.push_back("Cutting geometry: " + std::to_string(planarCutters.size()) +
        " planar patches, " + std::to_string(walls.size() - output.holeTools.size()) +
        " cylinder or cone patches, " + std::to_string(output.holeTools.size()) + " deferred hole tools");
    for (auto& face : freeform)
        output.faces.push_back({std::move(face), BrepCuttingFace::Kind::Freeform, std::nullopt});
    return output;
}

} // namespace reconstruction::detail::closure
