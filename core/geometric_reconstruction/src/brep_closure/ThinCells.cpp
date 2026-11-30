#include "ClosureInternal.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepTools.hxx>
#include <ElSLib.hxx>
#include <gp_Pln.hxx>
#include <gp_Cylinder.hxx>
#include <Standard_Failure.hxx>

#include <unordered_set>

namespace reconstruction::detail::closure {
namespace {
using Status = BrepThinCellEvidence::Status;
using Kind = BrepCuttingFace::Kind;

struct Range {
    double minimum = INFINITY, maximum = -INFINITY;
    void add(double value) {
        minimum = std::min(minimum, value);
        maximum = std::max(maximum, value);
    }
    double span() const { return std::max(0., maximum - minimum); }
    double overlap(const Range& other) const {
        return std::max(0., std::min(maximum, other.maximum) - std::max(minimum, other.minimum));
    }
};

using Observations = std::vector<const PointSample*>;
Observations samplePatch(const SurfacePatch& patch, const PointIndex& index) {
    Observations observations;
    const auto count = std::min<std::size_t>(patch.supportPointIds.size(), 384);
    observations.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto id = patch.supportPointIds[i * patch.supportPointIds.size() / count];
        if (const auto found = index.find(id); found != index.end()) observations.push_back(found->second);
    }
    return observations;
}

template<class Direction>
int signedSupport(const Observations& observations, const Direction& expected) {
    int positive = 0, negative = 0;
    for (const auto* observation : observations) {
        if (!observation->normalOrientationKnown || observation->confidence < .5) continue;
        const auto n = sampleNormal(*observation);
        if (!n) continue;
        const auto alignment = dot(*n, expected(observation->position));
        positive += alignment > .75;
        negative += alignment < -.75;
    }
    if (positive + negative < 6) return 0;
    if (positive >= 4 * negative) return 1;
    if (negative >= 4 * positive) return -1;
    return 0;
}

Range project(const Observations& observations, Vec3 axis) {
    Range range;
    for (const auto* observation : observations) range.add(dot(axis, observation->position));
    return range;
}

double footprintOverlap(const Observations& first, const Observations& second, Vec3 normal) {
    const auto u = normalized(cross(normal, std::abs(normal.z) < .8 ? Vec3{0,0,1} : Vec3{0,1,0}));
    const auto v = cross(normal, u);
    const auto a = project(first, u), b = project(first, v), c = project(second, u), d = project(second, v);
    const auto smallerArea = std::min(a.span() * b.span(), c.span() * d.span());
    return smallerArea > 0 ? a.overlap(c) * b.overlap(d) / smallerArea : 0;
}

struct PatchEvidence {
    const SurfacePatch* patch;
    const PrimitiveEvidence* surface;
    Observations observations;
    int sign;
};

std::vector<PatchEvidence> analyticPatches(const SurfaceAnalysisResult& analysis, const PointIndex& samples) {
    std::vector<PatchEvidence> result;
    for (const auto& patch : analysis.patches) {
        if (!patch.surfaceId || patch.surfaceId > analysis.surfaces.size()) continue;
        const auto& surface = analysis.surfaces[patch.surfaceId - 1];
        const auto* plane = std::get_if<PlaneEvidence>(&surface);
        const auto* cylinder = std::get_if<CylinderEvidence>(&surface);
        if (!plane && !cylinder) continue;
        auto observations = samplePatch(patch, samples);
        if (observations.empty()) continue;
        const auto sign = signedSupport(observations, [&](Vec3 p) {
            if (plane) return plane->plane.normal;
            const auto d = subtract(p, cylinder->cylinder.axisPoint);
            const auto axis = cylinder->cylinder.axisDirection;
            return normalized(subtract(d, scale(axis, dot(d, axis))));
        });
        result.push_back({&patch, &surface, std::move(observations), sign});
    }
    return result;
}

double wallGap(const PatchEvidence& a, const PatchEvidence& b) {
    const auto* firstPlane = std::get_if<PlaneEvidence>(a.surface);
    const auto* secondPlane = std::get_if<PlaneEvidence>(b.surface);
    if (firstPlane && secondPlane) {
        const auto n = firstPlane->plane.normal;
        const auto alignment = dot(n, secondPlane->plane.normal);
        if (std::abs(alignment) < 1 - 1e-8) return 0;
        // Same-facing sheets and disjoint footprints don't bound a wall or a slot.
        if (a.sign * b.sign * alignment > 0 || footprintOverlap(a.observations, b.observations, n) <= .02) return 0;
        return std::abs(firstPlane->plane.offset - std::copysign(1., alignment) * secondPlane->plane.offset);
    }
    const auto* first = std::get_if<CylinderEvidence>(a.surface);
    const auto* second = std::get_if<CylinderEvidence>(b.surface);
    if (!first || !second || a.sign * b.sign > 0) return 0;
    const auto axis = first->cylinder.axisDirection;
    if (std::abs(dot(axis, second->cylinder.axisDirection)) < 1 - 1e-8) return 0;
    const auto axialA = project(a.observations, axis), axialB = project(b.observations, axis);
    if (axialA.overlap(axialB) <= .02 * std::min(axialA.span(), axialB.span())) return 0;
    const auto separation = length(cross(subtract(first->cylinder.axisPoint, second->cylinder.axisPoint), axis));
    return std::abs(first->cylinder.radius - second->cylinder.radius) - separation;
}

struct Residuals {
    double own = 0, other = 0;
    double exclusiveFraction = 0;
};

Residuals residuals(const Observations& observations, const gp_Pln& own, const gp_Pln& other, double separation) {
    Residuals result;
    for (const auto* sample : observations) {
        const auto a = own.Distance(point(sample->position)), b = other.Distance(point(sample->position));
        result.own += a;
        result.other += b;
        result.exclusiveFraction += b > a + separation;
    }
    const auto count = static_cast<double>(observations.size());
    return {result.own / count, result.other / count, result.exclusiveFraction / count};
}

double sharedObservations(const SurfacePatch& first, const SurfacePatch& second) {
    const auto& a = first.supportPointIds;
    const auto& b = second.supportPointIds;
    const std::unordered_set<PointId> ids(a.begin(), a.end());
    const auto shared = std::count_if(b.begin(), b.end(), [&](PointId id) { return ids.count(id) != 0; });
    return static_cast<double>(shared) / std::min(a.size(), b.size());
}

void assessPlanes(BrepThinCellEvidence& candidate, const PatchEvidence& a, const PatchEvidence& b,
                  const gp_Pln& first, const gp_Pln& second, double fuzzy, double tolerance) {
    const auto firstNormal = vector(first.Axis().Direction());
    const auto* firstEvidence = std::get_if<PlaneEvidence>(a.surface);
    const auto* secondEvidence = std::get_if<PlaneEvidence>(b.surface);
    const auto normalAgreement = a.sign * b.sign *
        dot(firstEvidence->plane.normal, secondEvidence->plane.normal);
    const auto initialA = residuals(a.observations, first, second, 0);
    const auto initialB = residuals(b.observations, second, first, 0);
    const double noise = initialA.own + initialB.own;
    const double separation = std::max(2 * fuzzy, noise);
    const auto qualityA = residuals(a.observations, first, second, separation);
    const auto qualityB = residuals(b.observations, second, first, separation);
    candidate.combinedFitResidualMm = noise;
    candidate.exclusiveObservationFractions = {qualityA.exclusiveFraction, qualityB.exclusiveFraction};
    candidate.sharedObservationFraction = sharedObservations(*a.patch, *b.patch);
    if (normalAgreement < -.9 ||
        (qualityA.exclusiveFraction >= .6 && qualityB.exclusiveFraction >= .6)) {
        candidate.status = Status::SeparateSurfaces;
        return;
    }
    const double overlap = footprintOverlap(a.observations, b.observations, firstNormal);
    const bool sameObservations = candidate.sharedObservationFraction >= .5;
    const bool sameNoisySurface = normalAgreement > .9 && overlap >= .65 && *candidate.planeGapMm <= 2 * noise &&
        qualityA.exclusiveFraction < .2 && qualityB.exclusiveFraction < .2;
    const double toFirst = qualityA.own + qualityB.other;
    const double toSecond = qualityA.other + qualityB.own;
    const double combinedMean = std::min(toFirst, toSecond);
    if ((sameObservations || sameNoisySurface) && combinedMean <= tolerance && *candidate.planeGapMm <= tolerance) {
        candidate.status = Status::DuplicatePlanes;
        candidate.preferredCuttingFace = (*candidate.cuttingFaces)[toFirst <= toSecond ? 0 : 1];
    }
}

TopoDS_Face mergedPlane(const TopoDS_Face& first, const TopoDS_Face& second, double limit) {
    const auto target = BRepAdaptor_Surface(first).Plane();
    Range u, v;
    for (const auto& face : {first, second}) {
        const auto source = BRepAdaptor_Surface(face).Plane();
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        for (const double a : {u0, u1})
            for (const double b : {v0, v1}) {
                const auto p = ElSLib::Value(a, b, source);
                if (target.Distance(p) > limit) return {};
                double x, y;
                ElSLib::Parameters(target, p, x, y);
                u.add(x);
                v.add(y);
            }
    }
    BRepBuilderAPI_MakeFace make(target, u.minimum, u.maximum, v.minimum, v.maximum);
    return make.IsDone() ? make.Face() : TopoDS_Face{};
}
} // namespace

WallGap minimumWallGap(const SurfaceAnalysisResult& analysis, const PointIndex& samples, double fallback) {
    const auto patches = analyticPatches(analysis, samples);
    WallGap minimum{fallback, std::nullopt};
    for (std::size_t i = 0; i < patches.size(); ++i)
        for (std::size_t j = 0; j < i; ++j) {
            const auto gap = wallGap(patches[i], patches[j]);
            if (gap > 10 * Precision::Confusion() && gap < minimum.distanceMm)
                minimum = {gap, std::array{patches[j].patch->id, patches[i].patch->id}};
        }
    return minimum;
}

void assessThinCells(const CuttingGeometry& geometry, const SurfaceAnalysisResult& analysis, const PointIndex& samples,
    const std::vector<Vec3>& centers, const std::vector<double>& areas, double thicknessThreshold, double fuzzy,
    double tolerance, BrepInspectionAttempt& attempt, const std::function<bool()>& cancelled) {
    for (std::size_t i = 0; i < attempt.cells.size(); ++i) {
        auto& cell = attempt.cells[i];
        if (!(areas[i] > 0) || cell.volumeMm3 <= 0) continue;
        const auto thickness = 2 * cell.volumeMm3 / areas[i];
        if (thickness > thicknessThreshold) continue;
        cell.thinCell.emplace().characteristicThicknessMm = thickness;
        cell.thinCell->thresholdMm = thicknessThreshold;
    }
    if (std::none_of(attempt.cells.begin(), attempt.cells.end(), [](const auto& c) { return c.thinCell.has_value(); }))
        return;
    const auto patches = analyticPatches(analysis, samples);
    std::unordered_map<PatchId, const PatchEvidence*> byId;
    for (const auto& patch : patches) byId.emplace(patch.patch->id, &patch);
    std::vector<std::vector<std::size_t>> incident(attempt.cells.size());
    for (const auto& face : attempt.sharedFaces)
        for (const auto owner : {face.firstCell, face.secondCell})
            if (attempt.cells[owner - 1].thinCell)
                for (const auto cutter : face.cuttingFaces)
                    if (geometry.faces[cutter - 1].kind == Kind::Plane) incident[owner - 1].push_back(cutter);
    for (std::size_t i = 0; i < incident.size(); ++i) {
        if (cancelled && cancelled()) return;
        auto& cutters = incident[i];
        std::sort(cutters.begin(), cutters.end());
        cutters.erase(std::unique(cutters.begin(), cutters.end()), cutters.end());
        auto& cell = attempt.cells[i];
        const auto center = point(centers[i]);
        for (const auto first : cutters) {
            const auto& a = geometry.faces[first - 1];
            if (!a.patchId || a.mergedPatchId || !byId.count(*a.patchId)) continue;
            const auto pa = BRepAdaptor_Surface(a.shape).Plane();
            const auto na = vector(pa.Axis().Direction());
            const auto da = dot(subtract(centers[i], vector(pa.Location())), na);
            for (const auto second : cutters) {
                if (second <= first) continue;
                const auto& b = geometry.faces[second - 1];
                if (!b.patchId || b.mergedPatchId || !byId.count(*b.patchId)) continue;
                const auto pb = BRepAdaptor_Surface(b.shape).Plane();
                const auto nb = vector(pb.Axis().Direction());
                const auto alignment = dot(na, nb);
                if (std::abs(alignment) < .9999) continue;
                const auto db = dot(subtract(centers[i], vector(pb.Location())), nb) * std::copysign(1., alignment);
                if (da * db >= 0) continue;
                const auto gap = pa.Distance(center) + pb.Distance(center);
                if (gap > 2 * thicknessThreshold || (cell.thinCell->planeGapMm && gap >= *cell.thinCell->planeGapMm))
                    continue;
                cell.thinCell->cuttingFaces = std::array{first, second};
                cell.thinCell->planeGapMm = gap;
                cell.thinCell->status = Status::Uncertain;
                cell.thinCell->preferredCuttingFace.reset();
                assessPlanes(*cell.thinCell, *byId.at(*a.patchId), *byId.at(*b.patchId), pa, pb, fuzzy, tolerance);
            }
        }
    }
}

std::optional<ThinCellRepair> repairThinCell(const CuttingGeometry& geometry, const BrepInspectionAttempt& attempt,
                                           double tolerance) {
    for (const auto& cell : attempt.cells) {
        if (cell.label == BrepInspectionCell::Label::ExteriorAnchor || !cell.thinCell ||
            !cell.thinCell->preferredCuttingFace || !cell.thinCell->cuttingFaces) continue;
        const auto [first, second] = *cell.thinCell->cuttingFaces;
        const bool keepFirst = *cell.thinCell->preferredCuttingFace == first;
        const auto& a = geometry.faces[(keepFirst ? first : second) - 1];
        const auto& b = geometry.faces[(keepFirst ? second : first) - 1];
        TopoDS_Face repaired;
        try {
            repaired = mergedPlane(a.shape, b.shape, tolerance);
        } catch (const Standard_Failure&) {
            continue;
        }
        if (repaired.IsNull()) continue;
        ThinCellRepair result{geometry, {first, second}, cell.volumeMm3};
        std::shared_ptr<const ContourMembership> contour;
        if (a.contour && b.contour) {
            contour = std::make_shared<const ContourMembership>([a = a.contour, b = b.contour](Vec3 p) {
                return (*a)(p) || (*b)(p);
            });
        }
        result.geometry.faces[first - 1] = {repaired, Kind::Plane, a.patchId, b.patchId, std::move(contour)};
        result.geometry.faces.erase(result.geometry.faces.begin() + (second - 1));
        return result;
    }
    return std::nullopt;
}

std::optional<CuttingGeometry> alignTangentCylinders(const CuttingGeometry& geometry,
    const SurfaceAnalysisResult& analysis, const PointIndex& samples, const BrepInspectionAttempt& attempt,
    double spacing, double tolerance, std::vector<BrepTangentAdjustment>& adjusted) {
    if (attempt.insideComponentCount < 2) return std::nullopt;

    struct Cutter {
        std::size_t index;
        gp_Cylinder cylinder;
        const PatchEvidence* patch;
    };
    const auto patches = analyticPatches(analysis, samples);
    std::unordered_map<PatchId, const PatchEvidence*> byId;
    for (const auto& patch : patches) byId.emplace(patch.patch->id, &patch);
    std::vector<Cutter> cylinders;
    for (std::size_t i = 0; i < geometry.faces.size(); ++i) {
        const auto& face = geometry.faces[i];
        if (face.kind != Kind::Cylinder || !face.patchId) continue;
        const auto patch = byId.find(*face.patchId);
        if (patch != byId.end() && patch->second->sign > 0)
            cylinders.push_back({i, BRepAdaptor_Surface(face.shape).Cylinder(), patch->second});
    }

    // Apply a larger reference before any cylinder that may depend on it.
    std::stable_sort(cylinders.begin(), cylinders.end(), [](const auto& a, const auto& b) {
        return a.cylinder.Radius() > b.cylinder.Radius();
    });
    auto aligned = geometry;
    for (auto& inner : cylinders) {
        const auto axis = vector(inner.cylinder.Axis().Direction());
        const double radius = inner.cylinder.Radius();
        const auto innerAxial = project(inner.patch->observations, axis);
        double bestGap = std::min(.2 * tolerance, .05 * spacing);
        const Cutter* reference = nullptr;
        for (const auto& outer : cylinders) {
            const auto outerRadius = outer.cylinder.Radius();
            if (outerRadius <= 1.25 * radius ||
                std::abs(dot(axis, vector(outer.cylinder.Axis().Direction()))) < 1 - 1e-10) continue;
            const auto d = subtract(vector(inner.cylinder.Location()), vector(outer.cylinder.Location()));
            const auto radial = subtract(d, scale(axis, dot(d, axis)));
            const auto separation = length(radial);
            const auto gap = outerRadius - radius - separation;
            if (gap <= 10 * Precision::Confusion() || gap >= bestGap || separation < .25 * radius) continue;

            const auto outerAxial = project(outer.patch->observations, axis);
            const double overlap = innerAxial.overlap(outerAxial);
            if (overlap < std::max(2 * spacing, .25 * innerAxial.span())) continue;
            const auto tangentPoint = add(vector(outer.cylinder.Location()),
                scale(radial, outerRadius / separation));
            const double seamRadius = std::max(4 * spacing, 4 * tolerance);
            const auto reachesSeam = [&](const SurfacePatch& patch) {
                int nearby = 0;
                for (const auto id : patch.supportPointIds) {
                    const auto sample = samples.at(id)->position;
                    const double height = dot(sample, axis);
                    if (height < std::max(innerAxial.minimum, outerAxial.minimum) - spacing ||
                        height > std::min(innerAxial.maximum, outerAxial.maximum) + spacing) continue;
                    if (length(cross(subtract(sample, tangentPoint), axis)) <= seamRadius && ++nearby == 2) return true;
                }
                return false;
            };
            if (reachesSeam(*inner.patch->patch) && reachesSeam(*outer.patch->patch)) {
                bestGap = gap;
                reference = &outer;
            }
        }
        if (!reference) continue;

        const auto& face = geometry.faces[inner.index].shape;
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        try {
            BRepBuilderAPI_MakeFace make(gp_Cylinder(inner.cylinder.Position(), radius + bestGap), u0, u1, v0, v1);
            if (!make.IsDone()) continue;
            aligned.faces[inner.index].shape = make.Face();
            inner.cylinder.SetRadius(radius + bestGap);
            adjusted.push_back({inner.index + 1, reference->index + 1, bestGap});
        } catch (const Standard_Failure&) {
            continue;
        }
    }
    if (adjusted.empty()) return std::nullopt;
    return aligned;
}

} // namespace reconstruction::detail::closure
