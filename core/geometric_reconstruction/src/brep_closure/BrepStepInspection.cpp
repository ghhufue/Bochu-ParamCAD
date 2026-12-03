#include "ClosureInternal.h"

#include <modeling/SketchValidation.h>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>
#include <limits>

namespace reconstruction {
namespace {
using namespace detail::closure;
using Kind = BrepStepEdge::Kind;
using ShapeMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using Ancestors = NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>;

bool interrupted(const std::function<bool()>& cancelled) {
    return cancelled && cancelled();
}

void addEdge(std::vector<BrepStepEdge>& edges, Kind kind, std::vector<PatchId> sources, const TopoDS_Edge& edge) {
    if (BRep_Tool::Degenerated(edge)) return;
    GProp_GProps properties;
    BRepGProp::LinearProperties(edge, properties);
    if (properties.Mass() <= Precision::Confusion()) return;
    const BRepAdaptor_Curve curve(edge);
    const int segments = curve.GetType() == GeomAbs_Line ? 1 : 24;
    auto& result = edges.emplace_back(BrepStepEdge{kind, std::move(sources), {}, properties.Mass()});
    for (int i = 0; i <= segments; ++i) {
        const double t = curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * i / segments;
        result.pointsMm.push_back(vector(curve.Value(t)));
    }
}

void addIntersections(const CuttingGeometry& geometry, BrepStepResult& result,
    const std::function<bool()>& cancelled, BrepStepIntersectionCache* cache,
    const std::unordered_set<PatchId>& adjusted) {
    const occ::handle<Message_ProgressIndicator> progress = cancelled ? new CancellationProgress(cancelled) : nullptr;
    std::vector<BrepStepBoundary> boundaries;
    for (const auto& face : geometry.faces) {
        const auto id = *face.patchId;
        if (boundaries.empty() || boundaries.back().id != id) boundaries.push_back({id});
        boundaries.back().faces.push_back(face.shape);
    }
    std::vector<Bnd_Box> boxes(boundaries.size());
    for (std::size_t i = 0; i < boundaries.size(); ++i)
        for (const auto& face : boundaries[i].faces)
            BRepBndLib::AddOptimal(face, boxes[i], false, false);
    for (std::size_t i = 0; i < boundaries.size(); ++i) {
        if (boxes[i].IsVoid()) continue;
        for (std::size_t j = 0; j < i; ++j) {
            if (interrupted(cancelled)) return;
            if (boxes[j].IsVoid() || boxes[i].IsOut(boxes[j])) continue;
            const auto* a = &boundaries[i];
            const auto* b = &boundaries[j];
            if (a->id > b->id) std::swap(a, b);
            const std::array<PatchId, 2> key{a->id, b->id};
            // A fused face depends on the active prefix and cannot use the snapshot cache.
            const bool reusable = cache && !adjusted.count(a->id) && !adjusted.count(b->id);
            if (reusable) {
                const auto found = cache->find(key);
                if (found != cache->end()) {
                    result.edges.insert(result.edges.end(), found->second.begin(), found->second.end());
                    continue;
                }
            }
            std::vector<BrepStepEdge> edges;
            for (const auto& faceA : a->faces) {
                const auto plane = BRepAdaptor_Surface(faceA).Plane();
                for (const auto& faceB : b->faces) {
                    if (interrupted(cancelled)) return;
                    const auto other = BRepAdaptor_Surface(faceB).Plane();
                    if (plane.Axis().IsParallel(other.Axis(), Precision::Angular())) continue;
                    BRepAlgoAPI_Section intersection(faceA, faceB, false);
                    intersection.SetNonDestructive(true);
                    intersection.Build(Message_ProgressIndicator::Start(progress));
                    if (interrupted(cancelled)) return;
                    if (intersection.HasErrors()) continue;
                    for (TopExp_Explorer it(intersection.Shape(), TopAbs_EDGE); it.More(); it.Next())
                        addEdge(edges, Kind::Intersection, {a->id, b->id}, TopoDS::Edge(it.Current()));
                }
            }
            result.edges.insert(result.edges.end(), edges.begin(), edges.end());
            if (reusable) cache->emplace(key, std::move(edges));
        }
    }
}

const StepEdgeFusion* sourceFusion(const BrepStepEdge& edge, const std::vector<StepEdgeFusion>& fusions) {
    if (edge.sources.size() != 2 || edge.pointsMm.size() != 2) return nullptr;
    const auto a = point(edge.pointsMm.front()), b = point(edge.pointsMm.back());
    for (const auto& fusion : fusions) {
        constexpr double matchTolerance = 1e-5;
        if (!std::equal(edge.sources.begin(), edge.sources.end(), fusion.sources.begin()) ||
            fusion.line.Distance(a) > matchTolerance || fusion.line.Distance(b) > matchTolerance) continue;
        const gp_Vec direction(fusion.line.Direction());
        const double t0 = gp_Vec(fusion.line.Location(), a).Dot(direction);
        const double t1 = gp_Vec(fusion.line.Location(), b).Dot(direction);
        if (std::min(t0, t1) >= fusion.start - matchTolerance &&
            std::max(t0, t1) <= fusion.end + matchTolerance) return &fusion;
    }
    return nullptr;
}

TopoDS_Face expandedPlane(const TopoDS_Face& face, double tolerance) {
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    const auto uPad = std::max(4 * tolerance, .15 * (u1 - u0));
    const auto vPad = std::max(4 * tolerance, .15 * (v1 - v0));
    BRepBuilderAPI_MakeFace expanded(BRepAdaptor_Surface(face).Plane(),
        u0 - uPad, u1 + uPad, v0 - vPad, v1 + vPad);
    return expanded.IsDone() ? expanded.Face() : face;
}

} // namespace

void detail::closure::appendCuttingIntersections(const std::vector<BrepStepFace>& splitFaces,
    std::vector<BrepStepEdge>& output, const std::function<bool()>& cancelled) {
    ShapeMap edges;
    std::vector<std::vector<std::size_t>> incidentFaces;
    std::vector<std::optional<gp_Dir>> normals(splitFaces.size());
    for (std::size_t i = 0; i < splitFaces.size(); ++i) {
        if (interrupted(cancelled)) return;
        const auto& face = splitFaces[i];
        const BRepAdaptor_Surface surface(face.shape);
        if (surface.GetType() != GeomAbs_Plane) continue;
        normals[i] = surface.Plane().Axis().Direction();
        ShapeMap faceEdges;
        TopExp::MapShapes(face.shape, TopAbs_EDGE, faceEdges);
        for (int j = 1; j <= faceEdges.Extent(); ++j) {
            const auto index = static_cast<std::size_t>(edges.Add(faceEdges(j)) - 1);
            if (index == incidentFaces.size()) incidentFaces.emplace_back();
            incidentFaces[index].push_back(i);
        }
    }
    // General Fuse has already divided each section into shared edge segments, including
    // intersections between cutters that did not form the boundary of a Cell.
    for (std::size_t i = 0; i < incidentFaces.size(); ++i) {
        if (interrupted(cancelled)) return;
        const auto& incident = incidentFaces[i];
        std::vector<PatchId> sources;
        for (std::size_t j = 1; j < incident.size(); ++j) {
            const auto a = incident[j];
            for (std::size_t k = 0; k < j; ++k) {
                const auto b = incident[k];
                if (normals[a]->IsParallel(*normals[b], Precision::Angular())) continue;
                const auto& first = splitFaces[a].sources;
                const auto& second = splitFaces[b].sources;
                sources.insert(sources.end(), first.begin(), first.end());
                sources.insert(sources.end(), second.begin(), second.end());
            }
        }
        std::sort(sources.begin(), sources.end());
        sources.erase(std::unique(sources.begin(), sources.end()), sources.end());
        if (sources.size() >= 2)
            addEdge(output, Kind::CuttingIntersection, std::move(sources), TopoDS::Edge(edges(static_cast<int>(i + 1))));
    }
}
double brepContourSpacing(const std::vector<contour_fitting::Contour>& contours) {
    std::vector<double> spacings;
    const auto measure = [&](const contour_fitting::Ring& ring) {
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const auto a = ring[i], b = ring[(i + 1) % ring.size()];
            const auto distance = std::hypot(a.x - b.x, a.y - b.y);
            if (distance > 0) spacings.push_back(distance);
        }
    };
    for (const auto& contour : contours) {
        measure(contour.outer);
        for (const auto& hole : contour.holes) measure(hole);
    }
    if (spacings.empty()) return 0;
    const auto median = spacings.begin() + spacings.size() / 2;
    std::nth_element(spacings.begin(), median, spacings.end());
    return *median;
}

contour_fitting::ParameterizationOptions brepEngineeringContourOptions(double toleranceMm, double spacingMm) {
    const double limit = spacingMm > 0 ? .5 * spacingMm : toleranceMm;
    const double tolerance = std::max(1e-6, std::min(toleranceMm, limit));
    const double spacing = std::max(tolerance, spacingMm);
    contour_fitting::ParameterizationOptions options{tolerance, 256, true};
    options.engineering = contour_fitting::ParameterizationOptions::Engineering{spacing, 3 * spacing, 1.25 * spacing};
    return options;
}

std::vector<modeling::SketchFeatureParams> brepContourSketches(const modeling::Plane3d& plane,
    const std::vector<contour_fitting::FittedContour>& contours, const std::function<bool()>& cancelled) {
    std::vector<modeling::SketchFeatureParams> result;
    for (const auto& contour : contours) {
        if (interrupted(cancelled)) return {};
        auto& sketch = result.emplace_back();
        sketch.plane = plane;
        sketch.keepCoincidentEndpoints = true;
        const auto append = [&](modeling::SketchGeometry geometry) {
            sketch.entities.push_back({static_cast<modeling::SketchEntityId>(sketch.entities.size() + 1),
                std::move(geometry)});
        };
        const auto appendRing = [&](const contour_fitting::FittedRing& ring) {
            if (ring.circle) {
                const auto& [center, radius] = *ring.circle;
                append(modeling::Circle2D{center.x, center.y, radius});
                return;
            }
            for (std::size_t i = 0; i < ring.polyline.size(); ++i) {
                const auto a = ring.polyline[i], b = ring.polyline[(i + 1) % ring.polyline.size()];
                if (!ring.arcs.empty() && ring.arcs[i]) {
                    const auto m = ring.arcs[i]->pointAt(.5);
                    append(modeling::Arc2D{{a.x, a.y}, {m.x, m.y}, {b.x, b.y}});
                } else append(modeling::Line2D{a.x, a.y, b.x, b.y});
            }
        };
        appendRing(contour.outer);
        for (const auto& hole : contour.holes) appendRing(hole);
    }
    return result;
}

void detail::closure::markStepEdgeFusions(BrepStepResult& step, const std::vector<StepEdgeFusion>& fusions) {
    std::unordered_set<const StepEdgeFusion*> sewnFusions;
    for (auto& edge : step.edges) {
        if (edge.kind != Kind::Shared) continue;
        if (const auto* fusion = sourceFusion(edge, fusions)) {
            edge.kind = Kind::Fused;
            edge.maxAdjustmentMm = fusion->maxAdjustmentMm;
            sewnFusions.insert(fusion);
        }
    }
    step.edges.erase(std::remove_if(step.edges.begin(), step.edges.end(), [&](const auto& edge) {
        return edge.kind == Kind::Intersection && sewnFusions.count(sourceFusion(edge, fusions));
    }), step.edges.end());
}

void detail::closure::inspectSewing(const BRepBuilderAPI_Sewing& sewing, const PlanarBoundaryFaces& boundaries,
    BrepStepResult& step, const std::function<bool()>& cancelled) {
    const auto& sewn = sewing.SewedShape();
    if (sewn.IsNull()) return;
    ShapeMap shellFaces, allFaces;
    for (TopExp_Explorer shells(sewn, TopAbs_SHELL); shells.More(); shells.Next()) {
        if (BRep_Tool::IsClosed(shells.Current())) ++step.closedShells;
        else ++step.openShells;
        TopExp::MapShapes(shells.Current(), TopAbs_FACE, shellFaces);
    }
    TopExp::MapShapes(sewn, TopAbs_FACE, allFaces);
    step.openShells += allFaces.Extent() - shellFaces.Extent();

    std::vector<std::vector<PatchId>> faceSources(allFaces.Extent());
    for (const auto& input : boundaries.faces) {
        if (interrupted(cancelled)) return;
        if (!input.patchId) continue;
        const auto& mapped = sewing.IsModified(input.shape) ? sewing.Modified(input.shape) : input.shape;
        for (TopExp_Explorer faces(mapped, TopAbs_FACE); faces.More(); faces.Next()) {
            const int i = allFaces.FindIndex(faces.Current());
            if (i) faceSources[i - 1].push_back(*input.patchId);
        }
    }

    Ancestors uses;
    TopExp::MapShapesAndUniqueAncestors(sewn, TopAbs_EDGE, TopAbs_FACE, uses);
    ShapeMap nonManifold;
    for (int i = 1; i <= sewing.NbMultipleEdges(); ++i) nonManifold.Add(sewing.MultipleEdge(i));
    for (int i = 1; i <= uses.Extent(); ++i) {
        if (interrupted(cancelled)) return;
        const auto& edge = uses.FindKey(i);
        const auto& owners = uses(i);
        std::vector<PatchId> sources;
        for (const auto& owner : owners) {
            const int source = allFaces.FindIndex(owner);
            if (!source) continue;
            const auto& ids = faceSources[source - 1];
            sources.insert(sources.end(), ids.begin(), ids.end());
        }
        std::sort(sources.begin(), sources.end());
        sources.erase(std::unique(sources.begin(), sources.end()), sources.end());
        const auto kind = owners.Extent() > 2 || nonManifold.Contains(edge) ? Kind::NonManifold
            : owners.Extent() == 2 ? Kind::Shared : Kind::Free;
        addEdge(step.edges, kind, std::move(sources), TopoDS::Edge(edge));
    }
}

BrepStepBoundary prepareBrepStepBoundary(PatchId id, const BrepPlanarBoundary& boundary) {
    BrepStepBoundary result;
    result.id = id;
    try {
        for (const auto& region : boundary.regions) {
            TopoDS_Face face;
            if (!modeling::buildPlanarSketchFace(region, face, result.error)) break;
            GProp_GProps properties;
            BRepGProp::SurfaceProperties(face, properties);
            result.areaMm2 += properties.Mass();
            result.faces.push_back(std::move(face));
        }
    } catch (const Standard_Failure& failure) {
        result.error = failure.what();
    }
    if (result.faces.empty() && result.error.empty()) result.error = "Missing confirmed contour";
    if (!result.error.empty()) {
        result.faces.clear();
        result.areaMm2 = 0;
    }
    return result;
}

BrepStepResult inspectBrepStep(const std::vector<const BrepStepBoundary*>& boundaries,
    const std::array<double, 6>& boundsMm, double toleranceMm, BrepStepMode mode,
    const std::function<bool()>& cancelled, BrepStepIntersectionCache* intersections, bool fuseEdges,
    const std::vector<std::array<PatchId, 2>>& relatedPatches) {
    BrepStepResult result;
    toleranceMm = std::max(toleranceMm, Precision::Confusion());
    const double diagonal = std::hypot(boundsMm[1] - boundsMm[0], boundsMm[3] - boundsMm[2],
                                       boundsMm[5] - boundsMm[4]);
    const double fuzzy = std::max(Precision::Confusion(), std::min(.1 * toleranceMm, 1e-4 * diagonal));
    Bnd_Box envelope;
    envelope.Update(boundsMm[0], boundsMm[2], boundsMm[4], boundsMm[1], boundsMm[3], boundsMm[5]);
    CuttingGeometry geometry;
    const bool expanded = mode == BrepStepMode::ExpandedPlanes || mode == BrepStepMode::LocallyExtendedContours;
    try {
        for (const auto* boundary : boundaries) {
            if (interrupted(cancelled)) return result;
            if (!boundary->error.empty()) {
                result.partition.error = boundary->error;
                return result;
            }
            for (const auto& face : boundary->faces)
                geometry.faces.push_back({face, BrepCuttingFace::Kind::Plane, boundary->id});
        }
        if (!geometry.faces.empty()) {
            const auto fusions = fuseEdges ? fuseStepEdges(geometry, toleranceMm, cancelled) : std::vector<StepEdgeFusion>{};
            if (interrupted(cancelled)) return result;
            PlanarBoundaryFaces sewing;
            for (const auto& face : geometry.faces) {
                result.contourFaces.push_back({face.shape, *face.patchId});
                auto copy = face;
                copy.shape = TopoDS::Face(BRepBuilderAPI_Copy(face.shape, false, false).Shape());
                sewing.faces.push_back(std::move(copy));
            }
            sewing.confirmedCount = sewing.faces.size();
            BrepInspectionAttempt attempt;
            const bool inferSides = mode == BrepStepMode::InferredSideWalls;
            sewPlanarBoundaryFaces(sewing, toleranceMm, attempt, result.sewingError, cancelled, &result, inferSides);
            result.partition.inferredSideFaceCount = attempt.inferredSideFaceCount;
            if (interrupted(cancelled)) return result;
            if (!expanded) {
                std::unordered_set<PatchId> adjusted;
                for (const auto& fusion : fusions) adjusted.insert(fusion.sources.begin(), fusion.sources.end());
                addIntersections(geometry, result, cancelled, intersections, adjusted);
            }
            markStepEdgeFusions(result, fusions);
            if (inferSides)
                geometry.faces.insert(geometry.faces.end(), sewing.faces.begin() + sewing.confirmedCount, sewing.faces.end());
            if (mode == BrepStepMode::ExpandedPlanes)
                for (auto& face : geometry.faces) face.shape = expandedPlane(face.shape, toleranceMm);
            if (mode == BrepStepMode::LocallyExtendedContours) {
                LocalContourSupport support;
                for (const auto* boundary : boundaries)
                    if (boundary->support) support.emplace(boundary->id, boundary->support);
                auto extensions = extendLocalContours(geometry, support, relatedPatches, toleranceMm, fuzzy,
                    std::numeric_limits<double>::infinity(), cancelled);
                result.partition.localContacts = std::move(extensions.contacts);
                result.partition.unsupportedLocalContacts = extensions.unsupported;
                result.partition.ambiguousLocalContacts = extensions.ambiguous;
                geometry.faces.insert(geometry.faces.end(), extensions.faces.begin(), extensions.faces.end());
            }
        }
    } catch (const Standard_Failure& failure) {
        result.sewingError = failure.what();
    }
    try {
        if (!interrupted(cancelled)) {
            inspectPartition(envelope, geometry, fuzzy, result, cancelled);
            if (expanded && result.partition.error.empty()) appendCuttingIntersections(result.splitFaces, result.edges, cancelled);
        }
    } catch (const Standard_Failure& failure) {
        result.partition.error = failure.what();
    }
    return result;
}

} // namespace reconstruction
