#include "ClosureInternal.h"

#include <modeling/SketchValidation.h>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pln.hxx>
#include <gp_Trsf.hxx>

namespace reconstruction::detail::closure {
namespace {

using Kind = BrepCuttingFace::Kind;

double area(const TopoDS_Shape& shape) {
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(shape, properties);
    return properties.Mass();
}

double perimeter(const TopoDS_Shape& shape) {
    GProp_GProps properties;
    BRepGProp::LinearProperties(shape, properties);
    return properties.Mass();
}

bool parallel(const gp_Dir& a, const gp_Dir& b) {
    return a.IsParallel(b, 1e-4);
}

bool edgesFollow(const TopoDS_Shape& boundary, const TopoDS_Shape& target, double tolerance,
                 const std::function<bool()>& cancelled) {
    BRepExtrema_DistShapeShape distance;
    distance.LoadS2(target);
    for (TopExp_Explorer edges(boundary, TopAbs_EDGE); edges.More(); edges.Next()) {
        const auto edge = TopoDS::Edge(edges.Current());
        if (BRep_Tool::Degenerated(edge)) continue;
        const BRepAdaptor_Curve curve(edge);
        for (int i = 0; i <= 16; ++i) {
            if (cancelled && cancelled()) return false;
            const auto t = curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * (i / 16.);
            distance.LoadS1(BRepBuilderAPI_MakeVertex(curve.Value(t)).Vertex());
            if (!distance.Perform() || distance.Value() > tolerance) return false;
        }
    }
    return true;
}

TopoDS_Compound edgesOf(const TopoDS_Shape& shape) {
    BRep_Builder builder;
    TopoDS_Compound edges;
    builder.MakeCompound(edges);
    for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next()) builder.Add(edges, it.Current());
    return edges;
}

struct OpenWire {
    TopoDS_Wire shape;
    gp_Pln plane;
    double length;
};

struct OpenEdge {
    TopoDS_Edge shape;
    gp_Pln plane;
    gp_Pnt start, end;
    GeomAbs_CurveType type;
    double length;
};

TopoDS_Compound sewingFreeEdges(const BRepBuilderAPI_Sewing& sewing) {
    BRep_Builder builder;
    TopoDS_Compound freeEdges;
    builder.MakeCompound(freeEdges);
    for (int i = 1; i <= sewing.NbFreeEdges(); ++i) builder.Add(freeEdges, sewing.FreeEdge(i));
    return freeEdges;
}

std::optional<gp_Vec> sectionSweep(const gp_Pln& source, const gp_Pln& target, double tolerance) {
    const auto axis = source.Axis().Direction();
    if (!parallel(axis, target.Axis().Direction())) return {};
    const auto depth = gp_Vec(source.Location(), target.Location()).Dot(gp_Vec(axis));
    if (std::abs(depth) <= 4 * tolerance) return {};
    return gp_Vec(axis) * depth;
}

bool followsAfterSweep(const TopoDS_Shape& source, const TopoDS_Shape& target, const gp_Vec& sweep,
    double tolerance, const std::function<bool()>& cancelled) {
    gp_Trsf translation;
    translation.SetTranslation(sweep);
    const auto moved = source.Moved(TopLoc_Location(translation));
    return edgesFollow(moved, target, tolerance, cancelled) && edgesFollow(target, moved, tolerance, cancelled);
}

void appendSideFaces(const TopoDS_Shape& profile, const gp_Vec& sweep, std::vector<CuttingGeometry::Face>& result) {
    BRepPrimAPI_MakePrism prism(profile, sweep, false, true);
    if (!prism.IsDone()) return;
    for (TopExp_Explorer faces(prism.Shape(), TopAbs_FACE); faces.More(); faces.Next()) {
        const auto face = TopoDS::Face(faces.Current());
        const auto type = BRepAdaptor_Surface(face).GetType();
        const auto kind = type == GeomAbs_Plane ? Kind::Plane :
            type == GeomAbs_Cylinder ? Kind::Cylinder : Kind::Freeform;
        result.push_back({face, kind});
    }
}

struct SectionMatch { std::size_t partner; gp_Vec sweep; };

template<class Opening>
std::vector<CuttingGeometry::Face> sweepUniquePairs(const std::vector<Opening>& openings,
    const std::vector<std::vector<SectionMatch>>& matches, const std::function<bool()>& cancelled) {
    std::vector<CuttingGeometry::Face> result;
    for (std::size_t i = 0; i < openings.size(); ++i) {
        if (cancelled && cancelled()) return {};
        if (matches[i].size() != 1) continue;
        const auto& [j, sweep] = matches[i].front();
        if (j <= i || matches[j].size() != 1) continue;
        appendSideFaces(openings[i].shape, sweep, result);
    }
    return result;
}

std::vector<CuttingGeometry::Face> pairedSideFaces(const PlanarBoundaryFaces& boundaries,
    const BRepBuilderAPI_Sewing& sewing, double tolerance, const std::function<bool()>& cancelled) {
    if (sewing.NbFreeEdges() == 0 || sewing.NbMultipleEdges() != 0) return {};
    const auto freeEdges = sewingFreeEdges(sewing);

    std::vector<OpenWire> wires;
    for (const auto& face : boundaries.faces) {
        const auto plane = BRepAdaptor_Surface(face.shape).Plane();
        for (TopExp_Explorer loops(face.shape, TopAbs_WIRE); loops.More(); loops.Next()) {
            const auto wire = TopoDS::Wire(loops.Current());
            if (edgesFollow(wire, freeEdges, tolerance, cancelled)) wires.push_back({wire, plane, perimeter(wire)});
        }
    }

    std::vector<std::vector<SectionMatch>> matches(wires.size());
    for (std::size_t i = 0; i < wires.size(); ++i) {
        if (cancelled && cancelled()) return {};
        const auto& source = wires[i];
        for (std::size_t j = i + 1; j < wires.size(); ++j) {
            const auto& target = wires[j];
            if (std::abs(source.length - target.length) > 4 * tolerance) continue;
            const auto sweep = sectionSweep(source.plane, target.plane, tolerance);
            if (!sweep || !followsAfterSweep(source.shape, target.shape, *sweep, tolerance, cancelled)) continue;
            matches[i].push_back({j, *sweep});
            matches[j].push_back({i, -*sweep});
        }
    }
    return sweepUniquePairs(wires, matches, cancelled);
}

std::vector<CuttingGeometry::Face> pairedEdgeSideFaces(const PlanarBoundaryFaces& boundaries,
    const BRepBuilderAPI_Sewing& sewing, double tolerance, const std::function<bool()>& cancelled) {
    if (sewing.NbFreeEdges() == 0 || sewing.NbMultipleEdges() != 0) return {};
    const auto freeEdges = sewingFreeEdges(sewing);
    struct Support { gp_Pln plane; TopoDS_Compound edges; };
    std::vector<Support> supports;
    for (std::size_t i = 0; i < boundaries.confirmedCount; ++i) {
        const auto& face = boundaries.faces[i].shape;
        supports.push_back({BRepAdaptor_Surface(face).Plane(), edgesOf(face)});
    }
    // Sewing may split a longer edge at an observed wall. Only consider the
    // remaining free section and trace it back to a confirmed supporting face.
    std::vector<OpenEdge> openings;
    for (int i = 1; i <= sewing.NbFreeEdges(); ++i) {
        if (cancelled && cancelled()) return {};
        const auto edge = sewing.FreeEdge(i);
        if (BRep_Tool::Degenerated(edge)) continue;
        const BRepAdaptor_Curve curve(edge);
        const auto type = curve.GetType();
        if (type != GeomAbs_Line && type != GeomAbs_Circle) continue;
        const auto start = curve.Value(curve.FirstParameter());
        const auto end = curve.Value(curve.LastParameter());
        if (start.Distance(end) <= 4 * tolerance) continue;
        const auto middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
        const Support* owner = nullptr;
        for (const auto& support : supports) {
            if (support.plane.Distance(start) > tolerance || support.plane.Distance(end) > tolerance ||
                support.plane.Distance(middle) > tolerance || !edgesFollow(edge, support.edges, tolerance, cancelled)) continue;
            if (owner && !parallel(owner->plane.Axis().Direction(), support.plane.Axis().Direction())) {
                owner = nullptr;
                break;
            }
            owner = &support;
        }
        if (owner) openings.push_back({edge, owner->plane, start, end, type, perimeter(edge)});
    }

    const auto matchesEnds = [tolerance](const OpenEdge& source, const OpenEdge& target, const gp_Vec& sweep) {
        const auto start = source.start.Translated(sweep);
        const auto end = source.end.Translated(sweep);
        return (start.Distance(target.start) <= tolerance && end.Distance(target.end) <= tolerance) ||
            (start.Distance(target.end) <= tolerance && end.Distance(target.start) <= tolerance);
    };
    const auto anchored = [&](const gp_Pnt& point, const gp_Vec& sweep) {
        BRepBuilderAPI_MakeEdge connector(point, point.Translated(sweep));
        return connector.IsDone() && edgesFollow(connector.Edge(), freeEdges, tolerance, cancelled);
    };
    std::vector<std::vector<SectionMatch>> matches(openings.size());
    for (std::size_t i = 0; i < openings.size(); ++i) {
        if (cancelled && cancelled()) return {};
        const auto& source = openings[i];
        for (std::size_t j = i + 1; j < openings.size(); ++j) {
            const auto& target = openings[j];
            if (source.type != target.type || std::abs(source.length - target.length) > 4 * tolerance) continue;
            const auto sweep = sectionSweep(source.plane, target.plane, tolerance);
            if (!sweep || !matchesEnds(source, target, *sweep) ||
                !followsAfterSweep(source.shape, target.shape, *sweep, tolerance, cancelled)) continue;
            // Both connectors must already be exposed by neighboring faces.
            // This restricts the repair to a bounded gap in the observed shell.
            if (!anchored(source.start, *sweep) || !anchored(source.end, *sweep)) continue;
            matches[i].push_back({j, *sweep});
            matches[j].push_back({i, -*sweep});
        }
    }
    auto candidates = sweepUniquePairs(openings, matches, cancelled);
    std::vector<CuttingGeometry::Face> result;
    for (auto& candidate : candidates) {
        if (cancelled && cancelled()) return {};
        // A planar opening can be swept in either direction between its
        // opposite sides. Coincident repairs describe the same missing face.
        const auto duplicate = std::any_of(result.begin(), result.end(), [&](const auto& existing) {
            return candidate.kind == existing.kind &&
                edgesFollow(candidate.shape, edgesOf(existing.shape), tolerance, cancelled) &&
                edgesFollow(existing.shape, edgesOf(candidate.shape), tolerance, cancelled);
        });
        if (!duplicate) result.push_back(std::move(candidate));
    }
    return result;
}

TopoDS_Solid sewnSolid(const BRepBuilderAPI_Sewing& sewing) {
    const auto& shape = sewing.SewedShape();
    if (shape.IsNull() || sewing.NbFreeEdges() || sewing.NbMultipleEdges() || sewing.NbDeletedFaces()) return {};
    TopExp_Explorer shells(shape, TopAbs_SHELL);
    if (!shells.More()) return {};
    const auto shell = TopoDS::Shell(shells.Current());
    shells.Next();
    if (shells.More() || !BRep_Tool::IsClosed(shell)) return {};
    auto solid = BRepBuilderAPI_MakeSolid(shell).Solid();
    return BRepLib::OrientClosedSolid(solid) ? solid : TopoDS_Solid{};
}

std::vector<PatchId> matchPatches(const gp_Pln& plane, const std::unordered_set<PointId>& ids,
    const SurfaceAnalysisResult& analysis, const PointIndex& samples, double tolerance) {
    std::vector<PatchId> matches;
    for (const auto& patch : analysis.patches) {
        if (patch.surfaceId == 0 || patch.surfaceId > analysis.surfaces.size()) continue;
        const auto* model = std::get_if<PlaneEvidence>(&analysis.surfaces[patch.surfaceId - 1]);
        if (!model || std::abs(dot(vector(plane.Axis().Direction()), model->plane.normal)) < .995) continue;
        const auto overlap = std::count_if(patch.supportPointIds.begin(), patch.supportPointIds.end(), [&](PointId id) {
            return ids.count(id) && plane.Distance(point(samples.at(id)->position)) <= 4 * tolerance;
        });
        if (overlap >= 3 && std::size_t(overlap) >= (patch.supportPointIds.size() + 1) / 2) matches.push_back(patch.id);
    }
    return matches;
}

} // namespace

bool makePlanarBoundaryFaces(const std::vector<BrepPlanarBoundary>& boundaries, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples, const PointStore& observations, double tolerance, PlanarBoundaryFaces& output,
    std::string& error, const std::function<bool()>& cancelled) {
    std::unordered_set<PointId> sourceIds;
    for (const auto& p : observations.points()) sourceIds.insert(p.id);
    for (std::size_t i = 0; i < boundaries.size(); ++i) {
        const auto& boundary = boundaries[i];
        const auto prefix = "Confirmed planar boundary " + std::to_string(i + 1) + ": ";
        const std::unordered_set<PointId> ids(boundary.supportPointIds.begin(), boundary.supportPointIds.end());
        const auto current = std::count_if(ids.begin(), ids.end(), [&](PointId id) { return sourceIds.count(id) || samples.count(id); });
        if (boundary.regions.empty() || current < 3 || std::size_t(current) != ids.size()) {
            error = prefix + "its regions or source point identifiers are missing from the current point cloud";
            return false;
        }
        for (const auto& region : boundary.regions) {
            if (cancelled && cancelled()) return false;
            TopoDS_Face face;
            if (!modeling::buildPlanarSketchFace(region, face, error)) {
                error = prefix + error;
                return false;
            }
            const auto plane = BRepAdaptor_Surface(face).Plane();
            const auto patches = matchPatches(plane, ids, analysis, samples, tolerance);
            output.coveredPatches.insert(patches.begin(), patches.end());
            const auto patchId = patches.size() == 1 ? std::optional<PatchId>{patches.front()} : std::nullopt;
            output.faces.push_back({std::move(face), Kind::Plane, patchId});
        }
    }
    output.confirmedCount = output.faces.size();
    return true;
}

TopoDS_Solid sewPlanarBoundaryFaces(PlanarBoundaryFaces& boundaries, double tolerance, BrepInspectionAttempt& attempt,
    std::string& error, const std::function<bool()>& cancelled, BrepStepResult* step, bool inferSideWalls,
    bool retainSewnFaces) {
    BRepBuilderAPI_Sewing sewing(tolerance, true, true, true, false);
    const occ::handle<Message_ProgressIndicator> progress = step && cancelled
        ? new CancellationProgress(cancelled) : nullptr;
    const auto sew = [&] {
        sewing.Init(tolerance, true, true, true, false);
        for (const auto& face : boundaries.faces) sewing.Add(face.shape);
        sewing.Perform(Message_ProgressIndicator::Start(progress));
        return sewnSolid(sewing);
    };
    auto solid = sew();
    if (cancelled && cancelled()) return {};
    if (inferSideWalls && solid.IsNull()) {
        auto sides = pairedSideFaces(boundaries, sewing, tolerance, cancelled);
        if (cancelled && cancelled()) return {};
        if (!sides.empty()) {
            attempt.inferredSideFaceCount = sides.size();
            boundaries.faces.insert(boundaries.faces.end(), sides.begin(), sides.end());
            solid = sew();
        }
    }
    if (cancelled && cancelled()) return {};
    if (inferSideWalls && solid.IsNull()) {
        auto sides = pairedEdgeSideFaces(boundaries, sewing, tolerance, cancelled);
        if (cancelled && cancelled()) return {};
        if (!sides.empty()) {
            attempt.inferredEdgeSideFaceCount = sides.size();
            attempt.inferredSideFaceCount += sides.size();
            boundaries.faces.insert(boundaries.faces.end(), sides.begin(), sides.end());
            solid = sew();
        }
    }
    if (step) inspectSewing(sewing, boundaries, *step, cancelled);
    if (retainSewnFaces && !sewing.SewedShape().IsNull() &&
        sewing.NbMultipleEdges() == 0 && sewing.NbDeletedFaces() == 0) {
        for (auto& face : boundaries.faces) {
            if (cancelled && cancelled()) return {};
            if (!sewing.IsModified(face.shape)) continue;
            const auto& modified = sewing.Modified(face.shape);
            if (!modified.IsNull() && modified.ShapeType() == TopAbs_FACE)
                face.shape = TopoDS::Face(modified);
        }
    }
    if (!solid.IsNull() || step) return solid;
    for (int i = 1; i <= sewing.NbFreeEdges(); ++i) {
        if (cancelled && cancelled()) return {};
        const auto edge = sewing.FreeEdge(i);
        if (BRep_Tool::Degenerated(edge)) continue;
        const BRepAdaptor_Curve curve(edge);
        auto& samples = attempt.openContourEdges.emplace_back();
        const auto segments = curve.GetType() == GeomAbs_Line ? 1 : 16;
        for (int j = 0; j <= segments; ++j) {
            const auto t = curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * (double(j) / segments);
            samples.push_back(vector(curve.Value(t)));
        }
    }
    error = "Confirmed boundaries did not form one closed shell (" + std::to_string(sewing.NbFreeEdges()) +
        " free edges, " + std::to_string(sewing.NbMultipleEdges()) + " non-manifold edges)";
    return {};
}

bool preservesPlanarBoundaries(const TopoDS_Solid& solid, const PlanarBoundaryFaces& boundaries,
    double tolerance, std::string& error, const std::function<bool()>& cancelled) {
    struct PlanarFace { TopoDS_Face face; gp_Pln plane; double area; };
    std::vector<PlanarFace> faces;
    for (TopExp_Explorer it(solid, TopAbs_FACE); it.More(); it.Next()) {
        const auto face = TopoDS::Face(it.Current());
        const BRepAdaptor_Surface surface(face);
        if (surface.GetType() == GeomAbs_Plane) faces.push_back({face, surface.Plane(), area(face)});
    }
    for (std::size_t i = 0; i < boundaries.confirmedCount; ++i) {
        if (cancelled && cancelled()) return false;
        const auto& source = boundaries.faces[i].shape;
        const auto plane = BRepAdaptor_Surface(source).Plane();
        const auto sourceArea = area(source);
        const auto areaTolerance = std::max(tolerance * tolerance, tolerance * perimeter(source));
        double covered = 0, outputArea = 0;
        BRep_Builder builder;
        TopoDS_Compound matched;
        builder.MakeCompound(matched);
        NCollection_List<TopoDS_Shape> arguments;
        arguments.Append(source);
        for (const auto& target : faces) {
            if (!parallel(plane.Axis().Direction(), target.plane.Axis().Direction()) ||
                plane.Distance(target.plane.Location()) > tolerance) continue;
            NCollection_List<TopoDS_Shape> tools;
            tools.Append(target.face);
            BRepAlgoAPI_Common common;
            common.SetArguments(arguments);
            common.SetTools(tools);
            common.SetNonDestructive(true);
            common.SetFuzzyValue(tolerance);
            common.Build();
            if (!common.IsDone() || common.HasErrors() || common.Shape().IsNull()) continue;
            const auto overlap = area(common.Shape());
            if (overlap <= tolerance * tolerance) continue;
            covered += overlap;
            outputArea += target.area;
            builder.Add(matched, target.face);
        }
        if (std::abs(covered - sourceArea) > areaTolerance || outputArea - covered > areaTolerance ||
            !edgesFollow(source, edgesOf(matched), tolerance, cancelled)) {
            if (cancelled && cancelled()) return false;
            error = "Result changed the boundary of confirmed planar face " + std::to_string(i + 1);
            return false;
        }
    }
    return true;
}

} // namespace reconstruction::detail::closure
