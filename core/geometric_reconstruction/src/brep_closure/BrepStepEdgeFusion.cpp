#include "ClosureInternal.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <IntAna_QuadQuadGeo.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>

namespace reconstruction::detail::closure {
namespace {

constexpr double seamPrecision = 1e-6;

struct Outline {
    gp_Pln plane;
    Bnd_Box box;
    std::vector<TopoDS_Wire> holes;
    std::vector<TopoDS_Edge> edges;
    std::vector<gp_Pnt> original;
    std::vector<gp_Pnt> current;
    std::vector<bool> straight;
    std::vector<std::optional<gp_Lin>> joins;

    std::size_t after(std::size_t i) const { return (i + 1) % edges.size(); }
    std::size_t before(std::size_t i) const { return (i + edges.size() - 1) % edges.size(); }
};

std::optional<Outline> readOutline(const TopoDS_Face& face, double tolerance) {
    const auto outer = BRepTools::OuterWire(face);
    if (outer.IsNull()) return {};
    Outline outline;
    outline.plane = BRepAdaptor_Surface(face).Plane();
    BRepBndLib::AddOptimal(face, outline.box, false, false);
    outline.box.Enlarge(tolerance);
    for (BRepTools_WireExplorer wire(outer, face); wire.More(); wire.Next()) {
        if (wire.CurrentVertex().IsNull() || BRep_Tool::Degenerated(wire.Current())) return {};
        outline.edges.push_back(wire.Current());
        outline.original.push_back(BRep_Tool::Pnt(wire.CurrentVertex()));
        outline.straight.push_back(BRepAdaptor_Curve(wire.Current()).GetType() == GeomAbs_Line);
    }
    std::size_t edgeCount = 0;
    for (TopExp_Explorer edges(outer, TopAbs_EDGE); edges.More(); edges.Next()) ++edgeCount;
    if (edgeCount != outline.edges.size() || edgeCount < 2) return {};
    for (TopExp_Explorer wires(face, TopAbs_WIRE); wires.More(); wires.Next())
        if (!wires.Current().IsSame(outer)) outline.holes.push_back(TopoDS::Wire(wires.Current()));
    outline.current = outline.original;
    outline.joins.resize(outline.edges.size());
    return outline;
}

double position(const gp_Lin& line, const gp_Pnt& p) {
    return gp_Vec(line.Location(), p).Dot(gp_Vec(line.Direction()));
}

gp_Pnt onLine(const gp_Lin& line, double t) {
    return line.Location().Translated(gp_Vec(line.Direction()) * t);
}

std::optional<gp_Pnt> joinedVertex(const Outline& outline, std::size_t i, double tolerance) {
    const auto& old = outline.original[i];
    const auto& incoming = outline.joins[outline.before(i)];
    const auto& outgoing = outline.joins[i];
    if (!incoming && !outgoing) return old;
    const auto& line = incoming ? *incoming : *outgoing;
    auto vertex = onLine(line, position(line, old));
    if (incoming && outgoing) {
        const gp_Vec u(incoming->Direction()), v(outgoing->Direction());
        const auto axis = u.Crossed(v);
        if (axis.SquareMagnitude() > 1e-12) {
            const gp_Vec shift(incoming->Location(), outgoing->Location());
            vertex = onLine(*incoming, shift.Crossed(v).Dot(axis) / axis.SquareMagnitude());
        }
        if (outgoing->Distance(vertex) > seamPrecision) return {};
    }
    const double move = old.Distance(vertex);
    if (move > tolerance) return {};
    // A curved neighbor retains its original curve and endpoints.
    if (!outline.straight[outline.before(i)] || !outline.straight[i])
        return move <= Precision::Confusion() ? std::optional<gp_Pnt>{old} : std::nullopt;
    return vertex;
}

std::optional<TopoDS_Face> rebuildOutline(Outline& outline, double tolerance) {
    for (std::size_t i = 0; i < outline.edges.size(); ++i) {
        const auto vertex = joinedVertex(outline, i, tolerance);
        if (!vertex) return {};
        outline.current[i] = *vertex;
    }
    BRepBuilderAPI_MakeWire wire;
    for (std::size_t i = 0; i < outline.edges.size(); ++i) {
        const auto j = outline.after(i);
        if (outline.straight[i]) {
            BRepBuilderAPI_MakeEdge edge(outline.current[i], outline.current[j]);
            if (!edge.IsDone()) return {};
            wire.Add(edge.Edge());
        } else {
            wire.Add(TopoDS::Edge(BRepBuilderAPI_Copy(outline.edges[i], false, false).Shape()));
        }
        if (!wire.IsDone()) return {};
    }
    BRepBuilderAPI_MakeFace face(outline.plane, wire.Wire(), true);
    if (!face.IsDone()) return {};
    for (const auto& hole : outline.holes)
        face.Add(TopoDS::Wire(BRepBuilderAPI_Copy(hole, false, false).Shape()));
    if (!face.IsDone() || !BRepCheck_Analyzer(face.Face()).IsValid()) return {};
    return face.Face();
}

struct Match {
    std::size_t first, a, second, b;
    gp_Lin line;
};

struct EdgeSpan {
    std::size_t index;
    double start, end, distance;
};

std::vector<EdgeSpan> nearbySpans(const Outline& outline, const gp_Lin& line, double tolerance) {
    std::vector<EdgeSpan> result;
    for (std::size_t i = 0; i < outline.edges.size(); ++i) {
        if (!outline.straight[i]) continue;
        const auto& a = outline.original[i];
        const auto& b = outline.original[outline.after(i)];
        const double gap = std::max(line.Distance(a), line.Distance(b));
        const gp_Vec direction(a, b);
        if (gap > tolerance || direction.Magnitude() <= seamPrecision ||
            std::abs(direction.Dot(gp_Vec(line.Direction()))) < .985 * direction.Magnitude()) continue;
        const double start = position(line, a), end = position(line, b);
        result.push_back({i, std::min(start, end), std::max(start, end), gap});
    }
    return result;
}

std::array<double, 2> overlap(const Outline& a, const Outline& b, const Match& match) {
    const auto a0 = position(match.line, a.current[match.a]);
    const auto a1 = position(match.line, a.current[a.after(match.a)]);
    const auto b0 = position(match.line, b.current[match.b]);
    const auto b1 = position(match.line, b.current[b.after(match.b)]);
    return {std::max(std::min(a0, a1), std::min(b0, b1)), std::min(std::max(a0, a1), std::max(b0, b1))};
}

} // namespace

std::vector<StepEdgeFusion> fuseStepEdges(CuttingGeometry& geometry, double tolerance,
    const std::function<bool()>& cancelled) {
    std::vector<StepEdgeFusion> result;
    if (geometry.faces.size() < 2) return result;
    std::vector<std::optional<Outline>> outlines;
    std::vector<std::vector<unsigned>> choices;
    for (const auto& face : geometry.faces) {
        if (cancelled && cancelled()) return {};
        outlines.push_back(readOutline(face.shape, tolerance));
        choices.emplace_back(outlines.back() ? outlines.back()->edges.size() : 0, 0);
    }

    std::vector<Match> matches;
    constexpr double minimumPlaneAngle = .0872664626;
    for (std::size_t j = 1; j < outlines.size(); ++j) {
        if (!outlines[j]) continue;
        for (std::size_t i = 0; i < j; ++i) {
            if (cancelled && cancelled()) return {};
            if (!outlines[i] || outlines[i]->box.IsOut(outlines[j]->box) ||
                geometry.faces[i].patchId == geometry.faces[j].patchId) continue;
            const IntAna_QuadQuadGeo intersection(outlines[i]->plane, outlines[j]->plane, minimumPlaneAngle, seamPrecision);
            if (!intersection.IsDone() || intersection.TypeInter() != IntAna_Line) continue;
            const auto line = intersection.Line(1);
            const auto firstEdges = nearbySpans(*outlines[i], line, tolerance);
            const auto secondEdges = nearbySpans(*outlines[j], line, tolerance);
            for (const auto& a : firstEdges) for (const auto& b : secondEdges) {
                const double common = std::min(a.end, b.end) - std::max(a.start, b.start);
                const double gap = std::max(a.distance, b.distance);
                if (common < std::max({.65 * std::min(a.end - a.start, b.end - b.start), 2 * gap, seamPrecision}))
                    continue;
                // Even an exact match counts when deciding whether a third face makes the join ambiguous.
                ++choices[i][a.index];
                ++choices[j][b.index];
                if (gap > seamPrecision) matches.push_back({i, a.index, j, b.index, line});
            }
        }
    }

    std::vector<Match> applied;
    for (const auto& match : matches) {
        if (cancelled && cancelled()) return {};
        if (choices[match.first][match.a] != 1 || choices[match.second][match.b] != 1) continue;
        auto a = *outlines[match.first], b = *outlines[match.second];
        a.joins[match.a] = match.line;
        b.joins[match.b] = match.line;
        try {
            const auto first = rebuildOutline(a, tolerance), second = rebuildOutline(b, tolerance);
            if (!first || !second) continue;
            const auto common = overlap(a, b, match);
            if (common[1] - common[0] <= seamPrecision) continue;
            geometry.faces[match.first].shape = *first;
            geometry.faces[match.second].shape = *second;
            outlines[match.first] = std::move(a);
            outlines[match.second] = std::move(b);
            applied.push_back(match);
        } catch (const Standard_Failure&) {
            // Keep both original faces if OCCT rejects the tentative join.
        }
    }

    for (const auto& match : applied) {
        const auto& a = *outlines[match.first];
        const auto& b = *outlines[match.second];
        const auto common = overlap(a, b, match);
        std::array<PatchId, 2> sources{*geometry.faces[match.first].patchId, *geometry.faces[match.second].patchId};
        std::sort(sources.begin(), sources.end());
        const auto adjustment = [&](const Outline& outline, std::size_t i) {
            const auto j = outline.after(i);
            return std::max(outline.current[i].Distance(outline.original[i]), outline.current[j].Distance(outline.original[j]));
        };
        result.push_back({sources, match.line, common[0], common[1],
            std::max(adjustment(a, match.a), adjustment(b, match.b))});
    }
    return result;
}

} // namespace reconstruction::detail::closure
