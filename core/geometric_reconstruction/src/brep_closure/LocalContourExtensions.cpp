#include "ClosureInternal.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepTools.hxx>
#include <IntAna_QuadQuadGeo.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>

#include <set>

namespace reconstruction::detail::closure {
namespace {

struct Interval {
    double start, end;
    double length() const { return end - start; }
};

struct Support {
    const std::vector<PointSample>& points;
    KdTree tree;
    double spacing = 0;

    explicit Support(const std::vector<PointSample>& source) : points(source), tree(points) {
        std::vector<double> estimates;
        const auto count = std::min<std::size_t>(64, points.size());
        for (std::size_t i = 0; i < count; ++i) {
            const double value = spacingAt(i * points.size() / count);
            if (value > 0) estimates.push_back(value);
        }
        if (!estimates.empty()) {
            const auto middle = estimates.begin() + estimates.size() / 2;
            std::nth_element(estimates.begin(), middle, estimates.end());
            spacing = *middle;
        }
    }

    double spacingAt(std::size_t index) const {
        for (const auto& candidate : tree.nearest(index, 8)) {
            if (candidate.first > Precision::SquareConfusion()) return std::sqrt(candidate.first);
        }
        return 0;
    }

    double supportedSpacing(gp_Pnt location, const gp_Pln& plane, double tolerance) const {
        for (const auto& [distance2, index] : tree.nearest(vector(location), 8)) {
            if (plane.Distance(point(points[index].position)) > tolerance) continue;
            const double local = spacingAt(index);
            if (local <= 0) continue;
            const double effective = std::clamp(local, .5 * spacing, 2 * spacing);
            return distance2 <= 1.35 * 1.35 * effective * effective ? effective : 0;
        }
        return 0;
    }
};

struct PlanarFace {
    const CuttingGeometry::Face* face;
    const Support* support;
    gp_Pln plane;
    Bnd_Box box;
    std::vector<std::array<gp_Pnt, 2>> edges;
};

double parameter(const gp_Lin& line, const gp_Pnt& p) {
    return gp_Vec(line.Location(), p).Dot(gp_Vec(line.Direction()));
}

gp_Pnt at(const gp_Lin& line, double t) {
    return line.Location().Translated(gp_Vec(line.Direction()) * t);
}

struct Span {
    const PlanarFace* face;
    std::size_t edge;
    Interval range;
    gp_Pnt start, end;

    gp_Pnt onEdge(double t) const {
        return start.Translated(gp_Vec(start, end) * ((t - range.start) / range.length()));
    }
};

TopAbs_State faceState(const PlanarFace& face, gp_Pnt p) {
    return BRepClass_FaceClassifier(face.face->shape, p, Precision::Confusion()).State();
}

bool extendsOutward(const Span& span, const gp_Lin& line, double t, double reach) {
    const auto edge = span.onEdge(t);
    const auto end = at(line, t);
    const gp_Vec extension(edge, end);
    const double length = extension.Magnitude();
    if (length <= Precision::Confusion()) return true;
    if (length > reach || faceState(*span.face, end) == TopAbs_IN) return false;
    return faceState(*span.face, edge.Translated(extension * .25)) == TopAbs_OUT;
}

std::vector<Span> nearbyEdges(const PlanarFace& face, const gp_Lin& line, double reach) {
    std::vector<Span> result;
    for (std::size_t i = 0; i < face.edges.size(); ++i) {
        auto [a, b] = face.edges[i];
        const gp_Vec tangent(a, b);
        if (std::abs(tangent.Dot(gp_Vec(line.Direction()))) < .985 * tangent.Magnitude()) continue;
        if (std::min(line.Distance(a), line.Distance(b)) > reach) continue;
        double start = parameter(line, a), end = parameter(line, b);
        if (start > end) {
            std::swap(start, end);
            std::swap(a, b);
        }
        if (end - start <= Precision::Confusion()) continue;
        result.push_back({&face, i, {start, end}, a, b});
    }
    return result;
}

std::vector<Interval> interiorSpans(const PlanarFace& face, const gp_Lin& line, Interval range,
                                   const std::function<bool()>& cancelled) {
    NCollection_List<TopoDS_Shape> arguments, tools;
    arguments.Append(BRepBuilderAPI_MakeEdge(at(line, range.start), at(line, range.end)).Edge());
    tools.Append(face.face->shape);
    BRepAlgoAPI_Common common;
    common.SetArguments(arguments);
    common.SetTools(tools);
    common.SetNonDestructive(true);
    const occ::handle<Message_ProgressIndicator> progress = cancelled ? new CancellationProgress(cancelled) : nullptr;
    common.Build(Message_ProgressIndicator::Start(progress));
    std::vector<Interval> intervals;
    if (common.HasErrors() || common.Shape().IsNull()) return intervals;
    for (TopExp_Explorer it(common.Shape(), TopAbs_EDGE); it.More(); it.Next()) {
        const BRepAdaptor_Curve curve(TopoDS::Edge(it.Current()));
        const double a = parameter(line, curve.Value(curve.FirstParameter()));
        const double b = parameter(line, curve.Value(curve.LastParameter()));
        const Interval inside{std::max(std::min(a, b), range.start), std::min(std::max(a, b), range.end)};
        if (inside.length() > Precision::Confusion() &&
            faceState(face, at(line, (inside.start + inside.end) / 2)) == TopAbs_IN)
            intervals.push_back(inside);
    }
    return intervals;
}

struct Proposal {
    gp_Lin line;
    Interval range;
    Span first;
    std::optional<Span> second;
    const PlanarFace* target;
    double pad;
};

bool bothSupported(const Proposal& proposal, double t, double tolerance, double maximumExtension) {
    const auto location = at(proposal.line, t);
    const auto& a = *proposal.first.face;
    const auto& b = *proposal.target;
    const double first = a.support->supportedSpacing(location, a.plane, tolerance);
    const double second = b.support->supportedSpacing(location, b.plane, tolerance);
    if (first <= 0 || second <= 0) return false;
    const double reachA = std::min(maximumExtension, 1.25 * first);
    const double reachB = std::min(maximumExtension, 1.25 * second);
    return extendsOutward(proposal.first, proposal.line, t, reachA) &&
        (!proposal.second || extendsOutward(*proposal.second, proposal.line, t, reachB));
}

double extensionWidth(const Span& span, const gp_Lin& line, Interval range) {
    return std::max(span.onEdge(range.start).Distance(at(line, range.start)),
                    span.onEdge(range.end).Distance(at(line, range.end)));
}

TopoDS_Face extensionFace(const Span& span, const gp_Lin& line, Interval range, double pad) {
    const auto a = span.onEdge(range.start), b = span.onEdge(range.end);
    const auto c = at(line, range.end), d = at(line, range.start);
    const auto outward = gp_Vec(a, d) + gp_Vec(b, c);
    if (outward.Magnitude() <= Precision::Confusion()) return {};
    const auto overlap = outward.Normalized() * pad;
    BRepBuilderAPI_MakePolygon polygon;
    // A triangular extension is possible when one original vertex already lies on the contact line.
    for (const auto& vertex : {a, b, c.Translated(overlap), d.Translated(overlap)}) polygon.Add(vertex);
    polygon.Close();
    if (!polygon.IsDone()) return {};
    BRepBuilderAPI_MakeFace face(span.face->plane, polygon.Wire(), true);
    return face.IsDone() ? face.Face() : TopoDS_Face{};
}

bool overlapsOnEdge(const Span& a, const Proposal& x, const Span& b, const Proposal& y) {
    if (a.face != b.face || a.edge != b.edge) return false;
    const auto origin = a.face->edges[a.edge][0];
    const gp_Vec axis(origin, a.face->edges[a.edge][1]);
    const auto onEdge = [&](const Span& edge, Interval limits) {
        const double left = gp_Vec(origin, edge.onEdge(limits.start)).Dot(axis);
        const double right = gp_Vec(origin, edge.onEdge(limits.end)).Dot(axis);
        return Interval{std::min(left, right), std::max(left, right)};
    };
    const auto u = onEdge(a, x.range), v = onEdge(b, y.range);
    return std::min(u.end, v.end) - std::max(u.start, v.start) > Precision::Confusion() * axis.Magnitude();
}

} // namespace

LocalContourExtensions extendLocalContours(const CuttingGeometry& geometry, const LocalContourSupport& support,
    const std::vector<std::array<PatchId, 2>>& relatedPatches, double tolerance, double fuzzy,
    double maximumExtension, const std::function<bool()>& cancelled) {
    LocalContourExtensions result;
    std::unordered_map<PatchId, Support> indexed;
    std::vector<PlanarFace> faces;
    for (const auto& face : geometry.faces) {
        if (cancelled && cancelled()) return {};
        if (face.kind != BrepCuttingFace::Kind::Plane || !face.patchId) continue;
        const auto input = support.find(*face.patchId);
        if (input == support.end() || !input->second || input->second->size() < 3) continue;
        auto& index = indexed.try_emplace(*face.patchId, *input->second).first->second;
        if (index.spacing <= Precision::Confusion()) continue;
        PlanarFace planar{&face, &index, BRepAdaptor_Surface(face.shape).Plane()};
        BRepBndLib::AddOptimal(face.shape, planar.box, false, false);
        planar.box.Enlarge(std::min(maximumExtension, 2 * index.spacing));
        for (TopExp_Explorer it(BRepTools::OuterWire(face.shape), TopAbs_EDGE); it.More(); it.Next()) {
            const BRepAdaptor_Curve edge(TopoDS::Edge(it.Current()));
            if (edge.GetType() == GeomAbs_Line)
                planar.edges.push_back({edge.Value(edge.FirstParameter()), edge.Value(edge.LastParameter())});
        }
        faces.push_back(std::move(planar));
    }

    std::set<std::array<PatchId, 2>> related;
    for (auto pair : relatedPatches) {
        std::sort(pair.begin(), pair.end());
        related.insert(pair);
    }
    std::vector<std::array<std::size_t, 2>> pairs;
    for (std::size_t i = 0; i < faces.size(); ++i) for (std::size_t j = 0; j < i; ++j) {
        if (cancelled && cancelled()) return {};
        if (faces[i].face->patchId != faces[j].face->patchId && !faces[i].box.IsOut(faces[j].box))
            pairs.push_back({j, i});
    }
    std::stable_partition(pairs.begin(), pairs.end(), [&](const auto& pair) {
        auto a = *faces[pair[0]].face->patchId, b = *faces[pair[1]].face->patchId;
        if (a > b) std::swap(a, b);
        return related.count({a, b}) > 0;
    });

    std::vector<Proposal> proposals;
    const auto checkSupport = [&](Proposal proposal) {
        if (proposal.range.length() <= Precision::Confusion()) return;
        if (extensionWidth(proposal.first, proposal.line, proposal.range) <= Precision::Confusion() &&
            (!proposal.second || extensionWidth(*proposal.second, proposal.line, proposal.range) <= Precision::Confusion())) return;
        const double spacing = std::min(proposal.first.face->support->spacing, proposal.target->support->spacing);
        const auto count = static_cast<int>(std::clamp(std::ceil(proposal.range.length() / spacing), 2., 256.));
        const double step = proposal.range.length() / count;
        int start = -1;
        bool supported = false;
        for (int i = 0; i <= count; ++i) {
            if (cancelled && cancelled()) return;
            if (i < count && bothSupported(proposal, proposal.range.start + (i + .5) * step, tolerance, maximumExtension)) {
                if (start < 0) start = i;
            } else if (start >= 0) {
                if (i - start >= 2 && (i - start) * step >= .75 * spacing) {
                    auto run = proposal;
                    run.range = {proposal.range.start + start * step, proposal.range.start + i * step};
                    if (!bothSupported(run, run.range.start, tolerance, maximumExtension)) run.range.start += .5 * step;
                    if (!bothSupported(run, run.range.end, tolerance, maximumExtension)) run.range.end -= .5 * step;
                    if (run.range.length() >= .75 * spacing) {
                        proposals.push_back(std::move(run));
                        supported = true;
                    }
                }
                start = -1;
            }
        }
        if (!supported) ++result.unsupported;
    };

    for (const auto& pair : pairs) {
        if (cancelled && cancelled()) return {};
        const auto& a = faces[pair[0]];
        const auto& b = faces[pair[1]];
        try {
            constexpr double minimumPlaneAngle = .0872664626;
            IntAna_QuadQuadGeo intersection(a.plane, b.plane, minimumPlaneAngle, Precision::Confusion());
            if (!intersection.IsDone() || intersection.TypeInter() != IntAna_Line) continue;
            const auto line = intersection.Line(1);
            const auto first = nearbyEdges(a, line, std::min(maximumExtension, 2 * a.support->spacing));
            const auto second = nearbyEdges(b, line, std::min(maximumExtension, 2 * b.support->spacing));
            const double pad = std::min(.1 * std::min(a.support->spacing, b.support->spacing),
                std::max(10 * Precision::Confusion(), 2 * fuzzy));
            for (const auto& x : first) for (const auto& y : second) {
                const Interval range{std::max(x.range.start, y.range.start), std::min(x.range.end, y.range.end)};
                checkSupport({line, range, x, y, &b, pad});
            }
            for (const auto& x : first)
                if (extensionWidth(x, line, x.range) > Precision::Confusion())
                    for (const auto& range : interiorSpans(b, line, x.range, cancelled))
                        checkSupport({line, range, x, {}, &b, pad});
            for (const auto& y : second)
                if (extensionWidth(y, line, y.range) > Precision::Confusion())
                    for (const auto& range : interiorSpans(a, line, y.range, cancelled))
                        checkSupport({line, range, y, {}, &a, pad});
        } catch (const Standard_Failure&) {
            // Other finite-face pairs can still be evaluated when OCCT rejects this intersection.
            ++result.unsupported;
        }
    }

    for (const auto& proposal : proposals) {
        if (cancelled && cancelled()) return {};
        const bool ambiguous = std::any_of(proposals.begin(), proposals.end(), [&](const auto& other) {
            if (&other == &proposal) return false;
            if (overlapsOnEdge(proposal.first, proposal, other.first, other)) return true;
            if (proposal.second && overlapsOnEdge(*proposal.second, proposal, other.first, other)) return true;
            if (!other.second) return false;
            return overlapsOnEdge(proposal.first, proposal, *other.second, other) ||
                (proposal.second && overlapsOnEdge(*proposal.second, proposal, *other.second, other));
        });
        if (ambiguous) {
            ++result.ambiguous;
            continue;
        }
        const double a = extensionWidth(proposal.first, proposal.line, proposal.range);
        const double b = proposal.second ? extensionWidth(*proposal.second, proposal.line, proposal.range) : 0;
        try {
            TopoDS_Face first, second;
            const auto padFor = [&](double width) { return std::max(0., std::min(proposal.pad, maximumExtension - width)); };
            if (a > Precision::Confusion()) first = extensionFace(proposal.first, proposal.line, proposal.range, padFor(a));
            if (b > Precision::Confusion()) second = extensionFace(*proposal.second, proposal.line, proposal.range, padFor(b));
            if ((a > Precision::Confusion() && first.IsNull()) || (b > Precision::Confusion() && second.IsNull())) {
                ++result.unsupported;
                continue;
            }
            const auto add = [&](const PlanarFace& input, const TopoDS_Face& shape) {
                if (shape.IsNull()) return;
                auto face = *input.face;
                face.shape = shape;
                face.contourShape.Nullify();
                face.localContourExtension = true;
                result.faces.push_back(std::move(face));
            };
            add(*proposal.first.face, first);
            if (proposal.second) add(*proposal.second->face, second);
            result.contacts.push_back({proposal.second ? BrepLocalContact::Kind::EdgeToEdge : BrepLocalContact::Kind::EdgeToFace,
                {*proposal.first.face->face->patchId, *proposal.target->face->patchId},
                {vector(at(proposal.line, proposal.range.start)), vector(at(proposal.line, proposal.range.end))}, {a, b}});
        } catch (const Standard_Failure&) {
            ++result.unsupported;
        }
    }
    return result;
}
} // namespace reconstruction::detail::closure
