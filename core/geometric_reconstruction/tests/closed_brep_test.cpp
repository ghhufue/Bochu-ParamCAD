#include "reconstruction/brep_closure/ClosedBrepReconstructor.h"
#include "reconstruction/brep_closure/BrepStepInspection.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <gp_Pnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace {
using namespace reconstruction;
using modeling::Vec3;
constexpr double pi = 3.141592653589793;

struct Fixture {
    std::vector<PointSample> samples;
    SurfaceAnalysisResult analysis;
    PointId nextId = 1;
    void add(Vec3 p, Vec3 n, std::vector<PointId>& ids, bool oriented) {
        const auto id = nextId++;
        samples.push_back({id, p, n, 1, {}, oriented});
        ids.push_back(id);
    }
    void patch(PrimitiveEvidence evidence) {
        auto& p = analysis.patches.emplace_back();
        p.id = p.surfaceId = analysis.surfaces.size() + 1;
        std::visit([&](auto& s) { s.id = p.id; p.supportPointIds = s.supportPointIds; }, evidence);
        analysis.surfaces.push_back(std::move(evidence));
    }
    template<class Sample>
    void plane(Vec3 n, double offset, Sample sample, bool oriented = true) {
        PlaneEvidence p;
        p.plane = {n, offset};
        for (int i = 0; i <= 28; ++i)
            for (int j = 0; j <= 28; ++j)
                if (const auto position = sample(i / 28., j / 28.)) add(*position, n, p.supportPointIds, oriented);
        patch(std::move(p));
    }
};

void require(bool value, const std::string& error) {
    if (!value) throw std::runtime_error(error);
}

ClosedBrepResult run(Fixture fixture, const BrepClosureOptions& options = {},
                     const PointStore* originalObservations = nullptr) {
    const PointStore points(std::move(fixture.samples));
    fixture.analysis.pointFingerprint = pointStoreFingerprint(points);
    fixture.analysis.unit = points.unit();
    fixture.analysis.options.detection.plane.distanceThreshold = .12;
    ClosedBrepResult result;
    std::string error;
    if (!reconstructClosedBrep(points, fixture.analysis, options, result, error, originalObservations)) {
        for (const auto& diagnostic : result.diagnostics) std::cerr << diagnostic << '\n';
        throw std::runtime_error(error);
    }
    require(result.quality.isValidTopology && result.quality.freeEdgeCount == 0, "Closed topology required");
    const auto& attempt = *result.attempts.at(result.preferredAttempt - 1);
    require(attempt.contourSewing || (result.quality.subSolidCount > 1 && result.quality.insideSolidCount > 0),
        "Expected a sewn shell or a classified partition");
    return result;
}

Fixture block(double innerFloor, bool oriented = true, bool freeform = false, bool stepped = false,
              bool unobservedTopCenter = false) {
    Fixture f;
    const auto top = [&](double x, double y) {
        return freeform ? 8. + .018 * (x - 10) * (x - 10) + .009 * (y - 8) * (y - 8) : 8.;
    };
    for (const double x : {0., 20.})
        f.plane({x == 0 ? -1. : 1., 0, 0}, -x, [&](double u, double v) {
            return std::optional<Vec3>{{x, 16 * u, top(x, 16 * u) * v}};
        }, oriented);
    for (const double y : {0., 16.})
        f.plane({0, y == 0 ? -1. : 1., 0}, -y, [&](double u, double v) {
            return std::optional<Vec3>{{20 * u, y, top(20 * u, y) * v}};
        }, oriented);
    for (const double z : {0., 8.}) {
        if (z == 8 && freeform) continue;
        f.plane({0, 0, z == 0 ? -1. : 1.}, -z, [&](double u, double v) -> std::optional<Vec3> {
            if (unobservedTopCenter && z == 8 && u > .15 && u < .85 && v > .15 && v < .85) return {};
            const Vec3 p{20 * u, 16 * v, z};
            const double radius = stepped && z == 8 ? 4.5 : 3.;
            if (innerFloor >= 0 && (z == 8 || innerFloor == 0) && std::hypot(p.x - 10, p.y - 8) < radius)
                return {};
            return p;
        }, oriented);
    }
    if (freeform) {
        for (int i = 0; i <= 30; ++i)
            for (int j = 0; j <= 27; ++j) {
                const double x = 20. * i / 30, y = 16. * j / 27;
                const auto dx = -.036 * (x - 10), dy = -.018 * (y - 8);
                const auto length = std::sqrt(1 + dx * dx + dy * dy);
                f.add({x, y, top(x, y)}, {dx / length, dy / length, 1 / length}, f.analysis.unassignedPointIds, oriented);
            }
    }
    if (innerFloor < 0) return f;
    const auto wall = [&](double bottom, double topZ, double radius) {
        CylinderEvidence wall;
        wall.cylinder = {{10, 8, 0}, {0, 0, 1}, radius};
        for (int i = 0; i < 64; ++i)
            for (int j = 0; j <= 20; ++j) {
                const double u = 2 * pi * i / 64, z = bottom + (topZ - bottom) * j / 20;
                f.add({10 + radius * std::cos(u), 8 + radius * std::sin(u), z},
                      {-std::cos(u), -std::sin(u), 0}, wall.supportPointIds, oriented);
            }
        f.patch(std::move(wall));
    };
    wall(innerFloor, stepped ? 5. : 8., 3.);
    if (stepped) {
        wall(5., 8., 4.5);
        f.plane({0, 0, 1}, -5., [&](double u, double v) {
            const double r = 3 + u * 1.5;
            return std::optional<Vec3>{{10 + r * std::cos(2 * pi * v), 8 + r * std::sin(2 * pi * v), 5}};
        }, oriented);
        f.analysis.relations.push_back({7, 8, SurfaceRelationKind::Coaxial, 0, 1, true});
    }
    if (innerFloor > 0)
        f.plane({0, 0, 1}, -innerFloor, [&](double u, double v) {
            return std::optional<Vec3>{{10 + 3 * u * std::cos(2 * pi * v),
                                       8 + 3 * u * std::sin(2 * pi * v), innerFloor}};
        }, oriented);
    return f;
}

Fixture obliqueHole(double angle) {
    auto f = block(-1);
    const double sine = std::sin(angle), cosine = std::cos(angle);
    const Vec3 axis{sine, 0, cosine};
    constexpr double radius = 2.8;
    const auto offset = [&](Vec3 p) { return (p.x - 9) * cosine - p.z * sine; };
    std::unordered_set<PointId> excluded;
    for (const auto& p : f.samples)
        if ((p.position.z == 0 || p.position.z == 8) &&
            std::hypot(offset(p.position), p.position.y - 8) < radius) excluded.insert(p.id);
    f.samples.erase(std::remove_if(f.samples.begin(), f.samples.end(),
        [&](const auto& p) { return excluded.count(p.id) != 0; }), f.samples.end());
    const auto remove = [&](auto& ids) {
        ids.erase(std::remove_if(ids.begin(), ids.end(), [&](auto id) { return excluded.count(id) != 0; }), ids.end());
    };
    for (auto& patch : f.analysis.patches) remove(patch.supportPointIds);
    for (auto& surface : f.analysis.surfaces) remove(std::get<PlaneEvidence>(surface).supportPointIds);
    CylinderEvidence wall;
    wall.cylinder = {{9, 8, 0}, axis, radius};
    for (int i = 0; i < 64; ++i)
        for (int j = 0; j <= 24; ++j) {
            const double theta = 2 * pi * i / 64, z = 8. * j / 24;
            const double u = std::cos(theta), v = std::sin(theta);
            const double height = (z + radius * sine * u) / cosine;
            f.add({9 + height * sine + radius * cosine * u, 8 + radius * v, z},
                  {-cosine * u, -v, sine * u}, wall.supportPointIds, true);
        }
    f.patch(std::move(wall));
    return f;
}

void compareVolume(const ClosedBrepResult& result, double expected, double relativeTolerance) {
    const auto volume = result.quality.volumeMm3;
    require(std::abs(expected - volume) <= expected * relativeTolerance,
        "Volume expected " + std::to_string(expected) + " but measured " + std::to_string(volume));
}

using XY = std::array<double, 2>;

modeling::SketchFeatureParams planarSketch(modeling::Plane3d plane, const std::vector<XY>& polygon) {
    modeling::SketchFeatureParams sketch;
    sketch.plane = plane;
    sketch.keepCoincidentEndpoints = true;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto [ax, ay] = polygon[i];
        const auto [bx, by] = polygon[(i + 1) % polygon.size()];
        sketch.entities.push_back({i + 1, modeling::Line2D{ax, ay, bx, by}});
    }
    return sketch;
}

void polygonPatch(Fixture& fixture, BrepClosureOptions& options, gp_Ax3 frame, const std::vector<XY>& polygon) {
    const auto origin = frame.Location();
    const auto n = frame.Direction();
    const auto x = frame.XDirection();
    const auto y = frame.YDirection();
    const auto minX = std::min_element(polygon.begin(), polygon.end(), [](XY a, XY b) { return a[0] < b[0]; })->at(0);
    const auto maxX = std::max_element(polygon.begin(), polygon.end(), [](XY a, XY b) { return a[0] < b[0]; })->at(0);
    const auto minY = std::min_element(polygon.begin(), polygon.end(), [](XY a, XY b) { return a[1] < b[1]; })->at(1);
    const auto maxY = std::max_element(polygon.begin(), polygon.end(), [](XY a, XY b) { return a[1] < b[1]; })->at(1);
    fixture.plane({n.X(), n.Y(), n.Z()}, -gp_Vec(gp::Origin(), origin).Dot(gp_Vec(n)),
        [&](double u, double v) -> std::optional<Vec3> {
            const auto a = minX + (maxX - minX) * (.001 + .998 * u);
            const auto b = minY + (maxY - minY) * (.001 + .998 * v);
            bool inside = false;
            for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
                const auto [ax, ay] = polygon[j];
                const auto [bx, by] = polygon[i];
                if ((ay > b) != (by > b) && a < ax + (b - ay) * (bx - ax) / (by - ay)) inside = !inside;
            }
            if (!inside) return {};
            const auto p = origin.Translated(gp_Vec(x) * a + gp_Vec(y) * b);
            return Vec3{p.X(), p.Y(), p.Z()};
        }, false);
    const modeling::Plane3d plane{{origin.X(), origin.Y(), origin.Z()}, {n.X(), n.Y(), n.Z()}, {x.X(), x.Y(), x.Z()}};
    options.planarBoundaries.push_back({{planarSketch(plane, polygon)}, fixture.analysis.patches.back().supportPointIds});
}

Fixture contourPrism(const std::vector<XY>& section, double depth, BrepClosureOptions& options) {
    Fixture fixture;
    for (const auto z : {0., depth})
        polygonPatch(fixture, options, gp_Ax3(gp_Pnt(0, 0, z), gp::DZ(), gp::DX()), section);
    for (std::size_t i = 0; i < section.size(); ++i) {
        const auto [ax, ay] = section[i];
        const auto [bx, by] = section[(i + 1) % section.size()];
        const auto width = std::hypot(bx - ax, by - ay);
        const gp_Dir x(bx - ax, by - ay, 0);
        polygonPatch(fixture, options, gp_Ax3(gp_Pnt(ax, ay, 0), x.Crossed(gp::DZ()), x),
            {{0, 0}, {width, 0}, {width, depth}, {0, depth}});
    }
    return fixture;
}

template<class Inside>
void setRecessOpening(Fixture& fixture, BrepClosureOptions& options, modeling::SketchFeatureParams hole, Inside inside) {
    std::unordered_set<PointId> removed;
    for (const auto& sample : fixture.samples) {
        const auto& p = sample.position;
        if (p.z == 8 && inside(p)) removed.insert(sample.id);
    }
    fixture.samples.erase(std::remove_if(fixture.samples.begin(), fixture.samples.end(),
        [&](const auto& p) { return removed.count(p.id); }), fixture.samples.end());
    const auto keepObserved = [&](auto& ids) {
        ids.erase(std::remove_if(ids.begin(), ids.end(), [&](PointId id) { return removed.count(id); }), ids.end());
    };
    keepObserved(fixture.analysis.patches[1].supportPointIds);
    keepObserved(std::get<PlaneEvidence>(fixture.analysis.surfaces[1]).supportPointIds);
    auto& top = options.planarBoundaries[1];
    keepObserved(top.supportPointIds);
    auto& entities = top.regions.front().entities;
    for (auto& entity : hole.entities) {
        entity.id += entities.size();
    }
    entities.insert(entities.end(), hole.entities.begin(), hole.entities.end());
}

Fixture recessedSlot(BrepClosureOptions& options, std::size_t missingSides) {
    auto fixture = contourPrism({{0, 0}, {20, 0}, {20, 16}, {0, 16}}, 8, options);
    const std::vector<XY> rim{{6, 5}, {14, 5}, {14, 11}, {6, 11}};
    setRecessOpening(fixture, options, planarSketch(modeling::Plane3d{{0, 0, 8}}, rim), [](Vec3 p) {
        return p.x > 6 && p.x < 14 && p.y > 5 && p.y < 11;
    });
    polygonPatch(fixture, options, gp_Ax3(gp_Pnt(0, 0, 3), gp::DZ(), gp::DX()), rim);
    for (std::size_t i = missingSides; i < rim.size(); ++i) {
        const auto [ax, ay] = rim[i];
        const auto [bx, by] = rim[(i + 1) % rim.size()];
        const auto width = std::hypot(bx - ax, by - ay);
        const gp_Dir x(bx - ax, by - ay, 0);
        polygonPatch(fixture, options, gp_Ax3(gp_Pnt(ax, ay, 3), x.Crossed(gp::DZ()), x),
            {{0, 0}, {width, 0}, {width, 5}, {0, 5}});
    }
    return fixture;
}

Fixture recessedSemicircle(BrepClosureOptions& options) {
    auto fixture = contourPrism({{0, 0}, {20, 0}, {20, 16}, {0, 16}}, 8, options);
    const auto profile = [](double z) {
        auto sketch = planarSketch(modeling::Plane3d{{0, 0, z}}, {});
        sketch.entities = {{1, modeling::Line2D{10, 5, 10, 11}},
                           {2, modeling::Arc2D{{10, 11}, {13, 8}, {10, 5}}}};
        return sketch;
    };
    setRecessOpening(fixture, options, profile(8), [](Vec3 p) {
        return p.x > 10 && std::hypot(p.x - 10, p.y - 8) < 3;
    });
    std::vector<XY> floor;
    for (int i = 0; i <= 32; ++i) {
        const auto angle = -.5 * pi + pi * i / 32;
        floor.push_back({10 + 3 * std::cos(angle), 8 + 3 * std::sin(angle)});
    }
    polygonPatch(fixture, options, gp_Ax3(gp_Pnt(0, 0, 3), gp::DZ(), gp::DX()), floor);
    options.planarBoundaries.back().regions.front() = profile(3);
    polygonPatch(fixture, options, gp_Ax3(gp_Pnt(10, 5, 3), gp::DX(), gp::DY()),
        {{0, 0}, {6, 0}, {6, 5}, {0, 5}});
    return fixture;
}

void verifyPairedContourEdges() {
    BrepClosureOptions confirmed;
    const auto fixture = recessedSlot(confirmed, 1);
    const auto slot = run(fixture, confirmed);
    const auto& sewn = *slot.attempts.at(slot.preferredAttempt - 1);
    require(slot.preferredAttempt == 1 && sewn.contourSewing && sewn.inferredSideFaceCount == 1 &&
        sewn.inferredEdgeSideFaceCount == 1 && sewn.openContourEdges.empty(),
        "An unmatched slot wall is completed by its open rim and floor edges");
    compareVolume(slot, 2560 - 8 * 6 * 5, 1e-7);
    require(BRepClass3d_SolidClassifier(slot.solid, gp_Pnt(10, 6, 6), 1e-6).State() == TopAbs_OUT &&
        BRepClass3d_SolidClassifier(slot.solid, gp_Pnt(10, 4, 6), 1e-6).State() == TopAbs_IN,
        "The inferred wall preserves the slot and its adjacent material");

    BrepClosureOptions rounded;
    const auto roundedSlot = run(recessedSemicircle(rounded), rounded);
    compareVolume(roundedSlot, 2560 - .5 * pi * 9 * 5, 1e-7);
    require(roundedSlot.preferredAttempt == 1 && roundedSlot.attempts.front()->inferredEdgeSideFaceCount == 1,
        "A partially open circular rim closes with one analytic cylindrical side face");
    bool cylindrical = false;
    for (TopExp_Explorer it(roundedSlot.solid, TopAbs_FACE); it.More(); it.Next())
        cylindrical |= BRepAdaptor_Surface(TopoDS::Face(it.Current())).GetType() == GeomAbs_Cylinder;
    require(cylindrical, "Sweeping the paired circular arcs retains an analytic cylinder");

    BrepClosureOptions unsupported;
    auto open = recessedSlot(unsupported, 2);
    const PointStore points(std::move(open.samples));
    open.analysis.pointFingerprint = pointStoreFingerprint(points);
    open.analysis.unit = points.unit();
    open.analysis.options.detection.plane.distanceThreshold = .12;
    ClosedBrepResult result;
    std::string error;
    reconstructClosedBrep(points, open.analysis, unsupported, result, error);
    require(!result.attempts.empty() && result.attempts.front()->inferredEdgeSideFaceCount == 0 &&
        !result.attempts.front()->openContourEdges.empty(),
        "Matching slot edges without both neighboring side boundaries do not trigger local sweeping");
}

void verifyConfirmedContours() {
    BrepClosureOptions notch;
    const auto notched = run(contourPrism({{0, 0}, {20, 0}, {20, 8}, {10, 8}, {10, 16}, {0, 16}}, 8, notch), notch);
    compareVolume(notched, 1920, 1e-7);
    require(notched.attempts.front()->contourSewing && notched.preferredAttempt == 1 &&
        notched.attempts.front()->inferredSideFaceCount == 0 && notched.quality.subSolidCount == 0,
        "Complete contours close by sewing the bounded faces directly");
    require(BRepClass3d_SolidClassifier(notched.solid, gp_Pnt(15, 12, 4), 1e-6).State() == TopAbs_OUT,
        "The confirmed concavity stays outside the solid");

    BrepClosureOptions separated;
    auto bridge = contourPrism({{0, 0}, {20, 0}, {20, 8}, {14, 8}, {14, 3}, {6, 3}, {6, 8}, {0, 8}}, 16, separated);
    auto& first = separated.planarBoundaries[4];
    auto& second = separated.planarBoundaries[8];
    first.regions.push_back(second.regions.front());
    first.supportPointIds.insert(first.supportPointIds.end(), second.supportPointIds.begin(), second.supportPointIds.end());
    separated.planarBoundaries.erase(separated.planarBoundaries.begin() + 8);
    const auto bridged = run(std::move(bridge), separated);
    compareVolume(bridged, (20 * 8 - 8 * 5) * 16, 1e-7);
    std::size_t topFaces = 0;
    for (TopExp_Explorer it(bridged.solid, TopAbs_FACE); it.More(); it.Next()) {
        const auto plane = BRepAdaptor_Surface(TopoDS::Face(it.Current())).Plane();
        topFaces += plane.Axis().Direction().IsParallel(gp::DY(), 1e-6) && std::abs(plane.Location().Y() - 8) < 1e-6;
    }
    require(topFaces == 2 && bridged.attempts.front()->contourFaceCount == 10 && bridged.preferredAttempt == 1,
        "A shared plane retains two disjoint confirmed faces across the notch");

    const auto cap = [](double z, bool hole, bool semicircles = false) {
        auto sketch = planarSketch(modeling::Plane3d{{0, 0, z}}, {{0, 0}, {20, 0}, {20, 16}, {0, 16}});
        if (hole && semicircles) {
            sketch.entities.push_back({5, modeling::Arc2D{{13, 8}, {10, 11}, {7, 8}}});
            sketch.entities.push_back({6, modeling::Arc2D{{7, 8}, {10, 5}, {13, 8}}});
        } else if (hole) {
            sketch.entities.push_back({5, modeling::Circle2D{10, 8, 3}});
        }
        return sketch;
    };
    for (const double floor : {0., 3.}) {
        const auto fixture = block(floor);
        BrepClosureOptions drilled;
        drilled.planarBoundaries.push_back({{cap(0, floor == 0, floor == 0)}, fixture.analysis.patches.at(4).supportPointIds});
        drilled.planarBoundaries.push_back({{cap(8, true, floor == 0)}, fixture.analysis.patches.at(5).supportPointIds});
        if (floor) {
            auto base = planarSketch(modeling::Plane3d{{0, 0, floor}}, {});
            base.entities.push_back({1, modeling::Circle2D{10, 8, 3}});
            drilled.planarBoundaries.push_back({{base}, fixture.analysis.patches.back().supportPointIds});
        }
        const auto result = run(fixture, drilled);
        compareVolume(result, 2560 - 9 * pi * (8 - floor), 1e-7);
        const auto& attempt = *result.attempts.front();
        require(result.preferredAttempt == 1 && attempt.inferredSideFaceCount == (floor ? 5 : 6),
            "Matched outer rings and hole or floor supply finite sidewalls");
        require(BRepClass3d_SolidClassifier(result.solid, gp_Pnt(10, 8, 6), 1e-6).State() == TopAbs_OUT &&
            BRepClass3d_SolidClassifier(result.solid, gp_Pnt(10, 8, 1), 1e-6).State() == (floor ? TopAbs_IN : TopAbs_OUT),
            "Paired rims determine through-hole versus blind-hole depth");
        bool analyticRim = false;
        for (TopExp_Explorer it(result.solid, TopAbs_EDGE); it.More(); it.Next()) {
            const BRepAdaptor_Curve curve(TopoDS::Edge(it.Current()));
            if (curve.GetType() == GeomAbs_Circle)
                analyticRim |= std::abs(curve.LastParameter() - curve.FirstParameter() - (floor ? 2 * pi : pi)) < 1e-6;
        }
        require(analyticRim, "Sewn hole rims retain exact circles or arcs as supplied");
    }

    const auto fullBox = block(-1);
    BrepClosureOptions oneFace;
    oneFace.planarBoundaries.push_back({{cap(8, false)}, fullBox.analysis.patches.at(5).supportPointIds});
    const auto completed = run(fullBox, oneFace);
    compareVolume(completed, 2560, 1e-7);
    require(completed.preferredAttempt > 1 && completed.attempts.front()->contourSewing &&
        completed.attempts.at(completed.preferredAttempt - 1)->contourFaceCount == 1,
        "Observed faces complete a partial contour shell through the partition while keeping the supplied bounds");

    auto fixture = block(-1, true, false, false, true);
    BrepClosureOptions opening;
    opening.planarBoundaries.push_back({{cap(8, true)}, fixture.analysis.patches.at(5).supportPointIds});
    const PointStore points(std::move(fixture.samples));
    fixture.analysis.pointFingerprint = pointStoreFingerprint(points);
    fixture.analysis.unit = points.unit();
    fixture.analysis.options.detection.plane.distanceThreshold = .12;
    ClosedBrepResult failure;
    std::string error;
    require(!reconstructClosedBrep(points, fixture.analysis, opening, failure, error) && failure.solid.IsNull() &&
        !failure.attempts.front()->openContourEdges.empty() && failure.attempts.front()->inferredSideFaceCount == 0,
        "A single confirmed opening retains free-edge evidence without inventing a hole depth");
}

void verifyBrepStepEdgeFusion() {
    const auto horizontal = planarSketch(modeling::Plane3d{{0, 0, 0}}, {{0, .06}, {10, .06}, {10, 5}, {0, 5}});
    const auto vertical = planarSketch(modeling::Plane3d{{0, 0, 0}, {0, -1, 0}, {1, 0, 0}},
        {{0, .06}, {10, .06}, {10, 5}, {0, 5}});
    const auto bottom = prepareBrepStepBoundary(1, {{horizontal}, {}});
    const auto wall = prepareBrepStepBoundary(2, {{vertical}, {}});
    const std::array<double, 6> bounds{0, 10, -5, 5, -5, 5};
    const auto fusedEdge = [](const BrepStepResult& result) {
        return std::find_if(result.edges.begin(), result.edges.end(), [](const auto& edge) {
            return edge.kind == BrepStepEdge::Kind::Fused;
        });
    };
    BrepStepIntersectionCache cache;
    const auto inspect = [&](bool enabled) {
        return inspectBrepStep({&bottom, &wall}, bounds, .08, BrepStepMode::Confirmed, {}, &cache, enabled);
    };
    const auto open = inspect(false);
    const auto joined = inspect(true);
    require(open.partition.cells.size() == 1 && fusedEdge(open) == open.edges.end(),
        "Separated near-neighbor edges leave the envelope unsplit before fusion");
    require(joined.partition.error.empty() && joined.partition.cells.size() == 2 &&
        joined.openShells == 1 && joined.contourFaces.size() == 2, "The fused finite faces actually split the envelope");
    const auto edge = fusedEdge(joined);
    require(edge != joined.edges.end() && edge->sources == std::vector<PatchId>{1, 2} &&
        std::abs(edge->lengthMm - 10.) < 1e-6 && edge->maxAdjustmentMm &&
        std::abs(*edge->maxAdjustmentMm - .06) < 1e-6, "The gold edge identifies both source faces and the movement");
    require(!joined.contourFaces.front().shape.IsSame(bottom.faces.front()),
        "Inspection renders the rebuilt face at the shared seam");
    const auto rolledBack = inspect(false);
    require(rolledBack.partition.cells.size() == 1 && fusedEdge(rolledBack) == rolledBack.edges.end() &&
        rolledBack.contourFaces.front().shape.IsSame(bottom.faces.front()),
        "Switching off fusion restores the input shapes and their original partition");

    auto perforated = horizontal;
    perforated.entities.push_back({5, modeling::Circle2D{5, 2.5, .7}});
    const auto opening = prepareBrepStepBoundary(1, {{perforated}, {}});
    const auto withOpening = inspectBrepStep({&opening, &wall}, bounds, .08, BrepStepMode::Confirmed);
    require(fusedEdge(withOpening) != withOpening.edges.end() && withOpening.partition.cells.size() == 1,
        "An inner opening remains open when an outer edge fuses");
    std::size_t wires = 0;
    for (TopExp_Explorer wire(withOpening.contourFaces.front().shape, TopAbs_WIRE); wire.More(); wire.Next()) ++wires;
    require(wires == 2, "The rebuilt contour preserves the exact hole wire");

    const auto distant = prepareBrepStepBoundary(2, {{planarSketch(
        modeling::Plane3d{{0, 0, 0}, {0, -1, 0}, {1, 0, 0}},
        {{0, .2}, {10, .2}, {10, 5}, {0, 5}})}, {}});
    const auto withoutJoin = inspectBrepStep({&bottom, &distant}, bounds, .08, BrepStepMode::Confirmed);
    require(fusedEdge(withoutJoin) == withoutJoin.edges.end() && withoutJoin.partition.cells.size() == 1,
        "Edges beyond the join tolerance are not pulled together");

    auto rounded = horizontal;
    rounded.entities = {{1, modeling::Line2D{0, 0, 10, 0}},
        {2, modeling::Arc2D{{10, 0}, {5, 5}, {0, 0}}}};
    const auto withArc = prepareBrepStepBoundary(1, {{rounded}, {}});
    const auto roundedJoin = inspectBrepStep({&withArc, &wall}, bounds, .08, BrepStepMode::Confirmed);
    require(fusedEdge(roundedJoin) != roundedJoin.edges.end(), "A straight edge can join a line next to a fixed arc");
    bool retainedArc = false;
    for (TopExp_Explorer curves(roundedJoin.contourFaces.front().shape, TopAbs_EDGE); curves.More(); curves.Next())
        retainedArc |= BRepAdaptor_Curve(TopoDS::Edge(curves.Current())).GetType() == GeomAbs_Circle;
    require(retainedArc, "Joining along the straight edge preserves the analytic arc");
}

void verifyBrepSteps() {
    BrepClosureOptions options;
    contourPrism({{0, 0}, {20, 0}, {20, 12}, {16, 12}, {16, 16}, {0, 16}}, 8, options);
    std::vector<BrepStepBoundary> prepared;
    for (const auto& boundary : options.planarBoundaries)
        prepared.push_back(prepareBrepStepBoundary(prepared.size() + 1, boundary));
    const std::array<double, 6> envelope{-3, 23, -3, 19, -3, 11};
    std::vector<const BrepStepBoundary*> inputs;
    BrepStepIntersectionCache intersections;
    const auto inspect = [&] {
        return inspectBrepStep(inputs, envelope, .08, BrepStepMode::Confirmed, {}, &intersections);
    };
    const auto hasEdge = [](const BrepStepResult& result, BrepStepEdge::Kind kind, std::size_t owners) {
        return std::any_of(result.edges.begin(), result.edges.end(), [&](const auto& edge) {
            return edge.kind == kind && edge.sources.size() == owners && edge.lengthMm > 0;
        });
    };
    const auto empty = inspect();
    require(empty.partition.cells.size() == 1 && empty.edges.empty(), "Step zero displays only the envelope");
    inputs.push_back(&prepared[1]);
    const auto top = inspect();
    require(top.partition.error.empty() && top.partition.cells.size() == 1 &&
        top.openShells == 1 && hasEdge(top, BrepStepEdge::Kind::Free, 1),
        "A finite lone contour retains its free edges without splitting space");
    require(std::any_of(top.splitFaces.begin(), top.splitFaces.end(), [](const auto& face) {
        return face.cells.size() < 2 && face.sources == std::vector<PatchId>{2} && face.areaMm2 > 0;
    }), "A face that did not split space retains its geometry and origin");
    const auto expanded = inspectBrepStep(inputs, envelope, .08, BrepStepMode::ExpandedPlanes);
    require(expanded.openShells == top.openShells && expanded.edges.size() == top.edges.size() &&
        expanded.splitFaces.size() == 1 && expanded.splitFaces.front().areaMm2 > top.splitFaces.front().areaMm2,
        "The expansion comparison changes the cutting area while preserving the contour edge view");
    inputs.push_back(&prepared.front());
    const auto proposed = inspectBrepStep(inputs, envelope, .08, BrepStepMode::InferredSideWalls);
    require(inspect().openShells == 2 && proposed.closedShells == 1 &&
        proposed.partition.inferredSideFaceCount == 6 && proposed.partition.cells.size() == 2,
        "Inferred walls are available as an explicit comparison of two open caps");
    inputs.pop_back();
    for (std::size_t i = 2; i < prepared.size(); ++i) inputs.push_back(&prepared[i]);
    const auto open = inspect();
    require(open.closedShells == 0 && open.openShells == 1 && open.partition.cells.size() == 1 &&
        hasEdge(open, BrepStepEdge::Kind::Shared, 2) && hasEdge(open, BrepStepEdge::Kind::Free, 1),
        "With the bottom missing, joined side walls and the open boundary coexist");
    inputs.push_back(&prepared.front());
    const auto closed = inspect();
    require(closed.partition.error.empty() && closed.closedShells == 1 && closed.openShells == 0 &&
        closed.partition.cells.size() == 2 && hasEdge(closed, BrepStepEdge::Kind::Shared, 2) &&
        !hasEdge(closed, BrepStepEdge::Kind::Free, 1),
        "Adding the missing bottom closes a shell and splits the envelope in two");
    require(std::any_of(closed.splitFaces.begin(), closed.splitFaces.end(), [](const auto& face) {
        return face.cells.size() == 2 && face.sources == std::vector<PatchId>{1};
    }), "The added shared face traces back to the bottom");
    inputs.pop_back();
    const auto intersectionCount = intersections.size();
    const auto replayed = inspect();
    require(replayed.partition.cells.size() == 1 && replayed.edges.size() == open.edges.size() &&
        intersectionCount > 0 && intersections.size() == intersectionCount,
        "Stepping back replays the same open partition and reuses finite intersections");
}

void verifyLocalContourExtensions() {
    const auto horizontal = [](double start) {
        return planarSketch(modeling::Plane3d{{0, 0, 0}}, {{0, start}, {10, start}, {10, 5}, {0, 5}});
    };
    const auto vertical = [](double start) {
        return planarSketch(modeling::Plane3d{{0, 0, 0}, {0, -1, 0}, {1, 0, 0}},
            {{0, start}, {10, start}, {10, 5}, {0, 5}});
    };
    const auto support = [](bool upright, double start, double spacing = .5, double end = 10.) {
        auto samples = std::make_shared<std::vector<PointSample>>();
        for (double x = 0; x <= end + 1e-8; x += spacing) for (double v = start; v <= 5; v += spacing) {
            const Vec3 p = upright ? Vec3{x, 0, v} : Vec3{x, v, 0};
            samples->push_back({samples->size() + 1, p});
        }
        return samples;
    };
    const std::array<double, 6> bounds{0, 10, -5, 5, -5, 5};
    const auto inspect = [&](const BrepStepBoundary& a, const BrepStepBoundary& b, BrepStepMode mode) {
        return inspectBrepStep({&a, &b}, bounds, .08, mode);
    };
    const auto cuttingLength = [](const BrepStepResult& result) {
        double length = 0;
        for (const auto& edge : result.edges)
            if (edge.kind == BrepStepEdge::Kind::CuttingIntersection && edge.sources == std::vector<PatchId>{1, 2})
                length += edge.lengthMm;
        return length;
    };
    auto plate = prepareBrepStepBoundary(1, {{horizontal(.35)}, {}});
    plate.support = support(false, .35);
    auto wall = prepareBrepStepBoundary(2, {{vertical(.35)}, {}});
    wall.support = support(true, .35);
    const auto baseline = inspect(plate, wall, BrepStepMode::Confirmed);
    const auto joined = inspect(plate, wall, BrepStepMode::LocallyExtendedContours);
    require(baseline.partition.cells.size() == 1 && joined.partition.error.empty() &&
        joined.partition.cells.size() == 2 && joined.partition.localContacts.size() == 1 &&
        joined.partition.localContacts.front().kind == BrepLocalContact::Kind::EdgeToEdge &&
        std::any_of(joined.splitFaces.begin(), joined.splitFaces.end(), [](const auto& face) {
            return face.localContourExtension && face.cells.size() == 2;
        }) && cuttingLength(baseline) == 0 && std::abs(cuttingLength(joined) - 10.) < 1e-6,
        "An observed corner beyond sewing tolerance is split by local extensions without modifying the original outlines");
    const auto rectangular = inspect(plate, wall, BrepStepMode::ExpandedPlanes);
    require(rectangular.partition.localContacts.empty() && cuttingLength(rectangular) >= 10. - 1e-6,
        "The rectangular cutters reveal an intersection absent from the original contours");

    auto separated = prepareBrepStepBoundary(2, {{vertical(.85)}, {}});
    separated.support = support(true, .85);
    const auto gap = inspect(plate, separated, BrepStepMode::LocallyExtendedContours);
    require(gap.partition.localContacts.empty() && gap.partition.unsupportedLocalContacts > 0 &&
        gap.partition.cells.size() == 1 && cuttingLength(gap) == 0,
        "A visible gap beyond the local sampling reach stays open without a cutting intersection");

    auto denseWall = wall;
    denseWall.support = support(true, .35, .2);
    auto densePlate = plate;
    densePlate.support = support(false, .35, .2);
    const auto denseGap = inspect(densePlate, denseWall, BrepStepMode::LocallyExtendedContours);
    require(denseGap.partition.localContacts.empty() && denseGap.partition.cells.size() == 1,
        "The same gap stays open when the observations are more densely sampled");

    auto partialWall = wall;
    partialWall.support = support(true, .35, .5, 4.);
    const auto partial = inspect(plate, partialWall, BrepStepMode::LocallyExtendedContours);
    require(partial.partition.localContacts.size() == 1 && partial.partition.cells.size() == 1 &&
        partial.partition.localContacts.front().segmentMm[1].x < 5 && cuttingLength(partial) > 0 && cuttingLength(partial) < 5,
        "A partial contact is visible even when it cannot form two Cells");

    auto base = prepareBrepStepBoundary(1, {{horizontal(-5)}, {}});
    base.support = support(false, -5);
    const auto tee = inspect(base, wall, BrepStepMode::LocallyExtendedContours);
    require(tee.partition.cells.size() == 3 && tee.partition.localContacts.size() == 1 &&
        tee.partition.localContacts.front().kind == BrepLocalContact::Kind::EdgeToFace &&
        tee.partition.localContacts.front().patches == std::array<PatchId, 2>{2, 1} &&
        tee.partition.localContacts.front().extensionMm[1] == 0 && std::abs(cuttingLength(tee) - 10.) < 1e-6,
        "A wall edge can terminate inside a base face without extending the base");

    auto perforated = horizontal(-5);
    perforated.entities.push_back({5, modeling::Circle2D{5, 0, 1}});
    auto holed = prepareBrepStepBoundary(1, {{perforated}, {}});
    holed.support = base.support;
    const auto withHole = inspect(holed, wall, BrepStepMode::LocallyExtendedContours);
    require(withHole.partition.cells.size() == 1 && withHole.partition.localContacts.size() == 2 &&
        std::none_of(withHole.partition.localContacts.begin(), withHole.partition.localContacts.end(), [](const auto& contact) {
            const auto [a, b] = contact.segmentMm;
            return std::min(a.x, b.x) < 5 && std::max(a.x, b.x) > 5;
        }), "Exact clipping of contact intervals preserves the hole in the target face");
}

void verifyObservedContourCutters() {
    BrepClosureOptions unusedConfirmed, options;
    options.collectInspection = true;
    options.automaticPlanarSewing = false;
    // Give the original rectangular cutters room to enclose an extra corner cell.
    options.planeMarginFraction = .35;
    auto baselineOptions = options;
    baselineOptions.useObservedContourCutters = false;
    const auto fixture = contourPrism({{0, 0}, {20, 0}, {20, 12}, {16, 12}, {16, 16}, {0, 16}}, 8,
                                      unusedConfirmed);
    const auto baseline = run(fixture, baselineOptions);
    const auto trimmed = run(fixture, options);
    const auto& partition = *trimmed.attempts.at(trimmed.preferredAttempt - 1);
    require(std::any_of(partition.cuttingFaceEvidence.begin(), partition.cuttingFaceEvidence.end(), [](const auto& face) {
        return face.trimmedToObservedContour && face.sharedFaceCount > 0;
    }), "Automatically fitted notch contours generate shared cell faces");
    compareVolume(trimmed, 2432, 1e-7);
    require(trimmed.quality.subSolidCount < baseline.quality.subSolidCount,
        "The bounded notch cutters avoid cutting an extra cell in the empty corner");
    require(BRepClass3d_SolidClassifier(trimmed.solid, gp_Pnt(19, 15, 4), 1e-6).State() == TopAbs_OUT,
        "The notch remains empty");

    BrepClosureOptions gapContours;
    auto gap = contourPrism({{0, 0}, {20, 0}, {20, 16}, {0, 16}}, 8, gapContours);
    setRecessOpening(gap, gapContours, {}, [](Vec3 p) { return p.x > 16 && p.y > 12; });
    const auto filled = run(gap, options);
    compareVolume(filled, 2560, 1e-7);
    require(std::none_of(filled.attempts.begin(), filled.attempts.end(), [](const auto& attempt) {
        return std::any_of(attempt->cuttingFaceEvidence.begin(), attempt->cuttingFaceEvidence.end(),
            [](const auto& face) { return face.trimmedToObservedContour; });
    }), "A similar gap without supported side walls does not become a notch cutter");

    auto open = fixture;
    open.analysis.patches.erase(open.analysis.patches.begin());
    const PointStore points(std::move(open.samples));
    open.analysis.pointFingerprint = pointStoreFingerprint(points);
    open.analysis.unit = points.unit();
    open.analysis.options.detection.plane.distanceThreshold = .12;
    ClosedBrepResult unfinished;
    std::string error;
    require(!reconstructClosedBrep(points, open.analysis, options, unfinished, error),
        "Localized cutters cannot close the prism with no bottom surface");
    const auto hasTrimmedCutter = [](const auto& attempt) {
        return std::any_of(attempt->cuttingFaceEvidence.begin(), attempt->cuttingFaceEvidence.end(),
            [](const auto& face) { return face.trimmedToObservedContour; });
    };
    require(unfinished.attempts.size() >= 2 && hasTrimmedCutter(unfinished.attempts.front()) &&
        !hasTrimmedCutter(unfinished.attempts[1]) && !unfinished.attempts.front()->error.empty(),
        "A failed contour partition retries the original planar cutters");

    options.separateRegularHoles = false;
    const auto drilled = run(block(0), options);
    compareVolume(drilled, 2560 - 72 * pi, 1e-6);
    const auto& holePartition = *drilled.attempts.at(drilled.preferredAttempt - 1);
    bool usedHoleRing = false;
    for (std::size_t i = 0; i < holePartition.cuttingFaceEvidence.size(); ++i) {
        const auto& face = holePartition.cuttingFaceEvidence[i];
        if (!face.trimmedToObservedContour || !face.sharedFaceCount) continue;
        TopExp_Explorer wires(holePartition.cuttingFaces[i], TopAbs_WIRE);
        if (wires.More()) wires.Next();
        usedHoleRing |= wires.More();
    }
    require(usedHoleRing, "An observed round rim and matching cylindrical wall trim a partition cap");
}

void regularizeMoreThanTwelveSurfaces() {
    Fixture fixture;
    for (int i = 0; i < 18; ++i) {
        const double inclination = i % 2 ? .003 : -.002;
        fixture.plane({0, std::sin(inclination), std::cos(inclination)}, -i, [&](double u, double v) {
            return std::optional<Vec3>{{3 * u, 3 * v, (i - 3 * v * std::sin(inclination)) / std::cos(inclination)}};
        });
        if (i) fixture.analysis.relations.push_back({PatchId(i), PatchId(i + 1), SurfaceRelationKind::Parallel, 0, .9, true});
    }
    const PointStore points(std::move(fixture.samples));
    fixture.analysis.pointFingerprint = pointStoreFingerprint(points);
    fixture.analysis.unit = points.unit();
    RelationOptimizationReport report;
    std::string error;
    const bool ok = regularizeBrepRelations(points, fixture.analysis, report, error);
    require(ok, error);
    require(report.accepted.size() == 17 && report.rejected.empty(), "Expected all 18 surfaces to regularize");
}

void verifyInspection() {
    BrepClosureOptions options;
    options.collectInspection = true;
    options.automaticPlanarSewing = false;
    const auto result = run(block(-1), options);
    require(result.inspection != nullptr, "Requested inspection snapshot is present");
    const auto& attempt = *result.attempts.at(result.preferredAttempt - 1);
    const auto labelCount = [&](BrepInspectionCell::Label label) {
        return std::count_if(attempt.cells.begin(), attempt.cells.end(),
                             [label](const auto& cell) { return cell.label == label && !cell.solid.IsNull(); });
    };
    require(attempt.stage == BrepInspectionAttempt::Stage::Validated && attempt.error.empty() &&
        attempt.number > 0 && attempt.fuzzyToleranceMm > 0 && attempt.cuttingFaces.size() == 6,
        "Successful inspection includes the cutting faces and attempt metadata");
    const auto inside = labelCount(BrepInspectionCell::Label::Inside);
    const auto outside = labelCount(BrepInspectionCell::Label::Outside);
    const auto anchors = labelCount(BrepInspectionCell::Label::ExteriorAnchor);
    require(attempt.cells.size() == result.quality.subSolidCount &&
        static_cast<std::size_t>(inside) == result.quality.insideSolidCount && anchors > 0 &&
        static_cast<std::size_t>(inside + outside + anchors) == attempt.cells.size(),
        "Inspection labels match the selected solid and exterior envelope");
    require(attempt.exteriorAnchorCount == static_cast<std::size_t>(anchors) &&
        attempt.cellComponentCount == 1 && attempt.insideComponentCount == 1 &&
        attempt.cuttingFaceEvidence.size() == attempt.cuttingFaces.size() &&
        std::all_of(attempt.cuttingFaceEvidence.begin(), attempt.cuttingFaceEvidence.end(), [](const auto& cutter) {
            return cutter.patchId && cutter.sharedFaceCount > 0;
        }), "Each observed block face is traced to the partition");
    require(std::any_of(attempt.sharedFaces.begin(), attempt.sharedFaces.end(), [](const auto& face) {
        return face.support && *face.support > .9 && face.observedWall && !face.cuttingFaces.empty();
    }), "Inspection records shared-wall support with cutter provenance");
    require(std::any_of(attempt.cells.begin(), attempt.cells.end(), [](const auto& cell) {
        return cell.label == BrepInspectionCell::Label::Inside && cell.observedWallCrossings == 1 &&
            cell.normalVote && cell.normalVoteSampleCount > 0 && cell.insideEvidence > 0;
    }), "Inspection records the evidence for an inside cell");
    require(attempt.holeTools.empty() && attempt.solidBeforeHoleCuts.IsNull(),
        "Inspection has no hole cut geometry for an undrilled block");

    const auto stepped = run(block(2, true, false, true), options);
    const auto& drilledAttempt = *stepped.attempts.at(stepped.preferredAttempt - 1);
    require(stepped.quality.regularHoleToolCount == 2 && drilledAttempt.holeTools.size() == 2 &&
        !drilledAttempt.holeTools[0].IsNull() && !drilledAttempt.holeTools[1].IsNull() &&
        !drilledAttempt.solidBeforeHoleCuts.IsNull(), "Inspection retains the two coaxial stepped hole tools and their base");
    const gp_Pnt holeAxis(10, 8, 6);
    BRepClass3d_SolidClassifier before(drilledAttempt.solidBeforeHoleCuts, holeAxis, 1e-6);
    BRepClass3d_SolidClassifier after(stepped.solid, holeAxis, 1e-6);
    require(before.State() == TopAbs_IN && after.State() == TopAbs_OUT,
        "Hole location changes from solid material to a void after the cut");
    compareVolume(stepped, 2560 - (9 + 4.5 * 4.5) * 3 * pi, 1e-6);

    const auto perforated = run(block(0), options);
    const auto& perforatedAttempt = *perforated.attempts.at(perforated.preferredAttempt - 1);
    require(std::any_of(perforatedAttempt.sharedFaces.begin(), perforatedAttempt.sharedFaces.end(),
        [](const auto& face) {
            return face.pointSupport && face.pointSupportInsideContour && face.support && face.observedWall &&
                *face.pointSupport - *face.pointSupportInsideContour > .01 &&
                *face.pointSupport > *face.support && *face.support > *face.pointSupportInsideContour;
        }), "A perforated planar face discounts near-point support outside the fitted contour");
    compareVolume(perforated, 2560 - 72 * pi, 1e-6);

    auto open = block(-1);
    open.analysis.surfaces.resize(1);
    open.analysis.patches.resize(1);
    const PointStore points(std::move(open.samples));
    open.analysis.pointFingerprint = pointStoreFingerprint(points);
    open.analysis.unit = points.unit();
    open.analysis.options.detection.plane.distanceThreshold = .12;
    ClosedBrepResult failed;
    std::string error;
    require(!reconstructClosedBrep(points, open.analysis, options, failed, error) &&
        failed.solid.IsNull() && failed.inspection && failed.attempts.size() == 3 && failed.preferredAttempt == 3 &&
        std::all_of(failed.attempts.begin(), failed.attempts.end(), [](const auto& attempt) {
            return attempt->cuttingFaces.size() == 1 && !attempt->error.empty();
        }), "Failed closure retains the evidence and geometry for every attempt");
}

void verifyAutomaticContourSewing() {
    BrepClosureOptions options;
    options.collectInspection = true;
    auto near = block(-1);
    for (const auto id : near.analysis.patches.front().supportPointIds) {
        auto& point = near.samples.at(id - 1).position;
        point.z = .05 + point.z * (8. - .05) / 8.;
    }
    const auto closed = run(std::move(near), options);
    require(closed.preferredAttempt == 1, "Automatic sewing closes the block before partitioning");
    const auto& sewn = *closed.attempts.front();
    require(sewn.contourSewing && sewn.contourFaceCount == 0 && sewn.automaticPlanarFaceCount == 6 &&
        sewn.sewnContourEdgeCount == 12 && sewn.fusedContourEdges.size() == 1 && sewn.openContourEdges.empty(),
        "The automatic engineering contours close the shell and record the fused near edge");
    compareVolume(closed, 2560, 1e-6);

    auto sampled = block(-1);
    for (const auto id : sampled.analysis.patches.front().supportPointIds) {
        auto& point = sampled.samples.at(id - 1).position;
        point.z = .19 + point.z * (8. - .19) / 8.;
    }
    const auto locallyClosed = run(std::move(sampled), options);
    const auto& extended = *locallyClosed.attempts.at(locallyClosed.preferredAttempt - 1);
    require(locallyClosed.preferredAttempt == 3 && !extended.localContacts.empty() && !extended.cuttingIntersectionEdges.empty() &&
        std::any_of(extended.cuttingFaceEvidence.begin(), extended.cuttingFaceEvidence.end(), [](const auto& face) {
            return face.localContourExtension && face.sharedFaceCount > 0;
        }), "The normal reconstruction accepts a supported local extension before broad fallback cutters");
    compareVolume(locallyClosed, 2560, 1e-6);

    auto gap = block(-1);
    for (const auto id : gap.analysis.patches.front().supportPointIds) {
        auto& point = gap.samples.at(id - 1).position;
        point.z = 1. + point.z * 7. / 8.;
    }
    const auto recovered = run(std::move(gap), options);
    const auto& open = *recovered.attempts.front();
    const auto& partition = *recovered.attempts.at(1);
    require(open.contourSewing && !open.openContourEdges.empty() && open.sewnContourEdgeCount > 0 &&
        !partition.contourSewing && partition.automaticPlanarFaceCount == 6 &&
        partition.sewnContourEdgeCount == open.sewnContourEdgeCount && partition.cuttingFaces.size() == 6,
        "An opening retains the partial seams and sends the finite faces into Cell partitioning");
    compareVolume(recovered, 2560, 1e-6);
}

void verifyCoverage(const ClosedBrepResult& complete) {
    const auto partial = run(block(-1, true, false, false, true));
    const PointStore source(block(-1).samples);
    const auto fullSource = run(block(-1, true, false, false, true), {}, &source);
    require(complete.quality.surfaceCoverage && partial.quality.surfaceCoverage,
        "Both valid solids expose area coverage even with inspection geometry disabled");
    const auto& full = *complete.quality.surfaceCoverage;
    const auto& gap = *partial.quality.surfaceCoverage;
    require(full.faces.size() == 6 && std::abs(full.surfaceAreaMm2 - 1216) < 1e-6 &&
        full.unmeasuredAreaMm2 == 0 && full.coveredAreaMm2 > .99 * full.surfaceAreaMm2,
        "Fully observed block has near-complete surface coverage");
    require(partial.quality.p95ErrorMm < 1e-6 && gap.uncoveredAreaMm2 > 80 &&
        std::abs(gap.coveredAreaMm2 + gap.uncoveredAreaMm2 + gap.unmeasuredAreaMm2 - gap.surfaceAreaMm2) < 1e-6 &&
        std::any_of(gap.faces.begin(), gap.faces.end(), [](const auto& face) {
            return face.sampleCount > 0 && face.coveredSampleCount < .75 * face.sampleCount;
        }), "Missing observations on a fitted face remain visible despite a near-zero P95");
    require(fullSource.quality.surfaceCoverage && fullSource.quality.surfaceCoverage->uncoveredAreaMm2 < 1e-6,
        "Observations omitted from the working cloud still contribute to final surface coverage");
}

void verifyThinCells() {
    BrepClosureOptions options;
    options.automaticPlanarSewing = false;
    auto duplicate = block(-1);
    auto misplaced = std::get<PlaneEvidence>(duplicate.analysis.surfaces.at(4));
    misplaced.plane.offset = -.06;
    for (std::size_t i = 1; i < misplaced.supportPointIds.size(); i += 2) {
        const auto p = duplicate.samples.at(misplaced.supportPointIds[i] - 1).position;
        std::vector<PointId> newId;
        duplicate.add({p.x, p.y, .12}, {0, 0, -1}, newId, true);
        misplaced.supportPointIds[i] = newId.front();
    }
    duplicate.patch(misplaced);
    const auto repaired = run(std::move(duplicate), options);
    const auto& finalAttempt = *repaired.attempts.at(repaired.preferredAttempt - 1);
    require(finalAttempt.repairOfAttempt && finalAttempt.repairedCuttingFaces,
        "Overlapping near-duplicate cutters trigger a locally re-cut attempt");
    const auto& original = *repaired.attempts.at(*finalAttempt.repairOfAttempt - 1);
    require(original.fuzzyLimitMm > .1,
        "Same-facing duplicated planes do not make the global boolean tolerance collapse");
    require(std::any_of(original.cells.begin(), original.cells.end(), [](const auto& cell) {
        return cell.thinCell && cell.thinCell->status == BrepThinCellEvidence::Status::DuplicatePlanes &&
            cell.thinCell->planeGapMm && std::abs(*cell.thinCell->planeGapMm - .06) < .001 &&
            cell.thinCell->sharedObservationFraction >= .5;
    }), "The original attempt retains thin-cell evidence and both cutter IDs");
    require(finalAttempt.cuttingFaceEvidence.size() + 1 == original.cuttingFaceEvidence.size() &&
        std::count_if(finalAttempt.cuttingFaceEvidence.begin(), finalAttempt.cuttingFaceEvidence.end(),
            [](const auto& face) { return face.mergedPatchId.has_value(); }) == 1 &&
        std::none_of(finalAttempt.cells.begin(), finalAttempt.cells.end(), [](const auto& cell) {
            return cell.thinCell && cell.thinCell->status == BrepThinCellEvidence::Status::DuplicatePlanes;
        }), "The local repair removes the duplicate cutter");
    compareVolume(repaired, 2560, 1e-6);

    auto wall = block(-1);
    for (auto& sample : wall.samples) sample.position.z *= .18 / 8;
    std::get<PlaneEvidence>(wall.analysis.surfaces.at(5)).plane.offset = -.18;
    const auto protectedWall = run(std::move(wall), options);
    const auto& wallAttempt = *protectedWall.attempts.at(protectedWall.preferredAttempt - 1);
    require(!wallAttempt.repairOfAttempt && wallAttempt.wallLimitPatches && wallAttempt.fuzzyLimitMm <= .018000001,
        "Separately observed parallel faces still limit fuzzy tolerance");
    require(std::any_of(wallAttempt.cells.begin(), wallAttempt.cells.end(), [](const auto& cell) {
        return cell.label == BrepInspectionCell::Label::Inside && cell.thinCell &&
            cell.thinCell->status == BrepThinCellEvidence::Status::SeparateSurfaces;
    }), "Opposite, separately supported faces protect the thin material cell");
    compareVolume(protectedWall, 20 * 16 * .18, 1e-6);
}
} // namespace

int main() {
    try {
        regularizeMoreThanTwelveSurfaces();
        verifyInspection();
        verifyAutomaticContourSewing();
        verifyConfirmedContours();
        verifyPairedContourEdges();
        verifyObservedContourCutters();
        verifyBrepSteps();
        verifyLocalContourExtensions();
        verifyBrepStepEdgeFusion();
        const auto rectangular = run(block(-1, false));
        require(!rectangular.inspection, "Inspection is opt-in");
        require(!rectangular.attempts.empty() && rectangular.attempts.front()->cuttingFaces.empty() &&
            rectangular.attempts.front()->sewnContourEdgeCount == 12,
            "Automatic seam counts are available without retaining inspection shapes");
        verifyCoverage(rectangular);
        verifyThinCells();
        compareVolume(rectangular, 2560, 1e-6);
        std::stringstream native;
        BRepTools::Write(rectangular.solid, native);
        BRep_Builder builder;
        TopoDS_Shape restored;
        BRepTools::Read(restored, native, builder);
        require(restored.ShapeType() == TopAbs_SOLID, "Native B-Rep round trip lost the solid");
        for (const double floor : {0., 3.}) {
            const auto drilled = run(block(floor));
            require(drilled.quality.regularHoleToolCount == 1, "Expected a deferred regular hole");
            compareVolume(drilled, 2560 - 9 * pi * (8 - floor), 1e-6);
            BRepClass3d_SolidClassifier classifier(drilled.solid, gp_Pnt(10, 8, 6), 1e-6);
            require(classifier.State() == TopAbs_OUT, "Hole axis should cross empty space");
        }
        BrepClosureOptions partitionHoles;
        partitionHoles.separateRegularHoles = false;
        compareVolume(run(block(0), partitionHoles), 2560 - 72 * pi, 1e-6);
        const auto oblique = run(obliqueHole(.23));
        require(oblique.quality.regularHoleToolCount == 0, "Oblique holes participate in partitioning");
        compareVolume(oblique, 2560 - 2.8 * 2.8 * 8 * pi / std::cos(.23), 1e-5);
        BrepClosureOptions parallel;
        parallel.enableParallelBop = true;
        const auto serialDrilled = run(block(0));
        for (int i = 0; i < 3; ++i) {
            const auto repeat = run(block(0), parallel);
            compareVolume(repeat, 2560 - 72 * pi, 1e-6);
            require(repeat.quality.subSolidCount == serialDrilled.quality.subSolidCount,
                    "Parallel run changed cell partition");
        }
        const auto hybrid = run(block(-1, true, true));
        require(hybrid.quality.freeformFaceCount == 1, "Expected one residual B-spline face");
        compareVolume(hybrid, 20 * 16 * (8 + .018 * 100 / 3 + .009 * 64 / 3), .015);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
