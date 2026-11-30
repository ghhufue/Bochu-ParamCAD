#pragma once

#include "ClosureInternal.h"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>

namespace reconstruction::detail::closure {

inline double radicalInverse(std::size_t index, std::size_t base) {
    double value = 0, place = 1;
    while (index > 0) {
        place /= static_cast<double>(base);
        value += place * static_cast<double>(index % base);
        index /= base;
    }
    return value;
}

struct FaceSamples {
    std::size_t count = 0;
    std::size_t supported = 0;
    std::size_t supportedInsideContour = 0;
};

inline FaceSamples sampleFaceSupport(const TopoDS_Face& face, const PointStore& points, const KdTree& tree,
    double spacing, double tolerance, std::size_t minSamples, std::size_t maxSamples,
    const ContourMembership& insideContour = {}) {
    BRepMesh_IncrementalMesh mesh(face, std::max(.5 * tolerance, .12 * spacing), false, .25, false);
    TopLoc_Location location;
    const auto triangles = BRep_Tool::Triangulation(face, location);
    if (triangles.IsNull()) return {};
    struct Triangle { Vec3 a, b, c, normal; double endArea; };
    std::vector<Triangle> samples;
    double totalArea = 0;
    for (int i = 1; i <= triangles->NbTriangles(); ++i) {
        const auto& t = triangles->Triangle(i);
        const auto a = vector(triangles->Node(t.Value(1)).Transformed(location.Transformation()));
        const auto b = vector(triangles->Node(t.Value(2)).Transformed(location.Transformation()));
        const auto c = vector(triangles->Node(t.Value(3)).Transformed(location.Transformation()));
        const auto n = cross(subtract(b, a), subtract(c, a));
        const auto area = .5 * length(n);
        if (area <= 0) continue;
        totalArea += area;
        samples.push_back({a, b, c, normalized(n), totalArea});
    }
    if (samples.empty()) return {};
    const auto range = std::max(1.6 * spacing, 2.5 * tolerance);
    const auto normalOffset = std::max(2 * tolerance, .35 * spacing);
    const auto count = static_cast<std::size_t>(std::clamp(totalArea / (spacing * spacing),
        static_cast<double>(minSamples), static_cast<double>(maxSamples)));
    std::size_t triangle = 0;
    FaceSamples result{count};
    for (std::size_t i = 0; i < count; ++i) {
        const double area = totalArea * (i + .5) / count;
        while (samples[triangle].endArea < area) ++triangle;
        const auto& t = samples[triangle];
        const double u = std::sqrt(radicalInverse(i + 1, 2));
        const double v = radicalInverse(i + 1, 3);
        const auto p = add(scale(t.a, 1 - u), add(scale(t.b, u * (1 - v)), scale(t.c, u * v)));
        for (const auto& [distance, j] : tree.nearest(p, 8)) {
            if (distance > range * range) break;
            const auto& sample = points.points()[j];
            const auto normal = sampleNormal(sample);
            if (std::abs(dot(subtract(sample.position, p), t.normal)) <= normalOffset &&
                (!normal || std::abs(dot(*normal, t.normal)) > .72)) {
                ++result.supported;
                if (insideContour && insideContour(p)) ++result.supportedInsideContour;
                break;
            }
        }
    }
    return result;
}

} // namespace reconstruction::detail::closure
