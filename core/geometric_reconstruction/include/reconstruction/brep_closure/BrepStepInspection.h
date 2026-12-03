#pragma once

#include "reconstruction/brep_closure/ClosedBrepReconstructor.h"

#include <contour_fitting/ContourParameterization.h>
#include <map>

namespace reconstruction {

struct BrepStepBoundary {
    // Stable within the point-cloud snapshot. One region may have several faces.
    PatchId id = 0;
    std::vector<TopoDS_Face> faces;
    double areaMm2 = 0;
    std::string error;
    std::shared_ptr<const std::vector<PointSample>> support;
};

BrepStepBoundary prepareBrepStepBoundary(PatchId id, const BrepPlanarBoundary& boundary);
double brepContourSpacing(const std::vector<contour_fitting::Contour>& contours);
contour_fitting::ParameterizationOptions brepEngineeringContourOptions(double toleranceMm, double spacingMm);
std::vector<modeling::SketchFeatureParams> brepContourSketches(const modeling::Plane3d& plane,
    const std::vector<contour_fitting::FittedContour>& contours, const std::function<bool()>& cancelled);

enum class BrepStepMode { Confirmed, InferredSideWalls, ExpandedPlanes, LocallyExtendedContours };

struct BrepStepEdge {
    enum class Kind { Intersection, Shared, Free, NonManifold, Fused, CuttingIntersection };
    Kind kind;
    std::vector<PatchId> sources;
    std::vector<modeling::Vec3> pointsMm;
    double lengthMm = 0;
    std::optional<double> maxAdjustmentMm;
};

// Reuse exact finite-face intersections for an immutable input snapshot.
// Each boundary ID identifies the same geometry throughout the cache lifetime.
using BrepStepIntersectionCache = std::map<std::array<PatchId, 2>, std::vector<BrepStepEdge>>;

struct BrepStepFace {
    TopoDS_Face shape;
    std::vector<PatchId> sources;
    // Cell IDs are one-based and scoped to this partition.
    std::vector<std::size_t> cells;
    double areaMm2 = 0;
    bool localContourExtension = false;
};

struct BrepStepResult {
    struct ContourFace {
        TopoDS_Face shape;
        PatchId source;
    };
    BrepInspectionAttempt partition;
    std::vector<ContourFace> contourFaces;
    std::vector<BrepStepFace> splitFaces;
    std::vector<BrepStepEdge> edges;
    std::size_t openShells = 0;
    std::size_t closedShells = 0;
    std::string sewingError;
};

// A completed step can contain open shells or a single unsplit envelope.
// boundsMm uses the layout of BrepInspection::boundsMm.
BrepStepResult inspectBrepStep(const std::vector<const BrepStepBoundary*>& boundaries,
    const std::array<double, 6>& boundsMm, double toleranceMm, BrepStepMode mode,
    const std::function<bool()>& cancelled = {}, BrepStepIntersectionCache* intersections = nullptr,
    bool fuseEdges = true, const std::vector<std::array<PatchId, 2>>& relatedPatches = {});

} // namespace reconstruction
