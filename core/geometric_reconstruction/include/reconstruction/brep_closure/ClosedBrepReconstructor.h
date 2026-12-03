#pragma once

#include "reconstruction/surface/SurfaceAnalysis.h"
#include <modeling/FeatureParams.h>

#include <TopoDS_Solid.hxx>
#include <TopoDS_Face.hxx>

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace reconstruction {

struct BrepPlanarBoundary {
    // One sketch per connected face, in the reconstruction millimetre frame.
    // Sketch planes are explicit and each sketch has one outer loop and any holes.
    std::vector<modeling::SketchFeatureParams> regions;
    std::vector<PointId> supportPointIds;
};

struct BrepClosureOptions {
    double planeMarginFraction = 0.15;
    double freeformExtendFraction = 0.12;
    double baseFuzzyToleranceFraction = 0.1;
    bool enableParallelBop = false;
    bool separateRegularHoles = true;
    double maxAllowedP95Multiplier = 4.0;
    bool collectInspection = false;
    std::vector<BrepPlanarBoundary> planarBoundaries;
    bool useObservedContourCutters = true;
    bool collectDepthEvidence = false;
    bool automaticPlanarSewing = true;
};

struct BrepThinCellEvidence {
    enum class Status { Uncertain, SeparateSurfaces, DuplicatePlanes };
    Status status = Status::Uncertain;
    double characteristicThicknessMm = 0;
    double thresholdMm = 0;
    // Cutting face IDs are one-based within the attempt.
    std::optional<std::array<std::size_t, 2>> cuttingFaces;
    std::optional<std::size_t> preferredCuttingFace;
    std::optional<double> planeGapMm;
    std::optional<double> combinedFitResidualMm;
    double sharedObservationFraction = 0;
    std::array<double, 2> exclusiveObservationFractions{};
};

struct BrepInspectionCell {
    enum class Label { Unclassified, Inside, Outside, ExteriorAnchor };
    TopoDS_Solid solid;
    Label label = Label::Unclassified;
    double volumeMm3 = 0;
    std::optional<std::size_t> observedWallCrossings;
    std::size_t interiorSampleCount = 0;
    std::size_t normalVoteSampleCount = 0;
    std::optional<double> normalVote;
    std::optional<double> insideEvidence;
    std::optional<BrepThinCellEvidence> thinCell;
};

struct BrepCuttingFace {
    enum class Kind { Plane, Cylinder, Cone, Sphere, Torus, Freeform };
    Kind kind = Kind::Plane;
    std::optional<PatchId> patchId;
    std::size_t solidFaceCount = 0;
    std::size_t sharedFaceCount = 0;
    std::optional<PatchId> mergedPatchId;
    bool trimmedToObservedContour = false;
    bool localContourExtension = false;
};

struct BrepSharedFace {
    // Cell and cutting face IDs are one-based within the attempt.
    std::size_t firstCell = 0;
    std::size_t secondCell = 0;
    std::vector<std::size_t> cuttingFaces;
    double areaMm2 = 0;
    // Support used by the graph cut, including the planar contour when available.
    std::optional<double> support;
    bool observedWall = false;
    std::optional<double> pointSupport;
    std::optional<double> pointSupportInsideContour;
};

struct BrepClosureWarning {
    std::string operation;
    std::string message;
};

struct BrepTangentAdjustment {
    // Cutting face IDs are one-based within the source attempt.
    std::size_t cuttingFace = 0;
    std::size_t referenceCuttingFace = 0;
    double radiusIncreaseMm = 0;
};

struct BrepLocalContact {
    enum class Kind { EdgeToEdge, EdgeToFace };
    Kind kind;
    std::array<PatchId, 2> patches;
    std::array<modeling::Vec3, 2> segmentMm;
    std::array<double, 2> extensionMm;
};

struct BrepInspectionAttempt {
    enum class Stage { CuttingFaces, Partitioned, Classified, Merged, Finished, Validated };
    Stage stage = Stage::CuttingFaces;
    std::size_t number = 0;
    double fuzzyToleranceMm = 0;
    double fuzzyLimitMm = 0;
    std::optional<std::array<PatchId, 2>> wallLimitPatches;
    std::optional<std::size_t> repairOfAttempt;
    std::optional<std::array<std::size_t, 2>> repairedCuttingFaces;
    std::vector<BrepTangentAdjustment> tangentAdjustments;
    std::string error;
    std::vector<BrepClosureWarning> warnings;
    std::vector<BrepCuttingFace> cuttingFaceEvidence;
    std::vector<BrepSharedFace> sharedFaces;
    std::size_t holeToolCount = 0;
    std::size_t exteriorAnchorCount = 0;
    std::size_t cellComponentCount = 0;
    std::size_t insideComponentCount = 0;
    std::size_t unownedFaceCount = 0;
    std::size_t singleOwnerFaceCount = 0;
    std::size_t multiOwnerFaceCount = 0;
    // Geometry is retained only when collectInspection is enabled.
    std::vector<TopoDS_Face> cuttingFaces;
    std::vector<BrepInspectionCell> cells;
    TopoDS_Solid solidBeforeHoleCuts;
    std::vector<TopoDS_Shape> holeTools;
    // Pre-merge shared face geometry, indexed like sharedFaces, and pre-QC candidate.
    std::vector<TopoDS_Face> depthSharedFaces;
    TopoDS_Shape depthCandidate;
    bool contourSewing = false;
    std::size_t contourFaceCount = 0;
    std::size_t automaticPlanarFaceCount = 0;
    std::size_t sewnContourEdgeCount = 0;
    std::size_t inferredSideFaceCount = 0;
    std::size_t inferredEdgeSideFaceCount = 0;
    std::vector<std::vector<modeling::Vec3>> openContourEdges;
    std::vector<std::vector<modeling::Vec3>> fusedContourEdges;
    std::vector<std::vector<modeling::Vec3>> cuttingIntersectionEdges;
    std::vector<BrepLocalContact> localContacts;
    std::size_t unsupportedLocalContacts = 0;
    std::size_t ambiguousLocalContacts = 0;
};

struct BrepInspection {
    // Layout matches VTK bounds: minimum and maximum for X, Y, and Z.
    std::array<double, 6> boundsMm{};
    std::vector<modeling::Vec3> observationsMm;
};

struct BrepFaceCoverage {
    double areaMm2 = 0;
    std::size_t sampleCount = 0;
    std::size_t coveredSampleCount = 0;
};

struct BrepSurfaceCoverage {
    double searchRadiusMm = 0;
    double normalOffsetToleranceMm = 0;
    double surfaceAreaMm2 = 0;
    double coveredAreaMm2 = 0;
    double uncoveredAreaMm2 = 0;
    double unmeasuredAreaMm2 = 0;
    std::vector<BrepFaceCoverage> faces;
};

struct BrepClosureQualityReport {
    bool isValidTopology = false;
    int freeEdgeCount = -1;
    double volumeMm3 = 0.0;
    double rmsErrorMm = 0.0;
    double p95ErrorMm = 0.0;
    std::size_t subSolidCount = 0;
    std::size_t insideSolidCount = 0;
    std::size_t regularHoleToolCount = 0;
    std::size_t freeformFaceCount = 0;
    std::size_t scoredPointCount = 0;
    std::optional<BrepSurfaceCoverage> surfaceCoverage;
};

struct ClosedBrepResult {
    TopoDS_Solid solid;
    BrepClosureQualityReport quality;
    std::vector<std::string> diagnostics;
    std::vector<std::shared_ptr<const BrepInspectionAttempt>> attempts;
    // One-based number of the successful or furthest failed attempt.
    std::size_t preferredAttempt = 0;
    std::string depthReportJson;
    std::string depthSummary;
    std::shared_ptr<const BrepInspection> inspection;
};

// Points and analysis are in the same millimetre frame. The optional original
// observations are scored after construction, including points removed by downsampling.
bool reconstructClosedBrep(const PointStore& points, const SurfaceAnalysisResult& analysis,
    const BrepClosureOptions& options, ClosedBrepResult& output, std::string& error,
    const PointStore* originalObservations = nullptr, const std::function<bool()>& cancelled = {});

} // namespace reconstruction
