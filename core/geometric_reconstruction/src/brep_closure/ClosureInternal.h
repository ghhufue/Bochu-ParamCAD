#pragma once

#include "reconstruction/brep_closure/ClosedBrepReconstructor.h"
#include "common/Math3.h"
#include "common/spatial/KdTree.h"

#include <Bnd_Box.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>

#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace reconstruction::detail::closure {

using namespace math3;
using modeling::Vec3;
using spatial::KdTree;
using PointIndex = std::unordered_map<PointId, const PointSample*>;
using ContourMembership = std::function<bool(Vec3)>;

inline gp_Pnt point(Vec3 p) { return {p.x, p.y, p.z}; }
inline gp_Dir direction(Vec3 p) { return {p.x, p.y, p.z}; }
inline Vec3 vector(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }
inline Vec3 vector(const gp_Dir& p) { return {p.X(), p.Y(), p.Z()}; }

inline std::optional<Vec3> sampleNormal(const PointSample& sample) {
    return sample.normal && length(*sample.normal) > 1e-12
        ? std::optional<Vec3>(normalized(*sample.normal)) : std::nullopt;
}

inline std::pair<Vec3, Vec3> bounds(const Bnd_Box& box) {
    Vec3 lo, hi;
    box.Get(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
    return {lo, hi};
}

struct CuttingGeometry {
    struct Face {
        TopoDS_Face shape;
        BrepCuttingFace::Kind kind;
        std::optional<PatchId> patchId;
        std::optional<PatchId> mergedPatchId;
        std::shared_ptr<const ContourMembership> contour;
        TopoDS_Face contourShape;
    };
    std::vector<Face> faces;
    std::vector<TopoDS_Shape> holeTools;
};

struct PlanarBoundaryFaces {
    std::vector<CuttingGeometry::Face> faces;
    std::unordered_set<PatchId> coveredPatches;
    std::size_t confirmedCount = 0;
};

bool makePlanarBoundaryFaces(const std::vector<BrepPlanarBoundary>& boundaries, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples, const PointStore& observations, double tolerance, PlanarBoundaryFaces& output,
    std::string& error, const std::function<bool()>& cancelled);
TopoDS_Solid sewPlanarBoundaryFaces(PlanarBoundaryFaces& boundaries, double tolerance, BrepInspectionAttempt& attempt,
    std::string& error, const std::function<bool()>& cancelled);
bool preservesPlanarBoundaries(const TopoDS_Solid& solid, const PlanarBoundaryFaces& boundaries,
    double tolerance, std::string& error, const std::function<bool()>& cancelled);

bool supportedAnalyticPatch(const PrimitiveEvidence& evidence, const std::vector<PointId>& ids,
                            const PointIndex& samples);

CuttingGeometry makeCuttingGeometry(const PointStore& points, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples, const KdTree& tree, double spacing, double tolerance,
    const BrepClosureOptions& options, ClosedBrepResult& result,
    const std::function<bool()>& cancelled);

std::vector<TopoDS_Face> fitFreeformFaces(const PointStore& points, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples, const KdTree& tree, double spacing, double tolerance, double extendFraction,
    std::vector<std::string>& diagnostics, const std::function<bool()>& cancelled);

TopoDS_Solid partitionAndSelect(const PointStore& points, const KdTree& tree, const Bnd_Box& envelope,
    const CuttingGeometry& geometry, double spacing, double tolerance, double fuzzy,
    const BrepClosureOptions& options, ClosedBrepResult& result, BrepInspectionAttempt& attempt,
    std::string& error, const std::function<bool()>& cancelled, const SurfaceAnalysisResult& analysis,
    const PointIndex& samples);

struct WallGap {
    double distanceMm;
    std::optional<std::array<PatchId, 2>> patches;
};

WallGap minimumWallGap(const SurfaceAnalysisResult& analysis, const PointIndex& samples, double fallback);

void assessThinCells(const CuttingGeometry& geometry, const SurfaceAnalysisResult& analysis, const PointIndex& samples,
    const std::vector<Vec3>& centers, const std::vector<double>& areas, double thicknessThreshold, double fuzzy,
    double tolerance, BrepInspectionAttempt& attempt, const std::function<bool()>& cancelled);

struct ThinCellRepair {
    CuttingGeometry geometry;
    std::array<std::size_t, 2> cutters;
    double cellVolumeMm3;
};

std::optional<ThinCellRepair> repairThinCell(const CuttingGeometry& geometry, const BrepInspectionAttempt& attempt,
    double tolerance);

std::optional<CuttingGeometry> alignTangentCylinders(const CuttingGeometry& geometry,
    const SurfaceAnalysisResult& analysis, const PointIndex& samples, const BrepInspectionAttempt& attempt,
    double spacing, double tolerance, std::vector<BrepTangentAdjustment>& adjusted);

template<class Operation>
void recordWarnings(const Operation& operation, const char* name, BrepInspectionAttempt& attempt) {
    if (!operation.HasWarnings()) return;
    std::ostringstream warnings;
    operation.DumpWarnings(warnings);
    attempt.warnings.push_back({name, warnings.str()});
}

} // namespace reconstruction::detail::closure
