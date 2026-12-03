#include "FaceSampling.h"
#include "reconstruction/data/StageProfile.h"
#include "reconstruction/surface/SurfaceOwnership.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepCheck.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopExp.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Vertex.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopTools_ShapeMapHasher.hxx>

#include <limits>
#include <set>
#include <sstream>
#include <unordered_set>

namespace reconstruction {
namespace {
using namespace detail::closure;

TopoDS_Solid singleSolid(const TopoDS_Shape& shape) {
    TopExp_Explorer explorer(shape, TopAbs_SOLID);
    if (!explorer.More()) return {};
    const auto solid = TopoDS::Solid(explorer.Current());
    explorer.Next();
    return explorer.More() ? TopoDS_Solid{} : solid;
}

double volume(const TopoDS_Shape& shape) {
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties, true);
    return properties.Mass();
}

bool finishSolid(TopoDS_Solid& solid, const CuttingGeometry& geometry, double fuzzy,
                 const BrepClosureOptions& options, std::string& error, std::vector<std::string>& diagnostics,
                 BrepInspectionAttempt& attempt) {
    // General Fuse may retain fingerprints of dangling split tools as
    // INTERNAL wires or vertices. The exported body only needs its boundary.
    TopoDS_Shape cleaned = BRepBuilderAPI_Copy(solid, false, false).Shape();
    BRepTools::RemoveInternals(cleaned, true);
    solid = singleSolid(cleaned);
    if (options.collectInspection && !geometry.holeTools.empty()) attempt.solidBeforeHoleCuts = solid;
    for (const auto& tool : geometry.holeTools) {
        NCollection_List<TopoDS_Shape> arguments, tools;
        arguments.Append(solid);
        tools.Append(tool);
        BRepAlgoAPI_Cut cut;
        cut.SetArguments(arguments);
        cut.SetTools(tools);
        cut.SetNonDestructive(true);
        cut.SetFuzzyValue(fuzzy);
        cut.SetRunParallel(options.enableParallelBop);
        cut.Build();
        recordWarnings(cut, "hole_cut", attempt);
        if (!cut.IsDone() || cut.HasErrors()) {
            error = "Regular hole boolean subtraction failed";
            return false;
        }
        auto drilled = singleSolid(cut.Shape());
        if (drilled.IsNull() || !(volume(drilled) < volume(solid))) {
            error = "Regular hole did not remove material from a single solid";
            return false;
        }
        solid = drilled;
    }
    // Coplanar contours can specify distinct faces with a shared edge.
    if (!options.planarBoundaries.empty()) return true;
    ShapeUpgrade_UnifySameDomain unify(solid, true, true, false);
    unify.SetSafeInputMode(true);
    unify.SetLinearTolerance(fuzzy);
    unify.SetAngularTolerance(1e-6);
    unify.Build();
    const auto reduced = singleSolid(unify.Shape());
    if (!reduced.IsNull() && BRepCheck_Analyzer(reduced).IsValid()) {
        solid = reduced;
    } else if (BRepCheck_Analyzer(solid).IsValid()) {
        diagnostics.push_back("Same-domain unification was rolled back by the topology check");
    }
    return true;
}

std::string topologyErrors(const TopoDS_Solid& solid, const BRepCheck_Analyzer& analyzer) {
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> shapes;
    TopExp::MapShapes(solid, shapes);
    std::set<BRepCheck_Status> statuses;
    const auto record = [&](const NCollection_List<BRepCheck_Status>& checks) {
        for (const auto status : checks)
            if (status != BRepCheck_NoError) statuses.insert(status);
    };
    for (const auto& shape : shapes) {
        const auto& result = analyzer.Result(shape);
        if (result.IsNull()) continue;
        record(result->Status());
        for (result->InitContextIterator(); result->MoreShapeInContext(); result->NextShapeInContext())
            record(result->StatusOnShape());
    }
    std::ostringstream message;
    for (const auto status : statuses) {
        message << ' ';
        BRepCheck::Print(status, message);
    }
    return message.str();
}

bool checkSolid(const TopoDS_Solid& solid, const PointStore& observations, double tolerance,
                const BrepClosureOptions& options, BrepClosureQualityReport& quality,
                std::string& error, const std::function<bool()>& cancelled) {
    const BRepCheck_Analyzer analyzer(solid);
    quality.isValidTopology = analyzer.IsValid();
    BRep_Builder builder;
    TopoDS_Compound shells;
    builder.MakeCompound(shells);
    for (TopExp_Explorer shell(solid, TopAbs_SHELL); shell.More(); shell.Next()) {
        builder.Add(shells, shell.Current());
        quality.isValidTopology &= BRep_Tool::IsClosed(shell.Current());
    }
    ShapeAnalysis_FreeBounds freeBounds(shells, false, true, false);
    quality.freeEdgeCount = 0;
    for (const auto& wires : {freeBounds.GetOpenWires(), freeBounds.GetClosedWires()})
        for (TopExp_Explorer edge(wires, TopAbs_EDGE); edge.More(); edge.Next()) ++quality.freeEdgeCount;
    quality.volumeMm3 = volume(solid);
    if (!quality.isValidTopology || quality.freeEdgeCount != 0 ||
        !std::isfinite(quality.volumeMm3) || quality.volumeMm3 <= 0) {
        error = "B-Rep failed topology, free-edge or positive-volume validation";
        if (!analyzer.IsValid()) error += topologyErrors(solid, analyzer);
        return false;
    }
    // Query the boundary compound: distance to a solid is zero for interior points.
    TopoDS_Compound faces;
    builder.MakeCompound(faces);
    for (TopExp_Explorer face(solid, TopAbs_FACE); face.More(); face.Next()) builder.Add(faces, face.Current());
    BRepExtrema_DistShapeShape distance;
    distance.LoadS2(faces);
    std::vector<double> distances;
    double squaredError = 0;
    constexpr std::size_t sampleLimit = 4096;
    const std::size_t count = std::min(sampleLimit, observations.size());
    distances.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (cancelled && cancelled()) return false;
        TopoDS_Vertex vertex;
        builder.MakeVertex(vertex, point(observations.points()[i * observations.size() / count].position),
                           Precision::Confusion());
        distance.LoadS1(vertex);
        if (!distance.Perform() || !std::isfinite(distance.Value())) {
            error = "Could not measure an observation against the B-Rep boundary";
            return false;
        }
        distances.push_back(distance.Value());
        squaredError += distance.Value() * distance.Value();
    }
    quality.scoredPointCount = distances.size();
    quality.rmsErrorMm = std::sqrt(squaredError / distances.size());
    const auto p95 = distances.begin() + static_cast<std::ptrdiff_t>(std::ceil(0.95 * distances.size()) - 1);
    std::nth_element(distances.begin(), p95, distances.end());
    quality.p95ErrorMm = *p95;
    if (quality.p95ErrorMm > options.maxAllowedP95Multiplier * tolerance) {
        error = "B-Rep P95 distance " + std::to_string(*p95) + " mm exceeds " +
            std::to_string(options.maxAllowedP95Multiplier * tolerance) + " mm";
        return false;
    }
    return true;
}

double pointSpacing(const PointStore& points, const KdTree& tree, double fallback) {
    std::vector<double> spacings;
    const auto stride = std::max<std::size_t>(1, points.size() / 512);
    for (std::size_t i = 0; i < points.size(); i += stride) {
        const auto near = tree.nearest(i, 4);
        if (!near.empty() && near.back().first > 0) spacings.push_back(std::sqrt(near.back().first) / 1.5);
    }
    if (spacings.empty()) return fallback;
    const auto middle = spacings.begin() + spacings.size() / 2;
    std::nth_element(spacings.begin(), middle, spacings.end());
    return *middle;
}

std::optional<BrepSurfaceCoverage> measureSurfaceCoverage(const TopoDS_Solid& solid,
    const PointStore& observations, const KdTree& tree, double spacing, double tolerance,
    const std::function<bool()>& cancelled) {
    BrepSurfaceCoverage coverage;
    coverage.searchRadiusMm = std::max(1.6 * spacing, 2.5 * tolerance);
    coverage.normalOffsetToleranceMm = std::max(2 * tolerance, .35 * spacing);
    const auto copy = BRepBuilderAPI_Copy(solid, false, false).Shape();
    for (TopExp_Explorer explorer(copy, TopAbs_FACE); explorer.More(); explorer.Next()) {
        if (cancelled && cancelled()) return std::nullopt;
        const auto face = TopoDS::Face(explorer.Current());
        GProp_GProps properties;
        BRepGProp::SurfaceProperties(face, properties);
        const double area = properties.Mass();
        FaceSamples samples;
        try {
            samples = sampleFaceSupport(face, observations, tree, spacing, tolerance, 64, 512);
        } catch (const Standard_Failure&) {
            // Keep the area visible as unmeasured if this face cannot be tessellated.
        }
        coverage.faces.push_back({area, samples.count, samples.supported});
        coverage.surfaceAreaMm2 += area;
        if (samples.count) {
            const auto covered = area * static_cast<double>(samples.supported) / samples.count;
            coverage.coveredAreaMm2 += covered;
            coverage.uncoveredAreaMm2 += area - covered;
        } else {
            coverage.unmeasuredAreaMm2 += area;
        }
    }
    return coverage;
}

bool reindex(const PointStore& points, const SurfaceAnalysisResult& source,
    const std::vector<PrimitiveEvidence>& evidence, SurfaceAnalysisResult& refined, std::string& error) {
    if (!indexSurfacePatches(points, evidence, source.options, refined, error) ||
        !inferPatchRelations(points, refined, refined.relations, error)) return false;
    std::unordered_map<PatchId, const SurfacePatch*> patches;
    for (const auto& patch : source.patches) patches.emplace(patch.id, &patch);
    std::vector<SurfaceRelationHint> hints;
    for (const auto& relation : source.relations) {
        if (relation.automatic) continue;
        const auto a = patches.find(relation.first), b = patches.find(relation.second);
        if (a != patches.end() && b != patches.end())
            hints.push_back({a->second->supportPointIds, b->second->supportPointIds, relation.kind});
    }
    return hints.empty() || applySurfaceRelationHints(points, hints, refined, error);
}

void releaseUnreliablePatches(const PointStore& points, const PointIndex& samples, SurfaceAnalysisResult& analysis,
                              ClosedBrepResult& result) {
    std::vector<PrimitiveEvidence> supported;
    for (const auto& patch : analysis.patches) {
        const auto& surface = analysis.surfaces.at(patch.surfaceId - 1);
        if (!supportedAnalyticPatch(surface, patch.supportPointIds, samples)) continue;
        auto observation = surface;
        std::visit([&](auto& entry) { entry.supportPointIds = patch.supportPointIds; }, observation);
        supported.push_back(std::move(observation));
    }
    if (supported.size() == analysis.patches.size()) return;
    SurfaceAnalysisResult refined;
    std::string error;
    if (reindex(points, analysis, supported, refined, error)) {
        result.diagnostics.push_back("Released observations from " +
            std::to_string(analysis.patches.size() - supported.size()) + " weak analytic patches");
        analysis = std::move(refined);
    } else {
        result.diagnostics.push_back("Analytic patch filtering: " + error);
    }
}

void recoverResidualAnalyticSurfaces(const PointStore& points, const PointIndex& samples, SurfaceAnalysisResult& analysis,
    double spacing, double tolerance, ClosedBrepResult& result, const std::function<bool()>& cancelled) {
    const auto clusters = connectedPointComponents(points, analysis.unassignedPointIds,
                                                    std::max(2.8 * spacing, 4 * tolerance));
    auto evidence = analysis.surfaces;
    for (const auto& cluster : clusters) {
        if (cancelled && cancelled()) return;
        if (cluster.size() < 24) continue;
        std::vector<PointSample> local;
        local.reserve(cluster.size());
        for (const auto id : cluster) local.push_back(*samples.at(id));
        const PointStore residual(std::move(local), points.unit());
        auto options = analysis.options.detection;
        options.detectSpheres = options.detectTori = false;
        const auto minimum = std::clamp<std::size_t>(cluster.size() / 12, 16, 30);
        options.plane.minimumSupportPoints = minimum;
        options.cylinder.minimumSupportPoints = options.cone.minimumSupportPoints = minimum;
        options.plane.clusterEpsilon = std::max(2.8 * spacing, 4 * tolerance);
        options.cylinder.clusterEpsilon = options.cone.clusterEpsilon = std::max(2.8 * spacing, 4 * tolerance);
        options.plane.maximumPlanes = 4;
        options.cylinder.maximumCylinders = options.cone.maximumCones = 4;
        PrimitiveDetectionResult detected;
        std::string ignored;
        if (!detectPrimitiveEvidence(residual, options, detected, ignored)) continue;
        for (auto& candidate : detected.evidence) {
            const auto supported = std::visit([&](const auto& entry) {
                using Type = std::decay_t<decltype(entry)>;
                if constexpr (std::is_same_v<Type, CylinderEvidence> || std::is_same_v<Type, ConeEvidence>) {
                    return entry.angularCoverage >= .78 && entry.axialMaximum - entry.axialMinimum >= 1.5 * spacing &&
                        entry.meanAbsoluteResidual <= .5 * tolerance;
                } else if constexpr (std::is_same_v<Type, PlaneEvidence>) {
                    if (entry.meanAbsoluteResidual > .35 * tolerance) return false;
                    const auto n = entry.plane.normal;
                    const auto u = normalized(cross(n, std::abs(n.z) < .9 ? Vec3{0,0,1} : Vec3{0,1,0}));
                    const auto v = cross(n, u);
                    double x0 = INFINITY, x1 = -INFINITY, y0 = INFINITY, y1 = -INFINITY;
                    for (const auto id : entry.supportPointIds) {
                        const auto p = samples.at(id)->position;
                        const auto x = dot(p, u), y = dot(p, v);
                        x0 = std::min(x0, x); x1 = std::max(x1, x);
                        y0 = std::min(y0, y); y1 = std::max(y1, y);
                    }
                    return std::min(x1 - x0, y1 - y0) >= 3 * spacing;
                } else {
                    return false;
                }
            }, candidate);
            const auto validNormals = std::visit([&](const auto& entry) {
                return supportedAnalyticPatch(candidate, entry.supportPointIds, samples);
            }, candidate);
            if (supported && validNormals) evidence.push_back(std::move(candidate));
        }
    }
    if (evidence.size() == analysis.surfaces.size()) return;
    SurfaceAnalysisResult refined;
    std::string error;
    if (reindex(points, analysis, evidence, refined, error)) {
        result.diagnostics.push_back("Recovered " + std::to_string(evidence.size() - analysis.surfaces.size()) +
                                      " analytic surfaces from residual observations");
        analysis = std::move(refined);
    } else {
        result.diagnostics.push_back("Residual analytic surface indexing: " + error);
    }
}
} // namespace

bool reconstructClosedBrep(const PointStore& points, const SurfaceAnalysisResult& analysis,
    const BrepClosureOptions& options, ClosedBrepResult& output, std::string& error,
    const PointStore* originalObservations, const std::function<bool()>& cancelled) {
    output = {};
    error.clear();
    const auto& observations = originalObservations ? *originalObservations : points;
    const auto tolerance = analysis.options.detection.plane.distanceThreshold;
    const auto positive = [](double v) { return std::isfinite(v) && v > 0; };
    if (points.size() < 4 || observations.empty() || points.unit() != LengthUnit::Millimeter ||
        observations.unit() != points.unit() || !analysisMatches(points, analysis) || !positive(tolerance) ||
        !positive(options.planeMarginFraction) || !positive(options.freeformExtendFraction) ||
        !positive(options.baseFuzzyToleranceFraction) || !positive(options.maxAllowedP95Multiplier)) {
        error = "Closed B-Rep requires a matching millimetre analysis and positive closure options";
        return false;
    }
    if (cancelled && cancelled()) return false;
    try {
        PointIndex samples;
        samples.reserve(points.size());
        Bnd_Box envelope;
        for (const auto& sample : points.points()) {
            samples.emplace(sample.id, &sample);
            envelope.Add(point(sample.position));
        }
        const auto [lo, hi] = bounds(envelope);
        const double diagonal = length(subtract(hi, lo));
        if (diagonal <= Precision::Confusion()) {
            error = "Point cloud has no measurable extent";
            return false;
        }
        const KdTree tree(points.points());
        const double spacing = pointSpacing(points, tree, tolerance);
        auto regularized = analysis;
        const bool hasValidatedSupport = analysis.supportValidation.pointFingerprint == analysis.pointFingerprint;
        if (hasValidatedSupport) {
            SurfaceAnalysisResult refined;
            SurfaceOwnershipResult ownership;
            std::string ownershipError;
            if (diagnostics::profileStage("brep.ownership", [&] {
                return resolveSurfaceOwnership(points, analysis, {tolerance, std::max(4 * tolerance, 2 * spacing), true},
                    ownership, ownershipError, cancelled) &&
                    reindex(points, analysis, ownership.surfaces, refined, ownershipError);
            })) {
                output.diagnostics.push_back("Surface ownership assigned " + std::to_string(analysis.patches.size()) +
                    " proposals to " + std::to_string(refined.patches.size()) + " observed patches");
                regularized = std::move(refined);
            } else if (!ownershipError.empty()) {
                output.diagnostics.push_back("Surface ownership: " + ownershipError);
            }
            releaseUnreliablePatches(points, samples, regularized, output);
            diagnostics::profileStage("brep.residual_analytic_surfaces", [&] {
                recoverResidualAnalyticSurfaces(points, samples, regularized, spacing, tolerance, output, cancelled);
            });
        }
        if (cancelled && cancelled()) return false;
        RelationOptimizationReport relations;
        if (!diagnostics::profileStage("brep.regularization", [&] {
            return regularizeBrepRelations(points, regularized, relations, error);
        })) return false;
        output.diagnostics.push_back("Regularization accepted " + std::to_string(relations.accepted.size()) +
            " relations and rejected " + std::to_string(relations.rejected.size()));
        const auto extent = subtract(hi, lo);
        const Vec3 margin{std::max(.15 * extent.x, 8 * tolerance), std::max(.15 * extent.y, 8 * tolerance),
                          std::max(.15 * extent.z, 8 * tolerance)};
        envelope.Update(lo.x - margin.x, lo.y - margin.y, lo.z - margin.z,
                        hi.x + margin.x, hi.y + margin.y, hi.z + margin.z);
        auto inspection = options.collectInspection ? std::make_shared<BrepInspection>() : nullptr;
        if (inspection) {
            const auto [lower, upper] = bounds(envelope);
            inspection->boundsMm = {lower.x, upper.x, lower.y, upper.y, lower.z, upper.z};
            constexpr std::size_t pointLimit = 50000;
            const auto count = std::min(points.size(), pointLimit);
            inspection->observationsMm.reserve(count);
            for (std::size_t i = 0; i < count; ++i)
                inspection->observationsMm.push_back(points.points()[i * points.size() / count].position);
            output.inspection = inspection;
        }
        const auto wall = minimumWallGap(regularized, samples, diagonal);
        const double fuzzyLimit = std::max(Precision::Confusion(), .1 * wall.distanceMm);
        const double base = std::min(options.baseFuzzyToleranceFraction * tolerance, diagonal * 1e-4);
        const double contourTolerance = std::max(Precision::Confusion(), std::min(tolerance, fuzzyLimit));
        const auto acceptSolid = [&](TopoDS_Solid solid, BrepInspectionAttempt& attempt) {
            try {
                output.quality.surfaceCoverage = diagnostics::profileStage("brep.surface_coverage", [&] {
                    if (&observations == &points)
                        return measureSurfaceCoverage(solid, points, tree, spacing, tolerance, cancelled);
                    const KdTree originalTree(observations.points());
                    return measureSurfaceCoverage(solid, observations, originalTree,
                        pointSpacing(observations, originalTree, tolerance), tolerance, cancelled);
                });
            } catch (const Standard_Failure& failure) {
                output.diagnostics.push_back(std::string("Surface coverage: ") + failure.what());
            }
            if (cancelled && cancelled()) return false;
            attempt.stage = BrepInspectionAttempt::Stage::Validated;
            output.preferredAttempt = attempt.number;
            output.solid = std::move(solid);
            error.clear();
            return true;
        };

        PlanarBoundaryFaces boundaries;
        auto cuttingOptions = options;
        if (!options.planarBoundaries.empty()) {
            if (!makePlanarBoundaryFaces(options.planarBoundaries, regularized, samples, observations,
                                         tolerance, boundaries, error, cancelled)) return false;
            auto attempt = std::make_shared<BrepInspectionAttempt>();
            attempt->number = 1;
            attempt->contourSewing = true;
            attempt->contourFaceCount = boundaries.confirmedCount;
            attempt->fuzzyToleranceMm = contourTolerance;
            attempt->fuzzyLimitMm = fuzzyLimit;
            attempt->wallLimitPatches = wall.patches;
            output.attempts.push_back(attempt);
            output.preferredAttempt = attempt->number;
            TopoDS_Solid sewn;
            bool valid = false;
            try {
                sewn = diagnostics::profileStage("brep.contour_sewing", [&] {
                    return sewPlanarBoundaryFaces(boundaries, contourTolerance, *attempt, error, cancelled);
                });
                if (!sewn.IsNull() && !(cancelled && cancelled())) {
                    attempt->stage = BrepInspectionAttempt::Stage::Finished;
                    if (options.collectDepthEvidence) attempt->depthCandidate = sewn;
                    valid = checkSolid(sewn, observations, tolerance, options, output.quality, error, cancelled) &&
                        preservesPlanarBoundaries(sewn, boundaries, contourTolerance, error, cancelled);
                }
            } catch (const Standard_Failure& failure) {
                error = failure.what();
            }
            if (cancelled && cancelled()) return false;
            for (const auto& face : boundaries.faces) {
                attempt->cuttingFaceEvidence.push_back({face.kind, face.patchId});
                if (inspection) attempt->cuttingFaces.push_back(face.shape);
            }
            if (valid) return acceptSolid(std::move(sewn), *attempt);
            attempt->error = error;
            output.diagnostics.push_back("Contour sewing: " + error);
            if (cancelled && cancelled()) return false;
            // Partition with the confirmed faces and observed surfaces. Side
            // hypotheses that could not form a closed shell are discarded.
            boundaries.faces.resize(boundaries.confirmedCount);
            cuttingOptions.separateRegularHoles = false;
        }

        auto geometry = diagnostics::profileStage("brep.cutting_faces", [&] {
            return makeCuttingGeometry(points, regularized, samples, tree, spacing, tolerance, cuttingOptions, output, cancelled);
        });
        if (cancelled && cancelled()) return false;
        if (boundaries.confirmedCount) {
            const auto covered = [&](const auto& face) {
                return face.kind == BrepCuttingFace::Kind::Plane && face.patchId && boundaries.coveredPatches.count(*face.patchId);
            };
            geometry.faces.erase(std::remove_if(geometry.faces.begin(), geometry.faces.end(), covered), geometry.faces.end());
            geometry.faces.insert(geometry.faces.end(), boundaries.faces.begin(), boundaries.faces.end());
        }
        if (geometry.faces.empty()) {
            error = "No supported cutting surfaces";
            return false;
        }
        const auto prepareAttempt = [&](const CuttingGeometry& cutters, double fuzzy) {
            auto record = std::make_shared<BrepInspectionAttempt>();
            auto& attempt = *record;
            attempt.number = output.attempts.size() + 1;
            attempt.fuzzyToleranceMm = fuzzy;
            attempt.fuzzyLimitMm = fuzzyLimit;
            attempt.wallLimitPatches = wall.patches;
            attempt.contourFaceCount = boundaries.confirmedCount;
            attempt.holeToolCount = cutters.holeTools.size();
            attempt.cuttingFaceEvidence.reserve(cutters.faces.size());
            for (const auto& cutter : cutters.faces) {
                attempt.cuttingFaceEvidence.push_back({cutter.kind, cutter.patchId, 0, 0, cutter.mergedPatchId,
                    !cutter.contourShape.IsNull() && cutter.shape.IsSame(cutter.contourShape), cutter.localContourExtension});
                if (inspection) attempt.cuttingFaces.push_back(cutter.shape);
            }
            if (inspection) attempt.holeTools = cutters.holeTools;
            output.attempts.push_back(record);
            return record;
        };
        const auto runAttempt = [&](const CuttingGeometry& cutters, BrepInspectionAttempt& attempt) -> TopoDS_Solid {
            output.quality = {};
            output.quality.freeformFaceCount = static_cast<std::size_t>(std::count_if(cutters.faces.begin(),
                cutters.faces.end(), [](const auto& face) { return face.kind == BrepCuttingFace::Kind::Freeform; }));
            output.quality.regularHoleToolCount = cutters.holeTools.size();
            error.clear();
            try {
                const auto fuzzy = attempt.fuzzyToleranceMm;
                auto solid = diagnostics::profileStage("brep.partition_and_cut", [&] {
                    return partitionAndSelect(points, tree, envelope, cutters, spacing, tolerance,
                        fuzzy, options, output, attempt, error, cancelled, regularized, samples);
                });
                if (cancelled && cancelled()) return {};
                if (!solid.IsNull() && finishSolid(solid, cutters, fuzzy, options, error, output.diagnostics, attempt)) {
                    attempt.stage = BrepInspectionAttempt::Stage::Finished;
                    if (options.collectDepthEvidence) attempt.depthCandidate = solid;
                    if (checkSolid(solid, observations, tolerance, options, output.quality, error, cancelled) &&
                        (!boundaries.confirmedCount || preservesPlanarBoundaries(solid, boundaries, contourTolerance, error, cancelled)))
                        return solid;
                }
            } catch (const Standard_Failure& failure) {
                error = failure.what();
            }
            if (error.empty()) error = "Could not produce a single closed B-Rep solid";
            attempt.error = error;
            return {};
        };
        const auto noteFailure = [&](const BrepInspectionAttempt& attempt) {
            if (!output.preferredAttempt ||
                attempt.stage >= output.attempts[output.preferredAttempt - 1]->stage)
                output.preferredAttempt = attempt.number;
            output.diagnostics.push_back("Attempt " + std::to_string(attempt.number) + ", boolean tolerance " +
                std::to_string(attempt.fuzzyToleranceMm) + " mm: " + attempt.error);
        };
        if (!geometry.automaticPlanarFaces.empty()) {
            CuttingGeometry automatic;
            automatic.faces = std::move(geometry.automaticPlanarFaces);
            BrepStepResult seamInspection;
            TopoDS_Solid sewn;
            const double sewTolerance = contourTolerance;
            const auto contourCount = automatic.faces.size();
            bool prepared = false;
            try {
                diagnostics::profileStage("brep.automatic_contour_sewing", [&] {
                    const auto fusions = fuseStepEdges(automatic, sewTolerance, cancelled);
                    if (cancelled && cancelled()) return;
                    PlanarBoundaryFaces assembly;
                    for (const auto& face : automatic.faces) {
                        auto copy = face;
                        copy.shape = TopoDS::Face(BRepBuilderAPI_Copy(face.shape, false, false).Shape());
                        assembly.faces.push_back(std::move(copy));
                    }
                    assembly.confirmedCount = contourCount;
                    sewn = sewPlanarBoundaryFaces(assembly, sewTolerance, seamInspection.partition,
                        seamInspection.sewingError, cancelled, &seamInspection, false, true);
                    markStepEdgeFusions(seamInspection, fusions);
                    automatic.faces = std::move(assembly.faces);
                    prepared = true;
                });
            } catch (const Standard_Failure& failure) {
                seamInspection.sewingError = failure.what();
            }
            if (cancelled && cancelled()) return false;
            const auto applySeamEvidence = [&](BrepInspectionAttempt& attempt) {
                attempt.automaticPlanarFaceCount = contourCount;
                for (const auto& edge : seamInspection.edges) {
                    using Kind = BrepStepEdge::Kind;
                    if (edge.kind == Kind::Shared || edge.kind == Kind::Fused) ++attempt.sewnContourEdgeCount;
                    if (edge.kind == Kind::Fused) attempt.fusedContourEdges.push_back(edge.pointsMm);
                    if (edge.kind == Kind::Free) attempt.openContourEdges.push_back(edge.pointsMm);
                }
            };
            std::unordered_set<PatchId> covered;
            for (auto& face : automatic.faces) {
                covered.insert(*face.patchId);
                face.contourShape = face.shape;
            }
            auto sewingAttempt = prepareAttempt(automatic, sewTolerance);
            sewingAttempt->contourSewing = true;
            applySeamEvidence(*sewingAttempt);
            const auto coveredPlane = [&](const auto& face) {
                return face.kind == BrepCuttingFace::Kind::Plane && face.patchId && covered.count(*face.patchId);
            };
            const bool allCovered = std::all_of(geometry.faces.begin(), geometry.faces.end(), coveredPlane);
            sewingAttempt->error = seamInspection.sewingError;
            if (prepared && !sewn.IsNull() && allCovered) {
                output.quality = {};
                output.quality.regularHoleToolCount = geometry.holeTools.size();
                sewingAttempt->holeToolCount = geometry.holeTools.size();
                if (inspection) sewingAttempt->holeTools = geometry.holeTools;
                try {
                    error.clear();
                    if (finishSolid(sewn, geometry, sewTolerance, options, error, output.diagnostics, *sewingAttempt)) {
                        sewingAttempt->stage = BrepInspectionAttempt::Stage::Finished;
                        if (options.collectDepthEvidence) sewingAttempt->depthCandidate = sewn;
                        if (checkSolid(sewn, observations, tolerance, options, output.quality, error, cancelled))
                            return acceptSolid(std::move(sewn), *sewingAttempt);
                    }
                    sewingAttempt->error = error;
                } catch (const Standard_Failure& failure) {
                    sewingAttempt->error = failure.what();
                }
            } else if (sewingAttempt->error.empty()) {
                sewingAttempt->error = sewn.IsNull()
                    ? "Automatic planar contours produced " + std::to_string(seamInspection.openShells) + " open shells and " +
                        std::to_string(seamInspection.closedShells) + " closed shells"
                    : "The sewn planar shell does not cover all observed cutting surfaces";
            }
            noteFailure(*sewingAttempt);
            if (cancelled && cancelled()) return false;
            if (prepared) {
                const auto planarCount = automatic.faces.size();
                automatic.holeTools = geometry.holeTools;
                for (const auto& face : geometry.faces)
                    if (!coveredPlane(face)) automatic.faces.push_back(face);
                const double fuzzy = std::clamp(base, Precision::Confusion(), fuzzyLimit);
                auto attempt = prepareAttempt(automatic, fuzzy);
                applySeamEvidence(*attempt);
                auto solid = runAttempt(automatic, *attempt);
                if (!solid.IsNull()) return acceptSolid(std::move(solid), *attempt);
                noteFailure(*attempt);
                if (cancelled && cancelled()) return false;

                auto extensions = diagnostics::profileStage("brep.local_contour_extensions", [&] {
                    CuttingGeometry planar;
                    planar.faces.assign(automatic.faces.begin(), automatic.faces.begin() + planarCount);
                    PointIndex originalSamples;
                    if (&observations != &points) {
                        originalSamples.reserve(observations.size());
                        for (const auto& sample : observations.points()) originalSamples.emplace(sample.id, &sample);
                    }
                    LocalContourSupport support;
                    for (const auto& patch : regularized.patches) {
                        if (cancelled && cancelled()) return LocalContourExtensions{};
                        if (!covered.count(patch.id)) continue;
                        auto raw = std::make_shared<std::vector<PointSample>>();
                        raw->reserve(patch.supportPointIds.size());
                        for (const auto id : patch.supportPointIds) {
                            const auto found = originalSamples.find(id);
                            raw->push_back(found == originalSamples.end() ? *samples.at(id) : *found->second);
                        }
                        support.emplace(patch.id, std::move(raw));
                    }
                    std::vector<std::array<PatchId, 2>> related;
                    for (const auto& relation : regularized.relations)
                        if (relation.kind == SurfaceRelationKind::Adjacent || relation.kind == SurfaceRelationKind::Intersect)
                            related.push_back({relation.first, relation.second});
                    const double limit = wall.patches ? .35 * wall.distanceMm : std::numeric_limits<double>::infinity();
                    return extendLocalContours(planar, support, related, tolerance, fuzzy, limit, cancelled);
                });
                if (cancelled && cancelled()) return false;
                if (!extensions.faces.empty()) {
                    automatic.faces.insert(automatic.faces.end(), extensions.faces.begin(), extensions.faces.end());
                    auto trial = prepareAttempt(automatic, fuzzy);
                    applySeamEvidence(*trial);
                    trial->localContacts = std::move(extensions.contacts);
                    trial->unsupportedLocalContacts = extensions.unsupported;
                    trial->ambiguousLocalContacts = extensions.ambiguous;
                    solid = runAttempt(automatic, *trial);
                    if (cancelled && cancelled()) return false;
                    if (!solid.IsNull()) {
                        if (std::any_of(trial->cuttingFaceEvidence.begin(), trial->cuttingFaceEvidence.end(), [](const auto& face) {
                                return face.localContourExtension && face.sharedFaceCount > 0;
                            })) return acceptSolid(std::move(solid), *trial);
                        trial->error = "Local contour extensions did not form shared cell faces";
                    }
                    noteFailure(*trial);
                } else {
                    attempt->unsupportedLocalContacts = extensions.unsupported;
                    attempt->ambiguousLocalContacts = extensions.ambiguous;
                }
            }
            if (cancelled && cancelled()) return false;
        }
        for (int mode = 0; mode < 2; ++mode) {
            double lastFuzzy = 0;
            bool triedLocalRepair = false;
            bool triedTangentRepair = false;
            std::optional<CuttingGeometry> contourGeometry;
            if (std::any_of(geometry.faces.begin(), geometry.faces.end(),
                    [](const auto& face) { return !face.contourShape.IsNull(); })) {
                contourGeometry = geometry;
                for (auto& face : contourGeometry->faces)
                    if (!face.contourShape.IsNull()) face.shape = face.contourShape;
            }
            for (const double multiplier : {1.0, 5.0, 10.0}) {
                if (cancelled && cancelled()) return false;
                const double fuzzy = std::clamp(multiplier * base, Precision::Confusion(), fuzzyLimit);
                if (fuzzy == lastFuzzy) break;
                lastFuzzy = fuzzy;
                std::shared_ptr<BrepInspectionAttempt> attempt;
                TopoDS_Solid solid;
                if (contourGeometry) {
                    auto trial = prepareAttempt(*contourGeometry, fuzzy);
                    solid = runAttempt(*contourGeometry, *trial);
                    if (cancelled && cancelled()) return false;
                    const bool contoursFormedCells = std::all_of(trial->cuttingFaceEvidence.begin(),
                        trial->cuttingFaceEvidence.end(),
                        [](const auto& face) { return !face.trimmedToObservedContour || face.sharedFaceCount > 0; });
                    if (!solid.IsNull() && contoursFormedCells) {
                        output.diagnostics.push_back("Partitioned with cutters trimmed to observed planar contours");
                        geometry = std::move(*contourGeometry);
                        attempt = std::move(trial);
                    } else {
                        if (!solid.IsNull()) trial->error = "Observed contour cutters did not form shared cell faces";
                        noteFailure(*trial);
                        output.diagnostics.push_back("Retrying with the original planar cutters");
                    }
                    contourGeometry.reset();
                }
                if (!attempt) {
                    attempt = prepareAttempt(geometry, fuzzy);
                    solid = runAttempt(geometry, *attempt);
                }
                if (cancelled && cancelled()) return false;
                if (solid.IsNull()) noteFailure(*attempt);

                if (!triedLocalRepair && attempt->stage >= BrepInspectionAttempt::Stage::Classified) {
                    if (const auto repair = repairThinCell(geometry, *attempt, tolerance)) {
                        triedLocalRepair = true;
                        auto repairedAttempt = prepareAttempt(repair->geometry, fuzzy);
                        repairedAttempt->repairOfAttempt = attempt->number;
                        repairedAttempt->repairedCuttingFaces = repair->cutters;
                        auto baseline = std::move(output.quality);
                        const auto baselineError = error;
                        auto repairedSolid = runAttempt(repair->geometry, *repairedAttempt);
                        if (cancelled && cancelled()) return false;
                        const bool acceptable = solid.IsNull() ||
                            (output.quality.p95ErrorMm <= baseline.p95ErrorMm + .1 * tolerance &&
                             output.quality.rmsErrorMm <= baseline.rmsErrorMm + .1 * tolerance &&
                             std::abs(output.quality.volumeMm3 - baseline.volumeMm3) <= 1.5 * repair->cellVolumeMm3);
                        if (!repairedSolid.IsNull() && acceptable) {
                            output.diagnostics.push_back("Merged near-duplicate planar cutting faces " +
                                std::to_string(repair->cutters[0]) + " and " + std::to_string(repair->cutters[1]));
                            attempt = std::move(repairedAttempt);
                            solid = std::move(repairedSolid);
                        } else {
                            if (!repairedSolid.IsNull())
                                repairedAttempt->error = "Local repair exceeded the baseline distance or volume budget";
                            noteFailure(*repairedAttempt);
                            output.quality = std::move(baseline);
                            error = baselineError;
                        }
                    }
                }

                if (solid.IsNull() && !triedTangentRepair) {
                    std::vector<BrepTangentAdjustment> adjusted;
                    if (const auto tangent = alignTangentCylinders(geometry, regularized, samples, *attempt,
                            spacing, tolerance, adjusted)) {
                        triedTangentRepair = true;
                        auto tangentAttempt = prepareAttempt(*tangent, fuzzy);
                        tangentAttempt->repairOfAttempt = attempt->number;
                        tangentAttempt->tangentAdjustments = std::move(adjusted);
                        auto baseline = std::move(output.quality);
                        const auto baselineError = error;
                        solid = runAttempt(*tangent, *tangentAttempt);
                        if (cancelled && cancelled()) return false;
                        if (solid.IsNull()) {
                            noteFailure(*tangentAttempt);
                            output.quality = std::move(baseline);
                            error = baselineError;
                        } else {
                            output.diagnostics.push_back("Repartitioned after aligning nearly tangent cylindrical cutters");
                            attempt = std::move(tangentAttempt);
                        }
                    }
                }

                if (!solid.IsNull()) return acceptSolid(std::move(solid), *attempt);
                if (output.quality.scoredPointCount) break;
            }
            if (geometry.holeTools.empty()) break;
            auto partitionOptions = options;
            partitionOptions.separateRegularHoles = false;
            output.diagnostics.push_back("Retrying with the regular hole walls included in CellsBuilder");
            geometry = makeCuttingGeometry(points, regularized, samples, tree, spacing, tolerance,
                                           partitionOptions, output, cancelled);
        }
    } catch (const Standard_Failure& failure) {
        error = failure.what();
    }
    return false;
}
} // namespace reconstruction
