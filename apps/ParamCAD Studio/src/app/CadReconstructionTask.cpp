#include "app/CadReconstructionTask.h"
#include "app/BrepDepthEvidence.h"
#include <QJsonDocument>
#include <QCoreApplication>
#include "io/PointCloudAdapter.h"
#include "io/ReconstructionCache.h"
#include <modeling/ModelingCore.h>
#include <reconstruction/data/StageProfile.h>
#include <reconstruction/modeling/ModelingAdapter.h>
#include <reconstruction/parts/ProjectionSettings.h>
#include <reconstruction/recognition/RecognitionAnalysisOptions.h>
#include <reconstruction/settings/ModuleConfig.h>
#include <reconstruction/surface/SurfaceOwnership.h>
#include <reconstruction/surface/SurfaceSupportValidation.h>

#include <BRepBuilderAPI_Copy.hxx>

#include <QElapsedTimer>
#include <QJsonArray>
#include <QPointer>
#include <QScopeGuard>
#include <QThread>
#include <QTimer>

#include <algorithm>
#include <exception>
#include <iterator>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>

namespace {
using Stage = CadReconstructionTask::Stage;
struct CadWork {
    PlyCloud cloud;
    reconstruction::LengthUnit unit;
    std::vector<reconstruction::TemplateHint> hints;
    double sourceTolerance;
    std::optional<reconstruction::SurfaceAnalysisResult> analysis;
    std::vector<reconstruction::SurfaceRelationHint> relations;
    bool projectionFallback;
    bool specializedRecovery;
    std::optional<reconstruction::ProjectionExtrusionOptions> projectionOptions;
    bool prepareSurfacePreview;
    bool legacyAssembly;
    std::optional<reconstruction::BrepClosureOptions> brepOptions;
    QString sourceCloudPath;
};

void prepareSourceSurfacePreview(const reconstruction::PointStore& source, double supportRadius,
    bool useSourceNormals, CadReconstructionResult& result, const std::function<bool()>& cancelled,
    ReconstructionCache& cache) {
    if (result.analysis.sourceValidatedSurfaces.empty() || cancelled()) return;
    const auto key = cache.previewKey(source, result.analysis, supportRadius, useSourceNormals);
    reconstruction::SurfaceAnalysisResult restored;
    if (cache.readPreview(key, restored)) {
        result.sourceSurfacePreview = std::move(restored);
        return;
    }
    const reconstruction::diagnostics::StageProfile profile("cad.source_surface_preview", source.size());
    reconstruction::SurfaceAnalysisResult indexed, ownedIndex;
    reconstruction::SurfaceOwnershipResult owned;
    std::string error;
    const double tolerance = result.analysis.options.detection.plane.distanceThreshold;
    const reconstruction::SurfaceOwnershipOptions options{tolerance, std::max(supportRadius, 4 * tolerance),
                                                          useSourceNormals};
    if (reconstruction::indexValidatedSourceSurfaces(source, result.analysis, indexed, error) &&
        reconstruction::resolveSurfaceOwnership(source, indexed, options, owned, error, cancelled) &&
        reconstruction::indexSurfacePatches(source, owned.surfaces, indexed.options, ownedIndex, error)) {
        ownedIndex.supportProposalIds.reserve(owned.surfaces.size());
        for (const auto& evidence : owned.surfaces)
            ownedIndex.supportProposalIds.push_back(std::visit([](const auto& surface) { return surface.id; }, evidence));
        ownedIndex.supportValidation = std::move(owned.finalSupportValidation);
        cache.writePreview(key, ownedIndex);
        result.sourceSurfacePreview = std::move(ownedIndex);
    } else if (!cancelled()) {
        result.sourceSurfacePreviewError = QString::fromStdString(error);
    }
}

void runCadWork(const CadWork& input, CadReconstructionResult& result,
    const std::function<bool()>& cancelled, const std::function<void(Stage)>& stageChanged,
    const reconstruction::GuidedRecognitionProgress& progress) {
    const auto& [cloud, unit, hints, sourceTolerance, analysis, relations, projectionFallback, specializedRecovery,
                 projectionOptions, shouldPrepareSurfacePreview, legacyAssembly, brepOptions, sourceCloudPath] = input;
    using reconstruction::diagnostics::profileStage;
    const reconstruction::diagnostics::StageProfile workerProfile("cad.worker", cloud.positions.size());
    if (cancelled()) return;
    ReconstructionCache cache(cancelled);
    const auto recordCache = qScopeGuard([&] { result.cache = cache.report(); });
    reconstruction::RecognitionSettings recognitionSettings;
    reconstruction::AssemblySettings assemblySettings;
    try {
        recognitionSettings = reconstruction::loadRecognitionSettings();
        if (legacyAssembly) assemblySettings = reconstruction::loadAssemblySettings();
    } catch (const std::exception& error) {
        result.outcome = CadReconstructionResult::Outcome::Failed;
        result.error = QString::fromUtf8(error.what());
        return;
    }
    const reconstruction::ObservationSnapshot source(PointCloudAdapter::toPointStore(cloud, unit));
    result.skippedInvalidObservations = cloud.positions.size() - source.observations().size();
    if (cancelled()) return;
    reconstruction::PointStore points({}, unit);
    std::string failure;
    auto preprocessing = PointCloudAdapter::preprocessingOptionsFor(cloud);
    // Keep every manual observation identifiable through preprocessing.
    for (const auto& hint : hints)
        preprocessing.protectedPointIds.insert(preprocessing.protectedPointIds.end(),
                                               hint.points.begin(), hint.points.end());
    if (!cache.preprocess(source, preprocessing, points, result.preprocessing, failure)) {
        result.outcome = CadReconstructionResult::Outcome::PreprocessingFailed;
        result.error = QString::fromStdString(failure);
        return;
    }
    result.preprocessingComplete = true;
    if (cancelled()) return;
    result.branch = hints.empty() ? CadReconstructionResult::Branch::Conventional
                                  : CadReconstructionResult::Branch::Guided;
    stageChanged(hints.empty() ? Stage::Recognizing : Stage::FittingTemplates);
    auto planes=PointCloudAdapter::planeOptionsFor(points);
    auto cylinders=PointCloudAdapter::cylinderOptionsFor(points);
    if(sourceTolerance > 0) {
        planes.distanceThreshold=cylinders.distanceThreshold=
            sourceTolerance*result.preprocessing.appliedScaleToMillimeters;
    }
    const auto& recoverySource = source.observations();
    const auto preparePreview = [&] {
        if (!shouldPrepareSurfacePreview) return;
        prepareSourceSurfacePreview(recoverySource, 3 * preprocessing.voxelSize * source.sourceToWorkingScale(),
            cloud.normals.size() == cloud.positions.size(), result, cancelled, cache);
    };
    if (brepOptions) {
        result.branch = CadReconstructionResult::Branch::ClosedBrep;
        stageChanged(Stage::Recognizing);
        auto options = reconstruction::recognitionAnalysisOptions(points, planes, cylinders,
                                                                   recognitionSettings.analysis);
        // Competing families share one RANSAC pass. Independent passes can
        // cover a freeform patch with many overlapping analytic approximations.
        options.independentFamilies = false;
        result.analysisReused = analysis && reconstruction::analysisMatches(points, *analysis) &&
            reconstruction::analysisSettingsMatch(analysis->options, options);
        bool analyzed = true;
        if (result.analysisReused) {
            result.analysis = *analysis;
            reconstruction::reportSurfaceAnalysis(result.analysis, progress.surfaces);
        } else {
            analyzed = cache.analyze(points, options, result.analysis, failure, progress.surfaces);
        }
        if (cancelled()) return;
        if (analyzed && !relations.empty())
            analyzed = reconstruction::applySurfaceRelationHints(points, relations, result.analysis, failure);
        if (analyzed) {
            stageChanged(Stage::ClosingBrep);
            auto& closed = result.closedBrep.emplace();
            auto closure = *brepOptions;
            const auto manifest = structuredDepthManifest(sourceCloudPath, unit);
            closure.collectDepthEvidence = !manifest.isEmpty();
            const bool accepted = profileStage("cad.closed_brep", [&] {
                return reconstruction::reconstructClosedBrep(points, result.analysis, closure, closed,
                                                              failure, &recoverySource, cancelled);
            });
            if (closure.collectDepthEvidence && !cancelled())
                inspectBrepDepth(manifest, points, result.analysis, closed, cancelled);
            if (accepted) {
                result.outcome = CadReconstructionResult::Outcome::Success;
                return;
            }
        }
        if (cancelled()) return;
        result.outcome = CadReconstructionResult::Outcome::Unsupported;
        result.error = QString::fromStdString(failure);
        preparePreview();
        return;
    }
    reconstruction::GuidedSolidResult guided;
    const bool recognized = profileStage("cad.recognize", [&] {
        if (legacyAssembly) return false;
        return cache.recognize(points, recoverySource, planes, cylinders, hints, relations,
            recognitionSettings, analysis ? &*analysis : nullptr, guided, failure, progress);
    });
    if(cancelled())return;
    if (legacyAssembly) {
        stageChanged(Stage::SeparatingParts);
        reconstruction::AssemblyOptions options = assemblySettings;
        options.enableSpecializedRecovery &= specializedRecovery;
        options.projectionOptions = projectionOptions;
        if (!projectionFallback) options.maximumProjectionParts = 0;
        // The decomposition estimates local noise independently of the
        // coarse, whole-cloud detection tolerance.
        result.assembly.emplace();std::string decompositionError;
        const bool separatedOk = cache.assemble(recoverySource, options, *result.assembly, decompositionError);
        if (cancelled()) return;
        if (separatedOk) {
            result.branch = CadReconstructionResult::Branch::Assembly;
            const auto& separated = result.assembly->candidate;
            if(!separated.profileBodies.empty() || !separated.curvedSolids.empty() ||
               !separated.projectionPrograms.empty()) {
                result.partialAssembly = !result.assembly->unassignedPointIds.empty() ||
                    std::any_of(result.assembly->parts.begin(), result.assembly->parts.end(), [](const auto& part) {
                        return part.status == "closed_circular_slab_inferred_contact" ||
                            part.status == "closed_inferred_extrusion" ||
                            part.status == "closed_inferred_recess" || !part.closed;
                    });
                result.candidate=separated;result.analysis=std::move(guided.analysis);
                result.analysisReused=guided.analysisReused;
                result.outcome=CadReconstructionResult::Outcome::Success;return;
            }
            result.analysis=std::move(guided.analysis);
            result.analysisReused=guided.analysisReused;
            result.outcome=CadReconstructionResult::Outcome::Unsupported;
            const bool matchedRecess = std::any_of(result.assembly->parts.begin(), result.assembly->parts.end(),
                [](const auto& part) { return part.status == "open_matched_recess"; });
            if (matchedRecess) {
                result.error = QCoreApplication::translate("CadReconstructionTask",
                    "已匹配孔口与孔底轮廓。生成盲孔需要可验证的宿主实体。");
            } else {
                result.error = QCoreApplication::translate("CadReconstructionTask",
                    "分离出 %1 个候选，但没有验证闭合的实体").arg(result.assembly->parts.size());
            }
            preparePreview();
            return;
        }
        failure = std::move(decompositionError);
    }
    if (!recognized) {
        result.analysis=std::move(guided.analysis);
        result.analysisReused=guided.analysisReused;
        result.outcome = CadReconstructionResult::Outcome::Unsupported;
        result.failedRegionId = guided.failedRegionId;
        result.error = QString::fromStdString(failure);
        preparePreview();
        return;
    }
    result.candidate=std::move(guided.candidate);
    result.partialAssembly = !result.candidate.unresolvedPointIds.empty();
    result.analysis=std::move(guided.analysis);
    result.analysisReused=guided.analysisReused;
    result.templateFits=std::move(guided.fits);
    result.outcome = CadReconstructionResult::Outcome::Success;
}
} // namespace

namespace {
template<class Value>
QJsonValue optionalNumber(const std::optional<Value>& value)
{
    if (!value) return QJsonValue::Null;
    if constexpr (std::is_integral_v<Value>) return qint64(*value);
    else return *value;
}

template<class Value>
QJsonValue optionalPair(const std::optional<std::array<Value, 2>>& value)
{
    if (!value) return QJsonValue::Null;
    return QJsonArray{qint64((*value)[0]), qint64((*value)[1])};
}

QJsonObject thinCellReport(const reconstruction::BrepThinCellEvidence& evidence)
{
    constexpr std::array statuses{"uncertain", "separate_surfaces", "duplicate_planes"};
    QJsonObject report{{"status", statuses[std::size_t(evidence.status)]},
        {"characteristic_thickness_mm", evidence.characteristicThicknessMm},
        {"threshold_mm", evidence.thresholdMm}, {"cutting_face_ids", optionalPair(evidence.cuttingFaces)},
        {"preferred_cutting_face_id", optionalNumber(evidence.preferredCuttingFace)}};
    if (evidence.planeGapMm) {
        report["plane_gap_mm"] = *evidence.planeGapMm;
        report["combined_fit_residual_mm"] = optionalNumber(evidence.combinedFitResidualMm);
        if (evidence.combinedFitResidualMm && *evidence.combinedFitResidualMm > 1e-9)
            report["gap_to_fit_residual_ratio"] = *evidence.planeGapMm / *evidence.combinedFitResidualMm;
        report["shared_observation_fraction"] = evidence.sharedObservationFraction;
        report["exclusive_observation_fractions"] = QJsonArray{
            evidence.exclusiveObservationFractions[0], evidence.exclusiveObservationFractions[1]};
    }
    return report;
}

QJsonObject closureAttemptReport(const reconstruction::BrepInspectionAttempt& attempt)
{
    constexpr std::array stages{"cutting_faces", "partitioned", "classified", "merged", "finished", "validated"};
    constexpr std::array labels{"unclassified", "inside", "outside", "exterior_anchor"};
    constexpr std::array kinds{"plane", "cylinder", "cone", "sphere", "torus", "freeform"};
    QJsonArray warnings, cutters, cells, faces, tangentAdjustments, localContacts;
    const auto contourEdges = [](const auto& edges) {
        QJsonArray result;
        for (const auto& edge : edges) {
            QJsonArray samples;
            for (const auto p : edge) samples.append(QJsonArray{p.x, p.y, p.z});
            result.append(samples);
        }
        return result;
    };
    for (const auto& warning : attempt.warnings)
        warnings.append(QJsonObject{{"operation", QString::fromStdString(warning.operation)},
                                    {"message", QString::fromStdString(warning.message).trimmed()}});
    for (const auto& face : attempt.cuttingFaceEvidence)
        cutters.append(QJsonObject{{"id", qint64(cutters.size() + 1)}, {"kind", kinds[std::size_t(face.kind)]},
            {"patch_id", optionalNumber(face.patchId)}, {"solid_face_count", qint64(face.solidFaceCount)},
            {"merged_patch_id", optionalNumber(face.mergedPatchId)},
            {"trimmed_to_observed_contour", face.trimmedToObservedContour},
            {"local_contour_extension", face.localContourExtension},
            {"shared_face_count", qint64(face.sharedFaceCount)}});
    for (const auto& contact : attempt.localContacts) {
        QJsonArray segment;
        for (const auto point : contact.segmentMm) segment.append(QJsonArray{point.x, point.y, point.z});
        localContacts.append(QJsonObject{
            {"kind", contact.kind == reconstruction::BrepLocalContact::Kind::EdgeToEdge ? "edge_to_edge" : "edge_to_face"},
            {"patch_ids", QJsonArray{qint64(contact.patches[0]), qint64(contact.patches[1])}},
            {"segment_mm", segment}, {"extension_mm", QJsonArray{contact.extensionMm[0], contact.extensionMm[1]}}});
    }
    qint64 thinCount = 0;
    for (const auto& cell : attempt.cells) {
        QJsonObject row{{"id", qint64(cells.size() + 1)}, {"label", labels[std::size_t(cell.label)]},
            {"volume_mm3", cell.volumeMm3}, {"observed_wall_crossings", optionalNumber(cell.observedWallCrossings)},
            {"interior_sample_count", qint64(cell.interiorSampleCount)},
            {"normal_vote_sample_count", qint64(cell.normalVoteSampleCount)},
            {"normal_vote", optionalNumber(cell.normalVote)}, {"inside_evidence", optionalNumber(cell.insideEvidence)}};
        if (cell.thinCell) {
            row["thin_cell"] = thinCellReport(*cell.thinCell);
            ++thinCount;
        }
        cells.append(row);
    }
    for (const auto& face : attempt.sharedFaces) {
        QJsonArray sources;
        for (const auto id : face.cuttingFaces) sources.append(qint64(id));
        faces.append(QJsonObject{{"id", qint64(faces.size() + 1)}, {"first_cell", qint64(face.firstCell)},
            {"second_cell", qint64(face.secondCell)}, {"cutting_face_ids", sources}, {"area_mm2", face.areaMm2},
            {"support_fraction", optionalNumber(face.support)}, {"observed_wall", face.observedWall},
            {"point_support_fraction", optionalNumber(face.pointSupport)},
            {"point_support_inside_contour_fraction", optionalNumber(face.pointSupportInsideContour)}});
    }
    for (const auto& adjustment : attempt.tangentAdjustments)
        tangentAdjustments.append(QJsonObject{{"cutting_face_id", qint64(adjustment.cuttingFace)},
            {"reference_cutting_face_id", qint64(adjustment.referenceCuttingFace)},
            {"radius_increase_mm", adjustment.radiusIncreaseMm}});
    return {{"number", qint64(attempt.number)}, {"stage", stages[std::size_t(attempt.stage)]},
        {"method", attempt.contourSewing ? "contour_sewing" : "cell_partition"},
        {"confirmed_planar_face_count", qint64(attempt.contourFaceCount)},
        {"automatic_planar_face_count", qint64(attempt.automaticPlanarFaceCount)},
        {"sewn_contour_edge_count", qint64(attempt.sewnContourEdgeCount)},
        {"fused_contour_edges_mm", contourEdges(attempt.fusedContourEdges)},
        {"local_contour_contacts", localContacts},
        {"unsupported_local_contacts", qint64(attempt.unsupportedLocalContacts)},
        {"ambiguous_local_contacts", qint64(attempt.ambiguousLocalContacts)},
        {"inferred_side_face_count", qint64(attempt.inferredSideFaceCount)},
        {"edge_paired_side_face_count", qint64(attempt.inferredEdgeSideFaceCount)},
        {"open_contour_edges_mm", contourEdges(attempt.openContourEdges)},
        {"fuzzy_tolerance_mm", attempt.fuzzyToleranceMm}, {"error", QString::fromStdString(attempt.error)},
        {"fuzzy_limit_mm", attempt.fuzzyLimitMm}, {"wall_limit_patch_ids", optionalPair(attempt.wallLimitPatches)},
        {"thin_cell_count", thinCount}, {"repair_of_attempt", optionalNumber(attempt.repairOfAttempt)},
        {"repaired_cutting_face_ids", optionalPair(attempt.repairedCuttingFaces)},
        {"tangent_adjustments", tangentAdjustments},
        {"warnings", warnings}, {"hole_tool_count", qint64(attempt.holeToolCount)},
        {"exterior_anchor_count", qint64(attempt.exteriorAnchorCount)},
        {"cell_component_count", qint64(attempt.cellComponentCount)},
        {"inside_component_count", qint64(attempt.insideComponentCount)},
        {"unowned_face_count", qint64(attempt.unownedFaceCount)},
        {"single_owner_face_count", qint64(attempt.singleOwnerFaceCount)},
        {"multi_owner_face_count", qint64(attempt.multiOwnerFaceCount)},
        {"cutting_faces", cutters}, {"cells", cells}, {"shared_faces", faces}};
}

QJsonObject surfaceCoverageReport(const reconstruction::BrepSurfaceCoverage& coverage, bool includeDetails)
{
    QJsonObject report{{"search_radius_mm", coverage.searchRadiusMm},
        {"normal_offset_tolerance_mm", coverage.normalOffsetToleranceMm}, {"surface_area_mm2", coverage.surfaceAreaMm2},
        {"covered_area_mm2", coverage.coveredAreaMm2}, {"uncovered_area_mm2", coverage.uncoveredAreaMm2},
        {"unmeasured_area_mm2", coverage.unmeasuredAreaMm2},
        {"covered_area_fraction", coverage.surfaceAreaMm2 > 0
            ? QJsonValue(coverage.coveredAreaMm2 / coverage.surfaceAreaMm2) : QJsonValue(QJsonValue::Null)}};
    if (includeDetails) {
        QJsonArray faces;
        for (const auto& face : coverage.faces) {
            const auto fraction = face.sampleCount
                ? std::optional<double>(double(face.coveredSampleCount) / face.sampleCount) : std::nullopt;
            faces.append(QJsonObject{{"id", qint64(faces.size() + 1)}, {"area_mm2", face.areaMm2},
                {"sample_count", qint64(face.sampleCount)}, {"covered_sample_count", qint64(face.coveredSampleCount)},
                {"covered_fraction", optionalNumber(fraction)}});
        }
        report["faces"] = faces;
    }
    return report;
}
} // namespace

QJsonObject closedBrepReport(const reconstruction::ClosedBrepResult& result, bool includeDetails)
{
    const auto& q = result.quality;
    QJsonArray diagnostics;
    for (const auto& message : result.diagnostics) diagnostics.append(QString::fromStdString(message));
    QJsonObject report{{"valid_topology", q.isValidTopology}, {"free_edge_count", q.freeEdgeCount},
        {"volume_mm3", q.volumeMm3}, {"rms_error_mm", q.rmsErrorMm}, {"p95_error_mm", q.p95ErrorMm},
        {"scored_point_count", qint64(q.scoredPointCount)}, {"sub_solid_count", qint64(q.subSolidCount)},
        {"inside_solid_count", qint64(q.insideSolidCount)}, {"regular_hole_tool_count", qint64(q.regularHoleToolCount)},
        {"freeform_face_count", qint64(q.freeformFaceCount)}, {"diagnostics", diagnostics},
        {"preferred_attempt", result.preferredAttempt
            ? QJsonValue(qint64(result.preferredAttempt)) : QJsonValue(QJsonValue::Null)},
        {"surface_coverage", q.surfaceCoverage
            ? QJsonValue(surfaceCoverageReport(*q.surfaceCoverage, includeDetails)) : QJsonValue(QJsonValue::Null)}};
    if (!result.depthReportJson.empty()) {
        const auto depth = QJsonDocument::fromJson(QByteArray::fromStdString(result.depthReportJson)).object();
        report["structured_light_depth"] = includeDetails ? depth :
            QJsonObject{{"status", depth["status"]}, {"summary", depth["summary"]}};
    }
    if (includeDetails) {
        QJsonArray attempts;
        for (const auto& attempt : result.attempts) attempts.append(closureAttemptReport(*attempt));
        report["attempts"] = attempts;
    }
    return report;
}

CadReconstructionTask::CadReconstructionTask(QObject* parent)
    : QObject(parent)
{
}

CadReconstructionTask::~CadReconstructionTask()
{
    // The geometry routines cannot be interrupted mid-call. Stop at the next
    // stage boundary and join before QObject removes queued callbacks.
    if (m_thread) {
        m_cancelled->store(true);
        disconnect(m_thread, nullptr, this, nullptr);
        m_thread->requestInterruption();
        m_thread->wait();
    }
}

bool CadReconstructionTask::isRunning() const noexcept { return m_running; }

bool CadReconstructionTask::isCancellationRequested() const noexcept
{
    return m_running && m_cancelled && m_cancelled->load();
}

void CadReconstructionTask::cancel()
{
    if (!m_running || m_cancelled->exchange(true)) return;
    emit stageChanged(Stage::Cancelling);
}

bool CadReconstructionTask::start(PlyCloud cloud, reconstruction::LengthUnit unit,
    std::vector<reconstruction::TemplateHint> hints, double sourceTolerance,
    std::optional<reconstruction::SurfaceAnalysisResult> analysis,
    std::vector<reconstruction::SurfaceRelationHint> relations, bool projectionFallback, bool specializedRecovery,
    std::optional<reconstruction::ProjectionExtrusionOptions> projectionOptions, bool prepareSurfacePreview,
    bool legacyAssembly, PreviewMesher previewMesher, std::optional<reconstruction::BrepClosureOptions> brepOptions, QString sourceCloudPath)
{
    const bool livePreview = previewMesher && !legacyAssembly;
    return startWork([input = CadWork{std::move(cloud), unit, std::move(hints), sourceTolerance,
            std::move(analysis), std::move(relations), projectionFallback, specializedRecovery,
            std::move(projectionOptions), prepareSurfacePreview, legacyAssembly, std::move(brepOptions), std::move(sourceCloudPath)},
            mesher = std::move(previewMesher)]
            (auto& result, const auto& cancelled, const auto& reportStage, const ReportPreview& reportPreview) {
        reconstruction::GuidedRecognitionProgress progress;
        if (reportPreview) {
            const double scale = reconstruction::millimetersPerUnit(input.unit).value_or(1.0);
            progress.surfaces.reset = [&] {
                CadReconstructionPreview preview;
                preview.resetSurfaces = true;
                reportPreview(std::move(preview));
            };
            progress.surfaces.patch = [&](const auto& evidence, const auto& ids, const auto* footprint) {
                if (cancelled()) return;
                try {
                    if (auto mesh = mesher(input.cloud, scale, evidence, ids, footprint)) {
                        CadReconstructionPreview preview;
                        preview.surfaces.push_back(std::move(mesh));
                        reportPreview(std::move(preview));
                    }
                } catch (...) {
                    // A display mesh is optional for the recognition result.
                }
            };
            progress.solid = [&](const TopoDS_Shape& shape) {
                if (cancelled()) return;
                try {
                    CadReconstructionPreview preview;
                    // The viewport tessellates this copy while scoring uses the original.
                    preview.solid = shape.IsNull() ? TopoDS_Shape{} : BRepBuilderAPI_Copy(shape).Shape();
                    reportPreview(std::move(preview));
                } catch (...) {
                    // A display shape is optional for the recognition result.
                }
            };
            progress.guidedSolid = [&](const reconstruction::CompoundCandidate& candidate) {
                if (cancelled()) return;
                try {
                    modeling::ModelingCore previewModel;
                    if (reconstruction::commitCompoundCandidate(candidate, previewModel).success)
                        progress.solid(previewModel.bodyShape());
                } catch (...) {
                    // A display shape is optional for the recognition result.
                }
            };
        }
        runCadWork(input, result, cancelled, reportStage, progress);
    }, Stage::Preprocessing, livePreview);
}

bool CadReconstructionTask::startProjection(PlyCloud cloud, reconstruction::LengthUnit unit,
                                            reconstruction::ProjectionPath path, bool inspectOnly,
                                            std::optional<reconstruction::ProjectionExtrusionOptions> projectionOptions)
{
    return startWork([cloud = std::move(cloud), unit, path, inspectOnly, injected = std::move(projectionOptions)]
                     (auto& result, const auto& cancelled, const auto&, const auto&) {
        QElapsedTimer timer;
        timer.start();
        auto& debug = result.projectionDebug.emplace();
        debug.path = path;
        debug.inspectOnly = inspectOnly;
        debug.sourceUnit = unit;
        debug.inputPoints = cloud.positions.size();
        const reconstruction::ObservationSnapshot source(PointCloudAdapter::toPointStore(cloud, unit));
        debug.validPoints = source.observations().size();
        auto options = injected ? *injected : reconstruction::loadProjectionOptions();
        options.retainRejectedProgram = true;
        options.path = path;
        options.collectSketchInputs = true;
        const bool accepted = inspectOnly
            ? reconstruction::inspectProjectionSketches(source.observations(), options, debug.fit, cancelled)
            : reconstruction::fitProjectionExtrusion(source.observations(), options, debug.fit, {}, cancelled);
        const auto& preview = accepted ? debug.fit.operations : debug.fit.rejectedOperations;
        if (!preview.empty() && !cancelled()) {
            modeling::ModelingCore model;
            std::string error;
            if (reconstruction::buildProjectionProgram(preview, model, error))
                debug.previewShape = model.bodyShape();
        }
        debug.elapsedMilliseconds = timer.elapsed();
        result.outcome = accepted ? CadReconstructionResult::Outcome::Success
                                  : CadReconstructionResult::Outcome::Unsupported;
        if (!accepted) result.error = QString::fromStdString(debug.fit.reason);
    }, Stage::Projecting);
}

bool CadReconstructionTask::startWork(Work work, Stage initialStage, bool livePreview)
{
    if (m_running) return false;
    auto result = std::make_shared<CadReconstructionResult>();
    auto cancelled = std::make_shared<std::atomic_bool>(false);
    m_cancelled = cancelled;
    m_running = true;
    QTimer* previewTimer = nullptr;
    ReportPreview reportPreview;
    std::function<void()> deliverPreview;
    if (livePreview) {
        struct PendingPreview {
            std::mutex mutex;
            CadReconstructionPreview update;
        };
        auto pending = std::make_shared<PendingPreview>();
        reportPreview = [pending, cancelled](CadReconstructionPreview preview) {
            if (cancelled->load()) return;
            const std::lock_guard<std::mutex> lock(pending->mutex);
            auto& update = pending->update;
            if (preview.resetSurfaces) {
                update.resetSurfaces = true;
                update.surfaces.clear();
            }
            update.surfaces.insert(update.surfaces.end(), std::make_move_iterator(preview.surfaces.begin()),
                std::make_move_iterator(preview.surfaces.end()));
            if (preview.solid) update.solid = std::move(preview.solid);
        };
        previewTimer = new QTimer(this);
        previewTimer->setInterval(50);
        deliverPreview = [this, pending, cancelled] {
            if (m_cancelled != cancelled || cancelled->load()) return;
            CadReconstructionPreview preview;
            {
                const std::lock_guard<std::mutex> lock(pending->mutex);
                preview = std::exchange(pending->update, {});
            }
            if (preview.resetSurfaces || !preview.surfaces.empty() || preview.solid)
                emit previewChanged(preview);
        };
        connect(previewTimer, &QTimer::timeout, this, deliverPreview);
    }
    m_thread = QThread::create([this, result, cancelled, work = std::move(work),
                               reportPreview = std::move(reportPreview)] {
        try {
            auto reportStage = [this, cancelled](Stage stage) {
                QMetaObject::invokeMethod(this, [this, cancelled, stage] {
                    if (m_running && m_cancelled == cancelled && !cancelled->load())
                        emit stageChanged(stage);
                }, Qt::QueuedConnection);
            };
            work(*result, [cancelled] { return cancelled->load(); }, reportStage, reportPreview);
        } catch (const std::exception& error) {
            result->outcome = CadReconstructionResult::Outcome::Failed;
            result->error = QString::fromUtf8(error.what());
        } catch (...) {
            result->outcome = CadReconstructionResult::Outcome::Failed;
            result->error = QCoreApplication::translate("CadReconstructionTask", "未知的 CAD 重建错误");
        }
    });
    auto* thread = m_thread;
    thread->setParent(this);
    connect(thread, &QThread::finished, this, [this, result, cancelled, previewTimer, deliverPreview] {
        if (previewTimer) {
            previewTimer->stop();
            previewTimer->deleteLater();
        }
        m_thread = nullptr;
        // Cancellation also wins if computation has finished but delivery is
        // still queued. Keep the job busy throughout the result handler.
        QPointer<CadReconstructionTask> guard(this);
        if (deliverPreview) deliverPreview();
        if (!guard) return;
        if (cancelled->load()) result->outcome = CadReconstructionResult::Outcome::Cancelled;
        emit finished(*result);
        if (!guard) return;
        m_running = false;
        emit runningChanged(false);
    });
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    emit runningChanged(true);
    if (!cancelled->load()) emit stageChanged(initialStage);
    if (previewTimer) previewTimer->start();
    thread->start();
    return true;
}
