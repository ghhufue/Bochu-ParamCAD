#include "app/BrepDepthEvidence.h"
#include "app/ProjectPaths.h"
#include <reconstruction/surface/SurfaceSupportValidation.h>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonDocument>
#include <QProcess>
#include <QTemporaryDir>
#include <unordered_map>

namespace {
using namespace reconstruction;
using Triangle = std::array<std::array<double, 3>, 3>;

QJsonObject jsonFile(const QString& path) {
    QFile file(path);
    return file.open(QIODevice::ReadOnly) ? QJsonDocument::fromJson(file.readAll()).object() : QJsonObject{};
}

// Binary triangles keep the temporary interchange small. Group ranges reference
// the same file for all stations. IDs are scoped to the stage and attempt.
struct Geometry {
    QFile data;
    QJsonArray groups;
    qint64 count = 0;
    explicit Geometry(const QString& path) : data(path) {
        if (!data.open(QIODevice::WriteOnly)) throw std::runtime_error("Cannot open diagnostic mesh");
    }
    void triangle(const Triangle& t) {
        static_assert(sizeof(Triangle) == 9 * sizeof(double));
        if (data.write(reinterpret_cast<const char*>(&t), sizeof(t)) != sizeof(t))
            throw std::runtime_error("Cannot write diagnostic mesh");
        ++count;
    }
    void group(qint64 start, QString stage, QJsonObject detail) {
        if (count == start) return;
        detail["stage"] = stage;
        detail["start"] = start;
        detail["count"] = count - start;
        groups.append(detail);
    }
    void face(const TopoDS_Face& face, double deflection) {
        BRepMesh_IncrementalMesh mesh(face, deflection);
        TopLoc_Location location;
        const auto triangles = BRep_Tool::Triangulation(face, location);
        if (triangles.IsNull()) throw std::runtime_error("Diagnostic face tessellation failed");
        for (int i = 1; i <= triangles->NbTriangles(); ++i) {
            Triangle t;
            for (int j = 0; j < 3; ++j) {
                const auto p = triangles->Node(triangles->Triangle(i).Value(j+1)).Transformed(location.Transformation());
                t[j] = {p.X(), p.Y(), p.Z()};
            }
            triangle(t);
        }
    }
};
QJsonObject geometryRequest(Geometry& mesh, const PointStore& points, const SurfaceAnalysisResult& analysis,
                            const ClosedBrepResult& result, const std::function<bool()>& cancelled) {
    std::unordered_map<PointId, const PointSample*> positions;
    for (const auto& p : points.points()) positions.emplace(p.id, &p);
    for (const auto& p : analysis.supplementalPoints) positions.emplace(p.id, &p);
    QJsonArray omitted;
    for (const auto& patch : analysis.patches) {
        if (cancelled()) return {};
        const auto& evidence = analysis.surfaces.at(patch.surfaceId - 1);
        std::vector<PointSample> support;
        support.reserve(patch.supportPointIds.size());
        for (const auto id : patch.supportPointIds) support.push_back(*positions.at(id));
        const auto domain = fittedInspectionDomain(evidence, support, analysis.options.supportMeshing);
        if (domain.triangles.empty()) {
            omitted.append(qint64(patch.id));
            continue;
        }
        const auto start = mesh.count;
        for (const auto& t : domain.triangles)
            mesh.triangle({domain.positions.at(t[0]), domain.positions.at(t[1]), domain.positions.at(t[2])});
        mesh.group(start, "observed_domains", {{"patch",qint64(patch.id)},{"surface",qint64(patch.surfaceId)}});
    }
    const double tolerance = std::max(1., 4 * analysis.options.detection.plane.distanceThreshold);
    const auto attempt = result.preferredAttempt ? result.attempts.at(result.preferredAttempt-1).get() : nullptr;
    bool classified = false;
    if (attempt) {
        classified = !attempt->contourSewing && attempt->stage >= BrepInspectionAttempt::Stage::Classified;
        if (classified) {
            for (size_t i = 0; i < attempt->sharedFaces.size(); ++i) {
                if (cancelled()) return {};
                const auto& f = attempt->sharedFaces[i];
                const auto inside = [&](size_t cell) {
                    return attempt->cells.at(cell-1).label == BrepInspectionCell::Label::Inside;
                };
                const bool materialBoundary = inside(f.firstCell) != inside(f.secondCell);
                QJsonArray cutters, patches;
                for (const auto id : f.cuttingFaces) {
                    cutters.append(qint64(id));
                    if (auto patch = attempt->cuttingFaceEvidence.at(id-1).patchId) patches.append(qint64(*patch));
                }
                const auto start = mesh.count;
                mesh.face(attempt->depthSharedFaces.at(i), .03);
                mesh.group(start, materialBoundary ? "classified_boundary" : "unused_shared_faces",
                    {{"shared_face",qint64(i+1)},{"cutters",cutters},{"patches",patches},
                     {"cells",QJsonArray{qint64(f.firstCell),qint64(f.secondCell)}},
                     {"inside",QJsonArray{inside(f.firstCell),inside(f.secondCell)}}});
            }
        }
        int faceId = 0;
        for (TopExp_Explorer ex(attempt->depthCandidate, TopAbs_FACE); ex.More(); ex.Next()) {
            if (cancelled()) return {};
            const auto start = mesh.count;
            mesh.face(TopoDS::Face(ex.Current()), .03);
            mesh.group(start, "before_quality_check", {{"face",++faceId}});
        }
    }
    return {{"groups",mesh.groups},{"unmeshed_accepted_patches",omitted},{"classified",classified},
            {"attempt",qint64(result.preferredAttempt)},{"deferred_holes",attempt ? qint64(attempt->holeToolCount) : 0},
            {"partition_shared_faces",attempt ? qint64(attempt->sharedFaces.size()) : 0},
            {"reached_stage",attempt ? int(attempt->stage) : -1},{"tolerance_mm",tolerance}};
}
}

QString structuredDepthManifest(const QString& cloudPath, reconstruction::LengthUnit unit) {
    if (cloudPath.isEmpty() || unit != reconstruction::LengthUnit::Millimeter) return {};
    const QFileInfo cloud(cloudPath);
    const auto path = cloud.dir().filePath("result.json");
    const auto result = jsonFile(path);
    if (result["schema"] != "paramcad.structured-light.result" || !cloud.isFile()) return {};
    const auto declared = result["point_cloud"].toString();
    if (declared.isEmpty() || QFileInfo(cloud.dir().filePath(declared)).canonicalFilePath() != cloud.canonicalFilePath()) return {};
    return path;
}

void inspectBrepDepth(const QString& manifest, const reconstruction::PointStore& points,
    const reconstruction::SurfaceAnalysisResult& analysis, reconstruction::ClosedBrepResult& result,
    const std::function<bool()>& cancelled) {
    QJsonObject report;
    try {
        QTemporaryDir dir;
        if (!dir.isValid()) throw std::runtime_error("Cannot create depth diagnostic directory");
        Geometry mesh(dir.filePath("triangles.bin"));
        const auto request = geometryRequest(mesh, points, analysis, result, cancelled);
        mesh.data.close();
        if (cancelled()) return;
        QFile file(dir.filePath("request.json"));
        const auto bytes = QJsonDocument(request).toJson(QJsonDocument::Compact);
        if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.flush())
            throw std::runtime_error("Cannot write depth diagnostic request");
        file.close();
        QStringList args;
        const auto python = ProjectPaths::pythonInterpreter(args);
        args << QDir(ProjectPaths::projectRoot()).filePath("core/reconstruction/inspect_closure_depth.py")
             << manifest << dir.path();
        QProcess worker;
        worker.start(python, args);
        if (!worker.waitForStarted()) throw std::runtime_error(worker.errorString().toStdString());
        while (!worker.waitForFinished(100)) {
            if (cancelled()) { worker.kill(); worker.waitForFinished(); return; }
            if (worker.state() == QProcess::NotRunning) break;
        }
        if (worker.exitStatus() != QProcess::NormalExit || worker.exitCode())
            throw std::runtime_error(worker.readAllStandardError().right(1200).toStdString());
        report = jsonFile(dir.filePath("report.json"));
        if (report["status"] != "complete") throw std::runtime_error("Missing depth diagnostic report");
    } catch (const std::exception& e) {
        report = {{"status","unavailable"},{"summary",QString::fromUtf8(e.what())}};
    }
    result.depthSummary = report["summary"].toString().toStdString();
    result.depthReportJson = QJsonDocument(report).toJson(QJsonDocument::Compact).toStdString();
}
