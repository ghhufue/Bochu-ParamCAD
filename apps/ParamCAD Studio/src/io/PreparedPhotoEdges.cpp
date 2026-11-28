#include "io/PreparedPhotoEdges.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>

#include <stdexcept>

namespace multiview {
namespace {

void check(bool valid, const QString& message)
{
    if (!valid) throw std::runtime_error(message.toUtf8().constData());
}

QJsonObject readJson(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return {};
    return QJsonDocument::fromJson(file.readAll()).object();
}

void writeJson(const QString& path, const QJsonObject& json)
{
    QFile file(path);
    const auto bytes = QJsonDocument(json).toJson(QJsonDocument::Compact);
    check(file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size() && file.flush(),
          QStringLiteral("Could not write image evidence request: %1").arg(path));
}

QString findManifest(const QDir& folder)
{
    const auto isManifest = [](const QString& path) {
        const auto json = readJson(path);
        const auto schema = json.value("schema").toString();
        return schema == "cadpc.capture.manifest" || schema == "paramcad.structured-light.capture" ||
            (json.value("cameras").isObject() && json.value("images").isArray());
    };
    // Prefer the product's standard names when a capture exports more than one manifest.
    for (const auto& name : {QStringLiteral("camera_info.json"), QStringLiteral("manifest.json"),
                             QStringLiteral("capture.json")}) {
        const auto path = folder.absoluteFilePath(name);
        if (isManifest(path)) return path;
    }
    QStringList matches;
    for (const auto& entry : folder.entryList({QStringLiteral("*.json")}, QDir::Files)) {
        const auto path = folder.absoluteFilePath(entry);
        if (isManifest(path)) matches.push_back(path);
    }
    check(matches.size() == 1, matches.isEmpty()
        ? QStringLiteral("No calibrated photo manifest was found in %1").arg(folder.absolutePath())
        : QStringLiteral("The directory contains more than one calibrated photo manifest."));
    return matches.front();
}

QJsonObject request(const CalibratedPhoto& photo)
{
    const auto& c = photo.camera;
    const auto& a = c.axes;
    return {{"schema", "paramcad.image-evidence.request"}, {"version", 1}, {"image", photo.path},
        {"camera", QJsonObject{
            {"width", c.imageSize.width()}, {"height", c.imageSize.height()},
            {"K", QJsonArray{QJsonArray{c.fx, 0, c.cx}, QJsonArray{0, c.fy, c.cy}, QJsonArray{0, 0, 1}}},
            {"distortion", QJsonArray{c.distortion[0], c.distortion[1], c.distortion[2], c.distortion[3]}},
            {"camera_to_world", QJsonArray{QJsonArray{a[0].x, a[1].x, a[2].x, c.center.x},
                QJsonArray{a[0].y, a[1].y, a[2].y, c.center.y},
                QJsonArray{a[0].z, a[1].z, a[2].z, c.center.z}, QJsonArray{0, 0, 0, 1}}}}}};
}

void checkSource(const PreparedPhoto& item)
{
    const QFileInfo source(item.photo.path);
    check(source.isFile() && source.size() == item.bytes && source.lastModified() == item.modified,
          QStringLiteral("Photo changed after detection. Run photo contour detection again: %1").arg(item.photo.id));
}

} // namespace

std::shared_ptr<const PreparedPhotoEdges> preparePhotoEdges(const QString& directory,
    const QString& cloudUnit, const QString& python, const QStringList& pythonArguments,
    const QString& projectRoot, const std::function<bool()>& cancelled)
{
    const auto photos = loadCalibratedPhotos(findManifest(QDir(directory)), cloudUnit);
    check(!python.isEmpty(), QStringLiteral("No Python interpreter is available for photo contour detection."));
    const auto script = QDir(projectRoot).absoluteFilePath("tools/image_evidence/studio_worker.py");
    check(!projectRoot.isEmpty() && QFileInfo(script).isFile(),
          QStringLiteral("The Studio image detector could not be located."));
    auto prepared = std::make_shared<PreparedPhotoEdges>();
    check(prepared->storage.isValid(), QStringLiteral("Could not create temporary photo evidence storage."));
    const QDir storage(prepared->storage.path());
    QJsonArray jobs;
    for (const auto& photo : photos) {
        if (cancelled()) return {};
        const auto number = QString::number(jobs.size());
        const auto input = number + ".json";
        const auto output = "view-" + number;
        writeJson(storage.absoluteFilePath(input), request(photo));
        const QFileInfo source(photo.path);
        prepared->photos.push_back({photo, storage.absoluteFilePath(output + "/response.json"),
                                    source.size(), source.lastModified()});
        jobs.push_back(QJsonObject{{"request", input}, {"output", output}, {"photo", photo.id}});
    }
    const auto batch = storage.absoluteFilePath("batch.json");
    writeJson(batch, QJsonObject{{"jobs", jobs}});

    QProcess worker;
    worker.setWorkingDirectory(projectRoot);
    worker.start(python, pythonArguments + QStringList{"-B", script, batch});
    check(worker.waitForStarted(), worker.errorString());
    while (!worker.waitForFinished(150) && worker.state() != QProcess::NotRunning) {
        if (cancelled()) {
            worker.kill();
            worker.waitForFinished();
            return {};
        }
    }
    if (cancelled()) return {};
    if (worker.exitStatus() != QProcess::NormalExit || worker.exitCode() != 0) {
        const auto detail = QString::fromUtf8(worker.readAllStandardError().right(1800)).trimmed().section('\n', -1);
        const bool missingOpenCv = detail.contains("No module named 'cv2'") || detail.contains("ximgproc");
        check(false, (missingOpenCv
            ? QStringLiteral("The Studio Python runtime needs opencv-contrib-python-headless.\n%1")
            : QStringLiteral("Photo contour detection failed.\n%1")).arg(detail));
    }
    for (const auto& photo : prepared->photos) {
        if (cancelled()) return {};
        loadPreparedPhotoEdges(photo);
    }
    return prepared;
}

QImage loadPreparedPhotoEdges(const PreparedPhoto& prepared)
{
    checkSource(prepared);
    const auto result = readJson(prepared.responsePath);
    const auto size = prepared.photo.camera.imageSize;
    const auto edges = result.value("edge_maps").toObject();
    const auto error = QStringLiteral("Invalid image evidence for %1").arg(prepared.photo.id);
    check(result.value("schema").toString() == "paramcad.image-evidence.response" &&
          result.value("version").toInt() == 1 && result.value("width").toInt() == size.width() &&
          result.value("height").toInt() == size.height() && result.value("edge_maps").isObject(), error);
    const auto folder = QFileInfo(prepared.responsePath).dir();
    QImage combined;
    for (const auto& kind : {"unclassified", "occlusion", "crease"}) {
        if (!edges.contains(kind)) continue;
        const auto name = edges.value(kind).toString();
        check(!name.isEmpty() && QFileInfo(name).fileName() == name, error);
        auto edge = QImage(folder.filePath(name)).convertToFormat(QImage::Format_Grayscale8);
        check(!edge.isNull() && edge.size() == size, error);
        if (combined.isNull()) {
            combined = std::move(edge);
            continue;
        }
        for (int y = 0; y < size.height(); ++y) {
            auto* row = combined.scanLine(y);
            const auto* incoming = edge.constScanLine(y);
            for (int x = 0; x < size.width(); ++x) row[x] |= incoming[x];
        }
    }
    if (combined.isNull()) {
        combined = QImage(size, QImage::Format_Grayscale8);
        check(!combined.isNull(), error);
        combined.fill(0);
    }
    return combined;
}

} // namespace multiview
