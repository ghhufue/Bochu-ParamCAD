#include "io/CalibratedPhotoSet.h"

#include "io/CameraInfoBuilder.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QImageReader>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace multiview {
namespace {

using V = modeling::Vec3;

V add(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V scale(V a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

struct Pose {
    std::array<V, 3> axes;
    V center;

    V rotate(V p) const { return add(add(scale(axes[0], p.x), scale(axes[1], p.y)), scale(axes[2], p.z)); }
};

void check(bool valid, const QString& message)
{
    if (!valid) throw std::runtime_error(message.toUtf8().constData());
}

QJsonObject jsonObject(const QString& path)
{
    QFile file(path);
    check(file.open(QIODevice::ReadOnly), QStringLiteral("Cannot open %1").arg(path));
    const auto document = QJsonDocument::fromJson(file.readAll());
    check(document.isObject(), QStringLiteral("Invalid JSON object in %1").arg(path));
    return document.object();
}

template<std::size_t N>
std::array<double, N> numbers(const QJsonValue& value, const QString& field)
{
    const auto array = value.toArray();
    check(array.size() == qsizetype(N), QStringLiteral("Invalid %1").arg(field));
    std::array<double, N> result{};
    for (std::size_t i = 0; i < N; ++i) {
        const auto item = array.at(qsizetype(i));
        check(item.isDouble() && std::isfinite(item.toDouble()), QStringLiteral("Invalid %1").arg(field));
        result[i] = item.toDouble();
    }
    return result;
}

Pose matrixPose(const QJsonValue& value)
{
    const auto rows = value.toArray();
    check(rows.size() == 4, QStringLiteral("Invalid camera transform"));
    const auto a = numbers<4>(rows[0], QStringLiteral("camera transform"));
    const auto b = numbers<4>(rows[1], QStringLiteral("camera transform"));
    const auto c = numbers<4>(rows[2], QStringLiteral("camera transform"));
    const auto d = numbers<4>(rows[3], QStringLiteral("camera transform"));
    const V x{a[0], b[0], c[0]}, y{a[1], b[1], c[1]}, z{a[2], b[2], c[2]};
    constexpr double tolerance = 1e-6;
    check(d == std::array<double, 4>{0, 0, 0, 1} &&
          std::abs(dot(x, x) - 1) < tolerance && std::abs(dot(y, y) - 1) < tolerance &&
          std::abs(dot(z, z) - 1) < tolerance && std::abs(dot(x, y)) < tolerance &&
          std::abs(dot(x, z)) < tolerance && std::abs(dot(y, z)) < tolerance &&
          std::abs(dot(cross(x, y), z) - 1) < tolerance, QStringLiteral("Camera transform is not rigid"));
    return {{x, y, z}, {a[3], b[3], c[3]}};
}

Pose compose(const Pose& a, const Pose& b)
{
    return {{a.rotate(b.axes[0]), a.rotate(b.axes[1]), a.rotate(b.axes[2])},
            add(a.center, a.rotate(b.center))};
}

std::optional<Pose> imagePose(const QJsonObject& image)
{
    const bool worldToCamera = image.contains("world_to_camera");
    const bool cameraToWorld = image.contains("camera_to_world");
    const bool bare = image.contains("qvec") || image.contains("tvec");
    const int count = int(worldToCamera) + int(cameraToWorld) + int(bare);
    if (!count) return {};
    check(count == 1, QStringLiteral("Ambiguous camera pose for %1").arg(image["name"].toString()));
    const auto pose = bare ? image : image[cameraToWorld ? "camera_to_world" : "world_to_camera"].toObject();
    auto q = numbers<4>(pose["qvec"], QStringLiteral("qvec"));
    const double norm = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    check(norm > 0 && std::isfinite(norm), QStringLiteral("Invalid camera quaternion"));
    for (auto& component : q) component /= norm;
    const auto [w, x, y, z] = q;
    const auto p = numbers<3>(pose[cameraToWorld ? "position" : "tvec"], QStringLiteral("camera translation"));
    const V right{1 - 2*(y*y + z*z), 2*(x*y + w*z), 2*(x*z - w*y)};
    const V down{2*(x*y - w*z), 1 - 2*(x*x + z*z), 2*(y*z + w*x)};
    const V forward{2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y)};
    if (cameraToWorld) return Pose{{right, down, forward}, {p[0], p[1], p[2]}};
    return Pose{{V{right.x, down.x, forward.x}, V{right.y, down.y, forward.y},
                 V{right.z, down.z, forward.z}},
                {-dot(right, {p[0], p[1], p[2]}), -dot(down, {p[0], p[1], p[2]}),
                 -dot(forward, {p[0], p[1], p[2]})}};
}

PhotoCamera intrinsics(const QJsonObject& object)
{
    PhotoCamera camera;
    camera.imageSize = {object["width"].toInt(), object["height"].toInt()};
    const auto model = object["model"].toString();
    if (object.contains("K") && model == "PINHOLE") {
        const auto k = object["K"].toArray();
        check(k.size() == 3, QStringLiteral("Invalid intrinsic matrix"));
        const auto x = numbers<3>(k[0], QStringLiteral("intrinsic matrix"));
        const auto y = numbers<3>(k[1], QStringLiteral("intrinsic matrix"));
        const auto z = numbers<3>(k[2], QStringLiteral("intrinsic matrix"));
        check(x[1] == 0 && y[0] == 0 && z == std::array<double, 3>{0, 0, 1},
              QStringLiteral("Camera skew is unsupported"));
        camera.fx = x[0]; camera.fy = y[1]; camera.cx = x[2]; camera.cy = y[2];
    } else if (model == "PINHOLE" || model == "OPENCV") {
        const auto params = object["params"].toArray();
        check(params.size() == (model == "PINHOLE" ? 4 : 8), QStringLiteral("Invalid camera parameters"));
        const auto p = numbers<4>(QJsonArray{params[0], params[1], params[2], params[3]},
                                  QStringLiteral("intrinsics"));
        camera.fx = p[0]; camera.fy = p[1]; camera.cx = p[2]; camera.cy = p[3];
        if (model == "OPENCV")
            camera.distortion = numbers<4>(QJsonArray{params[4], params[5], params[6], params[7]},
                                           QStringLiteral("distortion"));
    } else if (model == "SIMPLE_PINHOLE" || model == "SIMPLE_RADIAL" || model == "RADIAL") {
        const int count = model == "RADIAL" ? 5 : model == "SIMPLE_RADIAL" ? 4 : 3;
        const auto params = object["params"].toArray();
        check(params.size() == count, QStringLiteral("Invalid camera parameters"));
        const auto p = numbers<3>(QJsonArray{params[0], params[1], params[2]}, QStringLiteral("intrinsics"));
        camera.fx = p[0]; camera.fy = p[0]; camera.cx = p[1]; camera.cy = p[2];
        const auto radial = numbers<2>(QJsonArray{count >= 4 ? params.at(3) : QJsonValue(0),
                                                  count == 5 ? params.at(4) : QJsonValue(0)},
                                       QStringLiteral("distortion"));
        camera.distortion[0] = radial[0]; camera.distortion[1] = radial[1];
    } else {
        check(false, QStringLiteral("Unsupported camera model: %1").arg(model));
    }
    check(!camera.imageSize.isEmpty() && camera.fx > 0 && camera.fy > 0, QStringLiteral("Invalid camera intrinsics"));
    return camera;
}

QString asset(const QDir& root, const QString& name)
{
    const QFileInfo file(root.filePath(name));
    check(!name.isEmpty() && QDir::isRelativePath(name) && file.isFile() &&
          QDir::isRelativePath(root.relativeFilePath(file.canonicalFilePath())) &&
          !root.relativeFilePath(file.canonicalFilePath()).startsWith("../"),
          QStringLiteral("Missing photo asset or path outside its directory: %1").arg(name));
    return file.canonicalFilePath();
}

double cameraScale(const QString& cameraUnit, const QString& cloudUnit)
{
    if (cameraUnit == "mm" && cloudUnit == "m") return .001;
    if (cameraUnit == "m" && cloudUnit == "mm") return 1000;
    return 1;
}

CalibratedPhoto photo(const QString& name, const QDir& root, PhotoCamera camera,
                      const Pose& pose, double unitScale)
{
    const auto path = asset(root, name);
    auto reader = QImageReader(path);
    check(reader.size() == camera.imageSize,
          QStringLiteral("Photo dimensions differ from calibration: %1").arg(name));
    camera.axes = pose.axes;
    camera.center = scale(pose.center, unitScale);
    return {name, path, camera};
}

std::vector<CalibratedPhoto> structuredPhotos(const QJsonObject& manifest, const QDir& root,
                                              const QString& cloudUnit)
{
    check(manifest["version"].toInt() == 1 && manifest["status"].toString() == "complete" &&
          manifest["unit"].toString() == "mm" &&
          manifest["pixel_convention"].toString() == "top-left; centers=(i+0.5,j+0.5)",
          QStringLiteral("Unsupported or incomplete structured-light capture"));
    const auto calibration = jsonObject(asset(root, manifest["calibration"].toString()));
    check(calibration["schema"].toString() == "paramcad.structured-light.calibration" &&
          calibration["version"].toInt() == 1 && calibration["unit"].toString() == "mm",
          QStringLiteral("Unsupported structured-light calibration"));
    const auto devices = calibration["devices"].toObject();
    std::vector<CalibratedPhoto> photos;
    QSet<QString> usedImages;
    for (const auto stationValue : manifest["stations"].toArray()) {
        const auto station = stationValue.toObject();
        const auto device = devices[station["camera_id"].toString()].toObject();
        QString white;
        double exposureDistance = std::numeric_limits<double>::infinity();
        for (const auto frameValue : station["frames"].toArray()) {
            const auto frame = frameValue.toObject();
            const auto multiplier = frame["exposure"].toDouble(1);
            if (frame["pattern_id"].toString() != "white" || frame["status"].toString() != "complete" ||
                !(multiplier > 0)) continue;
            const double distance = std::abs(std::log(multiplier));
            if (distance < exposureDistance) {
                white = frame["image"].toString();
                exposureDistance = distance;
            }
        }
        check(!usedImages.contains(white), QStringLiteral("Duplicate structured-light reference image: %1").arg(white));
        usedImages.insert(white);
        photos.push_back(photo(white, root, intrinsics(device),
            compose(matrixPose(station["rig_to_world"]), matrixPose(device["device_to_rig"])),
            cameraScale(QStringLiteral("mm"), cloudUnit)));
    }
    return photos;
}

QPointF distort(QPointF p, const std::array<double, 4>& coefficients)
{
    const auto [k1, k2, p1, p2] = coefficients;
    const double x = p.x(), y = p.y(), r2 = x*x + y*y;
    const double radial = 1 + (k1 + k2*r2)*r2;
    return {x*radial + 2*p1*x*y + p2*(r2 + 2*x*x),
            y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y};
}

} // namespace

bool PhotoCamera::hasDistortion() const
{
    return std::any_of(distortion.begin(), distortion.end(), [](double d) { return d != 0; });
}

modeling::Vec3 PhotoCamera::toCamera(modeling::Vec3 world) const
{
    const V delta{world.x - center.x, world.y - center.y, world.z - center.z};
    return {dot(axes[0], delta), dot(axes[1], delta), dot(axes[2], delta)};
}

std::optional<QPointF> PhotoCamera::projectCamera(modeling::Vec3 local) const
{
    if (!(local.z > 0)) return {};
    QPointF normalized(local.x / local.z, local.y / local.z);
    if (hasDistortion()) normalized = distort(normalized, distortion);
    const QPointF pixel(fx*normalized.x() + cx, fy*normalized.y() + cy);
    if (!std::isfinite(pixel.x()) || !std::isfinite(pixel.y())) return {};
    return pixel;
}

std::optional<modeling::Vec3> PhotoCamera::worldRay(QPointF pixel) const
{
    const QPointF observed((pixel.x() - cx) / fx, (pixel.y() - cy) / fy);
    QPointF p = observed;
    if (hasDistortion()) {
        const auto errorPx = [&](QPointF residual) {
            return std::hypot(residual.x()*fx, residual.y()*fy);
        };
        constexpr double step = 1e-6;
        for (int i = 0; i < 12; ++i) {
            const auto distorted = distort(p, distortion);
            const auto residual = distorted - observed;
            if (errorPx(residual) < .001) break;
            const auto dx = (distort(p + QPointF(step, 0), distortion) - distorted) / step;
            const auto dy = (distort(p + QPointF(0, step), distortion) - distorted) / step;
            const double det = dx.x()*dy.y() - dx.y()*dy.x();
            if (!(det > 1e-10)) return {};
            p -= QPointF(dy.y()*residual.x() - dy.x()*residual.y(),
                         dx.x()*residual.y() - dx.y()*residual.x()) / det;
        }
        if (!(errorPx(distort(p, distortion) - observed) < .01)) return {};
    }
    // Dotting this vector with the forward axis gives one, so its ray
    // parameter is camera optical-axis depth rather than Euclidean distance.
    return add(add(scale(axes[0], p.x()), scale(axes[1], p.y())), axes[2]);
}

std::vector<CalibratedPhoto> loadCalibratedPhotos(const QString& manifestPath, const QString& cloudUnit)
{
    auto manifest = jsonObject(manifestPath);
    const QDir manifestDir(QFileInfo(QFileInfo(manifestPath).absolutePath()).canonicalFilePath());
    const auto schema = manifest["schema"].toString();
    std::vector<CalibratedPhoto> photos;
    if (schema == "paramcad.structured-light.capture") {
        photos = structuredPhotos(manifest, manifestDir, cloudUnit);
    } else {
        if (schema == "cadpc.capture.manifest") {
            const auto unit = manifest["unit"].toString();
            const auto result = CameraInfoBuilder::readCapture(manifestDir.path(), manifest);
            check(result.built, result.skipReason);
            if (!unit.isEmpty()) manifest["unit"] = unit;
        }
        check(manifest["schema_version"].toInt(1) == 1, QStringLiteral("Unsupported CameraInfo version"));
        const auto rootPath = manifest["image_root"].toString();
        const QFileInfo rootInfo(QDir::isAbsolutePath(rootPath) ? rootPath
            : manifestDir.absoluteFilePath(rootPath.isEmpty() ? "." : rootPath));
        check(rootInfo.isDir(), QStringLiteral("Invalid image_root"));
        const QDir root(rootInfo.canonicalFilePath());
        const auto cameras = manifest["cameras"].toObject();
        const double unitScale = cameraScale(manifest["unit"].toString(), cloudUnit);
        QSet<QString> names;
        for (const auto value : manifest["images"].toArray()) {
            const auto image = value.toObject();
            const auto pose = imagePose(image);
            if (!pose) continue;
            const auto name = image["name"].toString();
            check(!names.contains(name), QStringLiteral("Duplicate photo: %1").arg(name));
            names.insert(name);
            // Studio exports may place the original raster beside the manifest or under images/.
            const bool underImages = rootPath.isEmpty() && !QFileInfo(root.filePath(name)).isFile();
            const auto filename = underImages ? QStringLiteral("images/") + name : name;
            auto calibrated = photo(filename, root, intrinsics(cameras[image["camera"].toString()].toObject()),
                                    *pose, unitScale);
            calibrated.id = name;
            photos.push_back(std::move(calibrated));
        }
    }
    check(!photos.empty(), QStringLiteral("No calibrated photos with a known pose"));
    return photos;
}

} // namespace multiview
