#include "app/FacePhotoVisibility.h"
#include "app/ImageEvidenceDetector.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

using namespace multiview;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

PhotoCamera camera()
{
    PhotoCamera result;
    result.imageSize = {128, 96};
    result.fx = 120;
    result.fy = 120;
    result.cx = 64;
    result.cy = 48;
    return result;
}

SurfaceMesh quad(double left, double upper, double right, double lower, double z)
{
    return {{{left, upper, z}, {right, upper, z}, {right, lower, z}, {left, lower, z}},
            {{0, 1, 2}, {0, 2, 3}}};
}

Visibility at(const FacePhotoView& view, int x, int y)
{
    return Visibility(view.states.constScanLine(y)[x]);
}

const FacePhotoView& named(const std::vector<FacePhotoView>& views, const QString& name)
{
    const auto found = std::find_if(views.begin(), views.end(), [&](const auto& view) { return view.photo.id == name; });
    if (found == views.end()) throw std::runtime_error("missing view");
    return *found;
}

bool hasRun(const FacePhotoView& view, std::size_t edge, double parameter, Visibility expected)
{
    return std::any_of(view.edges.begin(), view.edges.end(), [&](const auto& run) {
        return run.loop == 0 && run.edge == edge && run.start <= parameter && parameter < run.end &&
               run.state == expected && run.pixels.size() >= 2;
    });
}

void testVisibility()
{
    VisibilityScene scene;
    scene.target = quad(-3, -2, 3, 2, 10);
    scene.boundaries = {scene.target.vertices};
    scene.otherSurfaces.push_back(quad(.2, -1.5, 1.3, 1.5, 5));
    scene.otherPoints.push_back({-1, 0, 5}); // A single nearer sample.
    for (float x : {-1.f, -.95f, -.9f})
        for (float y : {.45f, .5f, .55f})
            scene.otherPoints.push_back({x, y, 5});

    auto shifted = camera();
    shifted.center = {4, 0, 0};
    auto behind = camera();
    behind.axes = {{{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}}};
    const auto views = projectFaceToPhotos(scene, {
        {"behind", {}, behind}, {"shifted", {}, shifted}, {"center", {}, camera()}});
    require(views.size() == 3 && views.back().photo.id == "behind", "sort usable photos ahead of absent projections");
    require(named(views, "behind").pixelBounds.isEmpty(), "a patch behind the camera is outside");
    const auto& view = named(views, "center");
    require(view.pixelBounds == QRect(QPoint(28, 24), QPoint(100, 72)), "pixel ROI matches the known projection");
    require(at(view, 79, 44) == Visibility::Occluded, "observed foreground mesh occludes patch region");
    require(at(view, 63, 49) == Visibility::Visible, "unobstructed mesh region is visible");
    require(at(view, 40, 48) == Visibility::Unknown, "isolated nearer point is uncertain");
    require(at(view, 41, 60) == Visibility::Occluded, "consistent nearer samples occlude even without mesh");
    require(hasRun(view, 0, .3, Visibility::Visible) && hasRun(view, 0, .75, Visibility::Occluded),
            "one boundary edge splits into visible and occluded runs");
    require(hasRun(named(views, "shifted"), 0, .75, Visibility::Visible),
            "the same edge parameter becomes visible in a different photo");
    require(projectFaceToPhotos(scene, {{"center", {}, camera()}}, [] { return true; }).empty(),
            "cancelled work publishes no partial view list");
}

void testHole()
{
    VisibilityScene scene;
    const auto outer = quad(-3, -2, 3, 2, 10);
    const auto hole = quad(-1, -1, 1, 1, 10);
    scene.target.vertices = outer.vertices;
    scene.target.vertices.insert(scene.target.vertices.end(), hole.vertices.begin(), hole.vertices.end());
    scene.target.triangles = {{0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5},
                              {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    scene.boundaries = {outer.vertices, hole.vertices};
    const auto views = projectFaceToPhotos(scene, {{"center", {}, camera()}});
    require(at(views.front(), 63, 47) == Visibility::Outside, "hole has no target coverage");
    require(at(views.front(), 46, 47) == Visibility::Visible, "material around the hole remains visible");
    require(std::count_if(views.front().edges.begin(), views.front().edges.end(),
        [](const auto& run) { return run.loop == 1 && run.state == Visibility::Visible; }) == 4,
        "inner loop edges appear separately from outer edges");
}

void testDetectedEdgeMatching()
{
    VisibilityScene scene;
    scene.target = quad(-3, -2, 3, 2, 10);
    scene.boundaries = {scene.target.vertices};
    scene.otherSurfaces.push_back(quad(.2, -1.5, 1.3, 1.5, 5));
    auto views = projectFaceToPhotos(scene, {{"center", {}, camera()}});
    auto& view = views.front();
    QImage edges(camera().imageSize, QImage::Format_Grayscale8);
    edges.fill(0);
    for (int x = 28; x < 100; ++x) {
        if (x < 46 || x > 57) edges.scanLine(25)[x] = 255;
    }
    for (int y = 18; y < 30; ++y) edges.scanLine(y)[61] = 255;
    matchDetectedPhotoEdges(view, edges);
    const auto matches = [&](int x, int y) {
        return std::find(view.detectedEdgePixels.begin(), view.detectedEdgePixels.end(),
                         QPointF(x + .5, y + .5)) != view.detectedEdgePixels.end();
    };
    require(view.edgeDetectionPrepared && matches(35, 25) && matches(64, 25),
            "parallel detected fragments are kept at their original photo pixels");
    require(!matches(51, 25), "gaps in the photo contour remain unmarked");
    require(!matches(80, 25), "an occluded edge remains unmarked");
    require(!matches(61, 22), "a crossing line away from the intersection remains unmarked");
    scene.boundaries.clear();
    scene.normal = {};
    const auto curved = projectFaceToPhotos(scene, {{"center", {}, camera()}});
    require(std::any_of(curved.front().edges.begin(), curved.front().edges.end(), [](const auto& edge) {
        return edge.state == Visibility::Visible && edge.pixels.front().y() == 24;
    }), "a mesh-backed patch can supply a projected silhouette without a plane loop");
}

void testCloseDepthIsAmbiguous()
{
    VisibilityScene scene;
    scene.target = quad(-3, -2, 3, 2, 10);
    scene.boundaries = {scene.target.vertices};
    scene.sampleSpacing = .1;
    scene.otherSurfaces.push_back(quad(-2, -1, 0, 1, 9.85));
    scene.otherSurfaces.push_back(quad(1, -1, 2, 1, 9.6));
    const auto views = projectFaceToPhotos(scene, {{"center", {}, camera()}});
    require(at(views.front(), 51, 47) == Visibility::Unknown,
            "near-coplanar fitted fragments are ambiguous at the source sampling resolution");
    require(at(views.front(), 83, 47) == Visibility::Occluded,
            "greater separation still identifies a foreground mesh");
}

void writeJson(const QString& path, const QJsonObject& object)
{
    QFile file(path);
    const auto bytes = QJsonDocument(object).toJson();
    require(file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size(), "write fixture JSON");
}

void testCameraInfo()
{
    QTemporaryDir tmp;
    require(tmp.isValid() && QDir(tmp.path()).mkpath("photos"), "create calibrated photo directory");
    QImage image(128, 96, QImage::Format_RGB32);
    image.fill(Qt::black);
    require(image.save(tmp.filePath("photos/view.png")), "write calibrated PNG");
    const double s = std::sqrt(.5);
    const QJsonObject entry{
        {"name", "view.png"}, {"camera", "view"},
        {"world_to_camera", QJsonObject{{"qvec", QJsonArray{s, 0, 0, s}}, {"tvec", QJsonArray{0, -1, 0}}}}};
    const QJsonObject intrinsic{{"model", "OPENCV"}, {"width", 128}, {"height", 96},
        {"params", QJsonArray{120, 120, 64, 48, .12, -.02, .004, -.006}}};
    const auto manifest = tmp.filePath("camera_info.json");
    writeJson(manifest, {{"unit", "m"}, {"image_root", "photos"}, {"images", QJsonArray{entry}},
                         {"cameras", QJsonObject{{"view", intrinsic}}}});
    const auto calibrated = loadCalibratedPhotos(manifest, "mm");
    require(calibrated.size() == 1, "single independently calibrated photo is supported");
    const auto& camera = calibrated.front().camera;
    require(std::abs(camera.center.x - 1000) < 1e-9 && std::abs(camera.center.y) < 1e-9,
            "world-to-camera translation is inverted and converted to cloud units");
    const auto point = camera.toCamera({950, -150, 400});
    require(std::abs(point.x - 150) < 1e-9 && std::abs(point.y + 50) < 1e-9 && point.z == 400,
            "nontrivial rotation respects camera coordinate convention");
    const auto pixel = camera.projectCamera(point);
    require(pixel && pixel->x() > 109 && pixel->y() < 33, "distortion applies in original photo coordinates");
    const auto ray = camera.worldRay(*pixel);
    require(ray && std::abs(ray->x + .125) < 1e-5 && std::abs(ray->y + .375) < 1e-5 && ray->z == 1,
            "backprojection agrees with a distorted original pixel");
}

void testStructuredLight()
{
    QTemporaryDir tmp;
    QImage image(64, 64, QImage::Format_RGB32);
    image.fill(Qt::white);
    require(tmp.isValid() && image.save(tmp.filePath("white.png")), "write structured-light reference image");
    const auto matrix = [](double x, double y, double z) {
        return QJsonArray{QJsonArray{1, 0, 0, x}, QJsonArray{0, 1, 0, y},
                          QJsonArray{0, 0, 1, z}, QJsonArray{0, 0, 0, 1}};
    };
    const QJsonObject device{{"width", 64}, {"height", 64}, {"model", "PINHOLE"},
        {"K", QJsonArray{QJsonArray{40, 0, 32}, QJsonArray{0, 40, 32}, QJsonArray{0, 0, 1}}},
        {"device_to_rig", matrix(4, 0, 0)}};
    writeJson(tmp.filePath("calibration.json"), {{"schema", "paramcad.structured-light.calibration"},
        {"version", 1}, {"unit", "mm"}, {"devices", QJsonObject{{"cam", device}}}});
    const auto frame = [](const char* name, const char* pattern, double exposure) {
        return QJsonObject{{"image", name}, {"pattern_id", pattern}, {"status", "complete"}, {"exposure", exposure}};
    };
    const QJsonObject station{{"camera_id", "cam"}, {"rig_to_world", matrix(0, 20, 0)},
        {"frames", QJsonArray{frame("ignored.png", "gray", .25), frame("high.png", "white", 2),
                              frame("white.png", "white", 1)}}};
    const auto manifest = tmp.filePath("capture.json");
    writeJson(manifest, {{"schema", "paramcad.structured-light.capture"}, {"version", 1},
        {"calibration", "calibration.json"}, {"unit", "mm"}, {"status", "complete"},
        {"pixel_convention", "top-left; centers=(i+0.5,j+0.5)"}, {"stations", QJsonArray{station}}});
    const auto photos = loadCalibratedPhotos(manifest, "mm");
    require(photos.size() == 1 && photos.front().id == "white.png", "select one unpatterned image per station");
    require(photos.front().camera.center.x == 4 && photos.front().camera.center.y == 20,
            "compose the camera mount and station transforms");
}

} // namespace

int main(int argc, char** argv)
{
    const QCoreApplication app(argc, argv);
    try {
        testVisibility();
        testDetectedEdgeMatching();
        testHole();
        testCloseDepthIsAmbiguous();
        testCameraInfo();
        testStructuredLight();
        std::cout << "Calibrated projection, visibility, occlusion, and boundary tests passed\n";
        return 0;
    } catch (const std::exception& failure) {
        std::cerr << failure.what() << '\n';
        return 1;
    }
}
