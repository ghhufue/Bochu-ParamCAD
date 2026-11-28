#pragma once

#include "io/CalibratedPhotoSet.h"

#include <QImage>
#include <QRect>

#include <cstdint>
#include <functional>

namespace multiview {

struct SurfaceMesh {
    std::vector<modeling::Vec3> vertices;
    std::vector<std::array<std::size_t, 3>> triangles;
};

struct VisibilityScene {
    SurfaceMesh target;
    std::vector<std::vector<modeling::Vec3>> boundaries; // Outer and inner loops, implicitly closed.
    modeling::Vec3 normal{0, 0, 1}; // Unit normal of the fitted target plane.
    double residual = 0; // Target fit residual in cloud units.
    double sampleSpacing = 0; // Estimated source sampling interval, if known.
    std::vector<SurfaceMesh> otherSurfaces;
    std::vector<std::array<float, 3>> otherPoints; // Active observations outside the target patch.
};

enum class Visibility : std::uint8_t { Outside, Visible, Occluded, Unknown };

struct BoundaryRun {
    std::size_t loop = 0, edge = 0;
    double start = 0, end = 0; // Parameters on the original 3D edge.
    Visibility state = Visibility::Outside;
    std::vector<QPointF> pixels; // Full-resolution original photo coordinates.
};

struct FacePhotoView {
    CalibratedPhoto photo;
    QRect pixelBounds;
    QImage states; // Downsampled, indexed by Visibility; covers the entire photo.
    std::array<int, 4> sampleCounts{};
    std::vector<BoundaryRun> edges;
    bool edgeDetectionPrepared = false;
    std::vector<QPointF> detectedEdgePixels;
};

// Geometric visibility over the currently observed finite surface. The result
// reports observed occluders and geometric uncertainty, independent of image inference.
std::vector<FacePhotoView> projectFaceToPhotos(const VisibilityScene& scene,
    const std::vector<CalibratedPhoto>& photos, const std::function<bool()>& cancelled = {});

void matchDetectedPhotoEdges(FacePhotoView& view, const QImage& edgeMask,
                             const std::function<bool()>& cancelled = {});

} // namespace multiview
