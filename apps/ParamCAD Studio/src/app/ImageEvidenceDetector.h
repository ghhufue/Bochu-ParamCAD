#pragma once

#include "io/CalibratedPhotoSet.h"

#include <QImage>
#include <QRect>

#include <functional>

namespace multiview {

struct ImageEvidenceRequest {
    QImage image; // Original calibrated orientation and dimensions.
    PhotoCamera camera;
    std::optional<QRect> searchRegion; // Full-image pixel coordinates.
    std::vector<QPointF> insideSeeds;
};

enum class ImageEdgeKind { Unclassified, Occlusion, Crease, Reflectance, Illumination };

struct ImageEdgeCandidate {
    std::vector<QPointF> pixels; // May be an open fragment.
    ImageEdgeKind kind = ImageEdgeKind::Unclassified;
    float confidence = 0;
};

struct ImageRegionCandidate {
    QImage mask; // Grayscale8, full-image size, 0 outside and 255 inside.
    float confidence = 0;
};

struct ImageNormalField {
    QSize size; // Grid covering the whole input image.
    std::vector<std::array<float, 3>> cameraNormals; // Row-major; zero for no estimate.
};

struct ImageEvidence {
    std::vector<ImageEdgeCandidate> edges;
    std::vector<ImageRegionCandidate> regions;
    std::optional<ImageNormalField> normals;
};

// Detectors provide image-space observations. The geometry stage assigns them
// to patches and checks visibility independently of the detector.
class ImageEvidenceDetector {
public:
    virtual ~ImageEvidenceDetector() = default;
    virtual ImageEvidence detect(const ImageEvidenceRequest& request,
                                 const std::function<bool()>& cancelled) = 0;
};

} // namespace multiview
