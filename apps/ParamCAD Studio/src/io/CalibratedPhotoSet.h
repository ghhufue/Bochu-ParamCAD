#pragma once

#include <modeling/Geometry.h>

#include <QPointF>
#include <QSize>
#include <QString>

#include <array>
#include <optional>
#include <vector>

namespace multiview {

struct PhotoCamera {
    QSize imageSize;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    // Brown distortion in normalized coordinates, ordered k1, k2, p1, p2.
    std::array<double, 4> distortion{};
    // Camera basis in world coordinates: right, down, forward.
    std::array<modeling::Vec3, 3> axes{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    modeling::Vec3 center;

    modeling::Vec3 toCamera(modeling::Vec3 world) const;
    std::optional<QPointF> projectCamera(modeling::Vec3 local) const;
    std::optional<modeling::Vec3> worldRay(QPointF pixel) const;
    bool hasDistortion() const;
};

struct CalibratedPhoto {
    QString id;
    QString path;
    PhotoCamera camera;
};

// Accepts CameraInfo, the Studio photo manifest, or a structured-light capture
// manifest. Camera centers are expressed in the cloud's source units.
std::vector<CalibratedPhoto> loadCalibratedPhotos(const QString& manifestPath,
                                                const QString& cloudUnit);

} // namespace multiview
