#pragma once
#include "capture/CaptureJob.h"

#include <QColor>
#include <functional>
#include <optional>

namespace capture {
struct CoverageView {
    Device device;
    Matrix4 deviceToWorld = identity();
    double parallelHalfHeight = 0;
    double nearPlane = 0;
    double farPlane = 0;
};

struct CoverageStation {
    CoverageView camera;
    std::optional<CoverageView> projector;
};

struct CoveragePatch {
    std::array<std::array<double, 3>, 3> vertices;
    int count = 0;
};

struct ViewCoverage {
    std::vector<CoveragePatch> patches;
    int stationCount = 0;
    double uncoveredFraction = 0;
};

ViewCoverage estimateViewCoverage(const Geometry& geometry, const std::vector<CoverageStation>& stations,
                                  const std::function<bool()>& cancelled = {});
std::vector<CoverageStation> scanCoverageStations(const RenderJob& job, bool vtkClipping);
QColor coverageColor(int count, int stationCount);

// Post-reconstruction evaluation only. This reference geometry is never passed
// to the image decoder or used to supply/fill reconstructed points.
QJsonObject evaluateSurface(const Geometry& reference,const std::vector<std::array<double,3>>& points,
    const QJsonObject& acquisition,const QJsonObject& calibration,double toleranceMm=.5,int samples=20000);
}
