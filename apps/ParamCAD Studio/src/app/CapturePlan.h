#pragma once

#include "app/CaptureController.h"

// Interactive and validation captures use the same 62 camera poses.
inline std::vector<OrbitRing> sphericalCaptureRings()
{
    return {{12, -60.0}, {12, -30.0}, {12, 0.0}, {12, 30.0},
            {12, 60.0}, {1, 90.0}, {1, -90.0}};
}

struct OrbitCaptureView {
    OrbitParameters orbit;
    CameraParameters camera;
};

inline std::vector<OrbitCaptureView> orbitCaptureViews(const std::vector<OrbitRing>& rings,
    double distance, const CameraParameters& base, bool lookAtOrigin)
{
    std::vector<OrbitCaptureView> views;
    for (const auto& ring : rings) {
        const double step = 360.0 / ring.count;
        for (int i = 0; i < ring.count; ++i) {
            const OrbitParameters orbit{distance, i * step, ring.elevationDeg};
            views.push_back({orbit, OrbitCamera::toCamera(orbit, base, lookAtOrigin)});
        }
    }
    return views;
}
