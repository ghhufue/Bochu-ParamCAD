#pragma once

#include "rendering/PointCloudSurfaceMesh.h"

#include <reconstruction/brep_closure/BrepStepInspection.h>

#include <QString>

struct BrepStepInput {
    struct ObservedDomain {
        PointCloudRegion region;
        PointCloudSurfaceMesh mesh;
    };
    reconstruction::PatchId id = 0;
    QString name;
    std::optional<bool> supportAccepted;
    double confidence = 0;
    double residualMm = 0;
    std::optional<reconstruction::BrepPlanarBoundary> confirmed;
    std::optional<ObservedDomain> observed;
    std::shared_ptr<const std::vector<reconstruction::PointSample>> support;
};

struct BrepStepSession {
    QString sourceName;
    reconstruction::BrepInspection inspection;
    double toleranceMm = 0;
    double sourceToMillimeters = 1;
    std::vector<BrepStepInput> inputs;
    std::vector<std::array<reconstruction::PatchId, 2>> relatedPatches;
};
