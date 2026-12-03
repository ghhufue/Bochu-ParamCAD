#pragma once

#include <contour_fitting/ContourParameterization.h>
#include <modeling/FaceReference.h>
#include <modeling/FeatureParams.h>

#include <QString>

struct PointCloudPlanarBoundary;
struct PointCloudSurfaceMesh;

struct PointCloudContourInput {
    modeling::Plane3d plane;
    std::vector<contour_fitting::Contour> contours;
    double spacing = 0;
};

PointCloudContourInput pointCloudContourInput(const PointCloudPlanarBoundary& boundary,
                                              const PointCloudSurfaceMesh& mesh);

struct PointCloudContourFit {
    contour_fitting::ParameterizationResult fit;
    std::vector<modeling::SketchFeatureParams> sketches;
    QString error;
};

PointCloudContourFit fitPointCloudContours(const PointCloudContourInput& input, double scale,
    const contour_fitting::ParameterizationOptions& options, const std::function<bool()>& cancelled);
