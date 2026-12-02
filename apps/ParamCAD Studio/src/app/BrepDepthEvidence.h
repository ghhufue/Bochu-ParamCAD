#pragma once
#include <QString>
#include <reconstruction/brep_closure/ClosedBrepReconstructor.h>

QString structuredDepthManifest(const QString& cloudPath, reconstruction::LengthUnit unit);
void inspectBrepDepth(const QString& manifest, const reconstruction::PointStore& points,
    const reconstruction::SurfaceAnalysisResult& analysis, reconstruction::ClosedBrepResult& result,
    const std::function<bool()>& cancelled);
