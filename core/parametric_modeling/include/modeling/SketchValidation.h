#pragma once

#include "modeling/FeatureParams.h"

#include <string>

class TopoDS_Face;

namespace modeling {

// Validates whether a sketch currently defines a planar face suitable for an
// Extrude or Cut. Reference points are ignored. An open sketch is a valid
// document state, but this function returns false until a closed profile exists.
bool validateSketch(const SketchFeatureParams& params, std::string& error);

// Builds a bounded face from a world-space sketch, preserving analytic edges.
bool buildPlanarSketchFace(const SketchFeatureParams& params, TopoDS_Face& face, std::string& error);

}  // namespace modeling
