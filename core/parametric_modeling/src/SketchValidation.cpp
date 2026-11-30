#include "modeling/SketchValidation.h"

#include "occt/Builders.h"

#include <Standard_Failure.hxx>
#include <TopoDS_Face.hxx>

namespace modeling {

bool validateSketch(const SketchFeatureParams& params, std::string& error) {
    TopoDS_Face profile;
    return occt::buildSketchFace(
        params,
        occt::datumPlaneFrame(DatumPlane::XY),
        profile,
        error);
}

bool buildPlanarSketchFace(const SketchFeatureParams& params, TopoDS_Face& face, std::string& error) {
    face.Nullify();
    error.clear();
    const auto* plane = std::get_if<Plane3d>(&params.plane);
    if (!plane) {
        error = "A bounded planar face needs an explicit world-space sketch plane";
        return false;
    }
    try {
        const gp_Pnt origin(plane->origin.x, plane->origin.y, plane->origin.z);
        const gp_Dir normal(plane->normal.x, plane->normal.y, plane->normal.z);
        const gp_Dir direction(plane->xDirection.x, plane->xDirection.y, plane->xDirection.z);
        const auto y = normal.Crossed(direction);
        return occt::buildSketchFace(params, {origin, y.Crossed(normal), y, normal}, face, error);
    } catch (const Standard_Failure& failure) {
        error = failure.what();
        return false;
    }
}

}  // namespace modeling
