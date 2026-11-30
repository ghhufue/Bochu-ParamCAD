#pragma once

#include "io/ModelLoader.h"

// STEP (.step / .stp) importer built on OpenCASCADE's STEPControl_Reader.
//
// The reader runs the whole way to a TopoDS_Shape: the file is read, its roots
// are transferred into a shape, and that shape is validated before it is handed
// back. Every step is checked, so a file that reads badly, transfers no roots or
// yields a null shape is reported as a failure instead of showing up as an empty
// model.
//
// The document importer centers the body for editing. Capture can preserve the
// file's placement so its camera calibration shares the STEP coordinate system.
class StepModelLoader final : public ModelLoader
{
public:
    enum class Placement { CenterAtOrigin, Preserve };
    explicit StepModelLoader(Placement placement = Placement::CenterAtOrigin) : m_placement(placement) {}

    bool canLoad(const QString& filePath) const override;
    bool load(const QString& filePath, LoadedModel& model,
              QString& errorMessage) override;

private:
    Placement m_placement;
};
