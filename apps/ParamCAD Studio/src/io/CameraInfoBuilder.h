#pragma once

#include <QString>
#include <QStringList>

class QJsonObject;

// Outcome of turning a capture folder into a COLMAP CameraInfo file. When the
// folder cannot be described by the capture metadata the caller leaves
// --camera-info off entirely and lets COLMAP estimate the cameras instead; that
// is a normal result, not a failure.
struct CameraInfoBuildResult
{
    bool built = false;
    int totalImages = 0;
    int posedImages = 0;
    QString cameraMode; // "provided" | "estimated"
    QString skipReason; // set when built is false
};

// Converts aggregate manifest v2 camera records (preferred) or legacy capture
// sidecars (fallback) into the CameraInfo JSON that core/reconstruction consumes.
//
// COLMAP camera axes are +X right, +Y down, +Z forward, so the rotation stored
// as camera_to_world maps the camera basis onto the world basis.
class CameraInfoBuilder
{
public:
    // Image file names in directory, sorted; the extension set matches COLMAP.
    static QStringList findImages(const QString& directory);

    // Reads native capture metadata without starting reconstruction or writing a file.
    static CameraInfoBuildResult readCapture(const QString& imageDirectory, QJsonObject& output);

    // Writes outputJsonPath when every image has a usable perspective sidecar
    // and there are at least two of them. Returns false only for a real error.
    static CameraInfoBuildResult build(const QString& imageDirectory,
                                       const QString& outputJsonPath,
                                       QString& error);
};
