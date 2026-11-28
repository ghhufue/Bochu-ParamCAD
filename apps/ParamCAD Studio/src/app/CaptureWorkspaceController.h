#pragma once

#include "app/WorkspaceController.h"
#include "app/CaptureController.h"

#include <QPointer>
#include <optional>

class QAction;
class PropertyPanel;
class VTKViewer;
namespace capture {class CaptureSessionController;}

struct CaptureWorkspaceUi
{
    VTKViewer* viewer;
    PropertyPanel* propertyPanel;
    QAction* captureToolAction;
};

// Coordinates capture UI, output sizes and camera feedback during orbit batches.
class CaptureWorkspaceController final : public WorkspaceController
{
    Q_OBJECT
public:
    CaptureWorkspaceController(CaptureController* captureController,
                               const CaptureWorkspaceUi& ui,
                               QWidget* dialogParent, QObject* parent = nullptr);
    void connectUi();
    void captureImage();
    void captureViewport(VTKViewer* viewer);
    void syncCaptureDistance();
    void detachStepViewport(VTKViewer* viewer);
    bool startStructuredScan(bool multipleStations,const QString& outputDirectory={});
    bool structuredScanRunning() const;
    void cancelStructuredScan();
signals:
    void documentViewportRequested();
    void stepViewportRequested(VTKViewer* viewer);
    void stepViewportDismissed(VTKViewer* viewer);
    void captureBusyChanged(bool busy);
    void structuredCaptureCompleted(const QString& directory);
    void structuredCaptureFailed(const QString& error);
    void structuredCaptureCancelled(const QString& directory);

private:
    void capturePhoto();
    void captureOrbit(double distance);
    void chooseStepSource();
    void useMainSource();
    VTKViewer* showCaptureViewport();
    void startRenderedPhotos(VTKViewer* viewer, const std::vector<OrbitRing>& rings, double distance);

    struct RenderedPhotos {
        std::vector<CaptureShot> shots;
        std::vector<OrbitRing> rings;
        QSize size;
    };

    CaptureController* const m_captureController;
    const CaptureWorkspaceUi m_ui;
    capture::CaptureSessionController* m_structured = nullptr;
    QPointer<VTKViewer> m_stepViewer;
    QString m_stepPath;
    std::optional<RenderedPhotos> m_renderedPhotos;
};
