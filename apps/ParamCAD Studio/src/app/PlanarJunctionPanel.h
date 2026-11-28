#pragma once

#include "io/AnalysisBundleReader.h"

#include <QPointer>
#include <QWidget>
#include <vtkSmartPointer.h>

#include <memory>

namespace multiview { struct PreparedPhotoEdges; }

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QPushButton;
class QThread;
class FacePhotoDialog;
class PointCloudDocument;
class VTKViewer;
class vtkActor;

class PlanarJunctionPanel final : public QWidget
{
    Q_OBJECT
public:
    PlanarJunctionPanel(PointCloudDocument* document, VTKViewer* documentViewer, QWidget* parent);
    ~PlanarJunctionPanel() override;

    bool openBundle(const QString& directory, QString& error);
    VTKViewer* viewport() const;
    void preparePhotos();
    void inspectPreparedPhotos(int id);

signals:
    void viewportRequested(VTKViewer* viewport);
    void boundaryInspectionRequested(int region);
    void photoStateChanged(bool detecting, bool ready, const QString& status);

private:
    struct SurfaceActors {
        int id;
        vtkSmartPointer<vtkActor> surface, boundary;
    };
    struct IntersectionActor {
        int first, second;
        vtkSmartPointer<vtkActor> actor;
    };

    void useDocument();
    void listPlanes(const std::vector<AnalysisBundlePlaneEntry>& entries);
    void updateFitAction();
    void fitSelected();
    void inspectPhotos();
    void inspectPhotoViews(int id, const QString& manifest,
                           std::shared_ptr<const multiview::PreparedPhotoEdges> prepared);
    void updatePhotoState();
    void showPreview();
    void showFit(const reconstruction::PlanarSurfaceJunctionResult& result);
    void clearFit();
    void updateVisibility();
    QString planeName(int id) const;

    PointCloudDocument* const m_document;
    VTKViewer* const m_documentViewer;
    QPointer<VTKViewer> m_viewer;
    QPointer<FacePhotoDialog> m_photoDialog;
    QPushButton* m_openBundle;
    QPushButton* m_useDocument;
    QPushButton* m_openPreview;
    QPushButton* m_fitCamera;
    QLineEdit* m_filter;
    QListWidget* m_planes;
    QComboBox* m_visibleFace;
    QPushButton* m_fit;
    QPushButton* m_inspectBoundary;
    QPushButton* m_inspectPhotos;
    QCheckBox* m_boundaries;
    QCheckBox* m_intersections;
    QLabel* m_status;
    QPlainTextEdit* m_report;
    QThread* m_worker = nullptr;
    QThread* m_photoWorker = nullptr;
    QString m_bundle;
    QString m_photoManifest;
    QString m_photoDirectory, m_photoStatus;
    quint64 m_photoGeneration = 0;
    std::shared_ptr<const multiview::PreparedPhotoEdges> m_preparedPhotos;
    quint64 m_surfaceRevision = 0;
    std::vector<SurfaceActors> m_surfaces;
    std::vector<IntersectionActor> m_seams;
};
