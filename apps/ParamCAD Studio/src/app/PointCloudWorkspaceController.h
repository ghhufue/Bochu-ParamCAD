#pragma once

#include "app/WorkspaceController.h"
#include <modeling/ModelPatch.h>
#include <reconstruction/brep_closure/ClosedBrepReconstructor.h>
#include <reconstruction/data/PointStore.h>
#include <reconstruction/surface/SurfaceAnalysis.h>
#include <QPointer>
#include <QStringList>
#include <QJsonObject>
#include <map>
#include <memory>

class QAction;
class QLabel;
class QPushButton;
class QComboBox;
class CadReconstructionTask;
struct CadReconstructionResult;
class ModelingController;
class ModelingPanel;
class PointCloudDocument;
class PointCloudRelationsPanel;
class PropertyPanel;
class ReconstructionController;
struct ReconstructRequest;
class ScenePanel;
class QThread;
class VTKViewer;
struct BrepStepSession;
struct PointCloudContourInput;
struct PointCloudContourFit;
namespace reconstruction { enum class ProjectionPath; }

struct PointCloudWorkspaceUi
{
    VTKViewer* viewer;
    ModelingPanel* modelingPanel;
    PointCloudRelationsPanel* relationsPanel;
    ScenePanel* scenePanel;
    PropertyPanel* propertyPanel;
    QAction* analyzeCadSurfacesAction;
    QAction* reconstructCadAction;
    QAction* cancelCadAction;
    QAction* reconstructToolAction;
    QAction* projectionDebugAction;
};

// Owns cloud editing/analysis and the UI side of photo and CAD reconstruction.
class PointCloudWorkspaceController final : public WorkspaceController
{
    Q_OBJECT
public:
    PointCloudWorkspaceController(PointCloudDocument* document,
                                  ModelingController* modelingController,
                                  ReconstructionController* reconstructionController,
                                  const PointCloudWorkspaceUi& ui,
                                  QWidget* dialogParent, QObject* parent = nullptr);
    ~PointCloudWorkspaceController() override;
    void connectUi();
    void openPointCloud();
    void importPointCloudFromFile(const QString& filePath);
    void loadPointCloudFromFile(const QString& filePath);
    void reconstructCadSurfaces();
    void reconstructCad();
    void reconstructCadLegacy();
    void reconstructCadWithoutProjection();
    std::shared_ptr<const BrepStepSession> snapshotBrepStep();
    void runProjectionDebug();
    void cancelCadReconstruction();
    void prepareProjectReplacement();
    bool commandBusy() const;
    bool reconstructionCacheInUse() const;
    bool dispatchCliOperation(const QString& command,const QStringList& arguments,QString& error);
signals:
    // Emitted only after the ordinary UI result handlers apply/reject the result.
    void cliOperationFinished(const QJsonObject& result);
    void contourSketchCreated(modeling::FeatureId id);
    void brepInspectionReady(const CadReconstructionResult& result, const QString& sourceName, bool openTab);
    void brepStepInputsChanged();

private:
    enum class CadPath { ClosedBrep, Parametric, LegacyAssembly };
    void startCadReconstruction(CadPath path);
    void startProjectionDebug(reconstruction::ProjectionPath path, bool inspectOnly);
    void clearProjectionDebugResult();
    std::optional<reconstruction::LengthUnit> confirmCloudUnit();
    void showProjectionDebugResult(const CadReconstructionResult& result);
    void updateCadActions();
    void clearStaleCadPreview();
    void inspectCloudBoundary(int regionId);
    void invalidateContourPreview();
    void closeContourInspection();
    void startContourFit(double tolerance, int maximumEdges, bool recognizeCircles,
                         bool engineering, double maximumLineTolerance, double circleTolerance);
    void createContourSketch();
    void confirmContourForBrep(bool confirmed);
    void frameImportedCloud(const QString& filePath);
    void reportCloudLoadError(const QString& error);
    void onCadReconstructionFinished(const CadReconstructionResult& result);
    void startPointCloudAnalysis(int regionId = 0, bool recordUndo = true, bool prepareCad = false);
    void startRelationInference(bool recordUndo = true, bool prepareCad = false);
    void startAnalysisExport();
    void startAnalysisExportTo(const QString& path);
    void finishCliOperation(bool success,const QString& error={},QJsonObject details={});
    void startReconstruction(const ReconstructRequest& request);
    void onReconstructionFinished(const QString& pointCloudPath, int pointCount,
                                  const QString& cameraMode, bool dense);
    void refreshDownsampleControls();
    void applyDownsample(double voxelSizeMm);
    void finishDownsample(const QString& root, const QString& target, double voxelSizeMm);
    bool switchActiveCloud(const QString& path, QString& error);

    PointCloudDocument* const m_document;
    ModelingController* const m_modelingController;
    ReconstructionController* const m_reconstructionController;
    const PointCloudWorkspaceUi m_ui;
    QThread* m_analysisThread = nullptr;
    QThread* m_downsampleThread = nullptr;
    QThread* m_exportThread = nullptr;
    QThread* m_importThread = nullptr;
    QThread* m_contourFitThread = nullptr;
    std::shared_ptr<const PointCloudContourInput> m_contourInput;
    std::shared_ptr<const PointCloudContourFit> m_contourPreview;
    std::optional<double> m_contourUnitScale;
    quint64 m_contourFitRevision = 0;
    int m_contourRegionId = 0;
    quint64 m_contourSurfaceRevision = 0;
    quint64 m_confirmedContourRevision = 0;
    struct ConfirmedContour {
        QJsonObject surfaceParameters;
        reconstruction::BrepPlanarBoundary boundary;
    };
    std::map<int, ConfirmedContour> m_confirmedContours;
    QString m_pendingImport;
    quint64 m_importGeneration = 0;
    CadReconstructionTask* m_cadTask;
    QPointer<QWidget> m_projectionPage;
    QPointer<QWidget> m_projectionReport;
    QPointer<QLabel> m_projectionStatus;
    QPointer<QPushButton> m_runProjection;
    QPointer<QPushButton> m_inspectProjection;
    QPointer<QComboBox> m_projectionMode;
    bool m_startingCad = false;
    bool m_cadOverwriteManual = false;
    bool m_analyseAfterCad = false;
    bool m_inferAfterCad = false;
    double m_cadPreviewScale = 1;
    std::size_t m_cadPreviewSurfaces = 0;
    bool m_cadPreviewSolid = false;
    quint64 m_cadCloudRevision = 0;
    quint64 m_cadBodyRevision = 0;
    modeling::ModelRevision m_cadModelRevision = 0;
    QString m_cadSourcePath;
    std::optional<reconstruction::SurfaceAnalysisResult> m_surfaceAnalysis;
    QJsonObject m_surfaceSupportReport;
    QByteArray m_surfaceSupportReportFingerprint;
    QString m_cliOperation;
};
