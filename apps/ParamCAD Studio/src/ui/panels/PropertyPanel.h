#pragma once
#include "core/PresentationState.h"

#include <QColor>
#include <QWidget>

#include <array>

class CameraPanel;
class CapturePanel;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QPushButton;
class QTabWidget;
class ReconstructPanel;
class RenderPanel;
class SketchEntityPanel;
class ExternalTriggerPanel;
class PointCloudPanel;
class PointCloudRelationsPanel;
class FeatureDetailsPanel;

class PropertyPanel final : public QWidget
{
    Q_OBJECT

public:
    explicit PropertyPanel(QWidget* parent = nullptr);

    CameraPanel* cameraPanel() const;
    RenderPanel* renderPanel() const;
    CapturePanel* capturePanel() const;
    ReconstructPanel* reconstructPanel() const;
    SketchEntityPanel* sketchEntityPanel() const;
    PointCloudPanel* pointCloudPanel() const;
    PointCloudRelationsPanel* pointCloudRelationsPanel() const;
    ExternalTriggerPanel* externalTriggerPanel() const;
    void showPointCloudProperties();
    void showExternalTrigger();
    void showBoundaryFittingDatasetTrigger();
    FeatureDetailsPanel* featureDetailsPanel() const;
    void showFeatureDetails();
    void showProjectionDebug(QWidget* page);
    void removeProjectionDebug(QWidget* page);
    ObjectPresentation presentation() const;
    void setPresentation(const ObjectPresentation& state);

    void showCapturePanel(bool visible);
    bool isCapturePanelVisible() const;
    void showReconstructPanel(bool visible);
    bool isReconstructPanelVisible() const;
    void showSketchEntityPanel(bool visible);
    bool isSketchEntityPanelVisible() const;

public slots:
    void showObjectProperties();
    void showCameraProperties();

signals:
    void objectTransformChanged(double px, double py, double pz,
                                double rx, double ry, double rz,
                                double sx, double sy, double sz);
    void objectVisibilityChanged(bool visible);
    void objectRepresentationChanged(int representation);
    void objectOpacityChanged(double opacity);
    void objectColorChanged(const QColor& color);
    void objectMetallicChanged(double metallic);
    void objectRoughnessChanged(double roughness);
    void objectMaterialPreviewChanged(bool enabled);

private:
    QWidget* createObjectTab();
    void emitTransform();
    void chooseObjectColor();
    void updateColorButton();

    QTabWidget* m_tabs = nullptr;
    QWidget* m_objectTab = nullptr;
    CameraPanel* m_cameraPanel = nullptr;
    RenderPanel* m_renderPanel = nullptr;
    CapturePanel* m_capturePanel = nullptr;
    ReconstructPanel* m_reconstructPanel = nullptr;
    SketchEntityPanel* m_sketchEntityPanel = nullptr;
    ExternalTriggerPanel* m_externalTriggerPanel = nullptr;
    ExternalTriggerPanel* m_boundaryFittingDatasetPanel = nullptr;
    PointCloudPanel* m_pointCloudPanel = nullptr;
    FeatureDetailsPanel* m_featureDetailsPanel = nullptr;

    std::array<QDoubleSpinBox*, 3> m_position{};
    std::array<QDoubleSpinBox*, 3> m_rotation{};
    std::array<QDoubleSpinBox*, 3> m_scale{};
    QCheckBox* m_visible = nullptr;
    QComboBox* m_representation = nullptr;
    QDoubleSpinBox* m_opacity = nullptr;
    QPushButton* m_colorButton = nullptr;
    QDoubleSpinBox* m_metallic = nullptr;
    QDoubleSpinBox* m_roughness = nullptr;
    QCheckBox* m_materialPreview = nullptr;
    QColor m_objectColor{71, 145, 214};
};
