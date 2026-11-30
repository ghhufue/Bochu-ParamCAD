#include "ui/panels/PropertyPanel.h"
#include <QSignalBlocker>

#include "ui/panels/CameraPanel.h"
#include "ui/panels/CapturePanel.h"
#include "ui/panels/ReconstructPanel.h"
#include "ui/panels/RenderPanel.h"
#include "ui/panels/SketchEntityPanel.h"
#include "ui/panels/ExternalTriggerPanel.h"
#include "ui/panels/PointCloudPanel.h"
#include "ui/panels/FeatureDetailsPanel.h"

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTabWidget>
#include <QVBoxLayout>

namespace
{
QDoubleSpinBox* makeTransformSpinBox(QWidget* parent, double minimum, double maximum,
                                     double value, double step)
{
    auto* spinBox = new QDoubleSpinBox(parent);
    spinBox->setRange(minimum, maximum);
    spinBox->setDecimals(3);
    spinBox->setSingleStep(step);
    spinBox->setValue(value);
    return spinBox;
}
QWidget* makeVectorEditor(const std::array<QDoubleSpinBox*, 3>& fields, QWidget* parent)
{
    auto* editor = new QWidget(parent);
    auto* layout = new QHBoxLayout(editor);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(3);
    const QStringList axes{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")};
    for (int index = 0; index < 3; ++index) {
        layout->addWidget(new QLabel(axes[index], editor));
        layout->addWidget(fields[static_cast<std::size_t>(index)], 1);
    }
    return editor;
}
}

PropertyPanel::PropertyPanel(QWidget* parent)
    : QWidget(parent)
    , m_tabs(new QTabWidget(this))
    , m_cameraPanel(new CameraPanel(this))
    , m_renderPanel(new RenderPanel(this))
    , m_capturePanel(new CapturePanel(this))
    , m_reconstructPanel(new ReconstructPanel(this))
    , m_sketchEntityPanel(new SketchEntityPanel(this))
    , m_externalTriggerPanel(new ExternalTriggerPanel(this))
    , m_pointCloudPanel(new PointCloudPanel(this))
    , m_featureDetailsPanel(new FeatureDetailsPanel(this))
{
    // The sketch editor is built detached from the tab widget, so it has to stay
    // hidden until showSketchEntityPanel() inserts it. A child widget that is
    // never laid out would otherwise float at the panel's top-left corner and
    // paint its "No entity selected" line straight over the tab bar.
    m_sketchEntityPanel->hide();
    // Capture and Reconstruct are the same kind of tool page, so they must start
    // hidden too; otherwise they float over the tab bar from start-up.
    m_capturePanel->hide();
    m_reconstructPanel->hide();
    m_externalTriggerPanel->hide();

    m_objectTab = createObjectTab();
    // Like the sketch editor below, the Object page is built detached from the tab
    // widget and only inserted once the Model node is picked; a child that is never
    // laid out would float at the panel's top-left corner and paint its Transform
    // and Display groups straight over the tab bar.
    m_objectTab->hide();
    m_tabs->addTab(m_cameraPanel, tr("相机"));
    m_tabs->addTab(m_renderPanel, tr("渲染"));
    m_tabs->addTab(m_pointCloudPanel, tr("点云"));
    m_tabs->addTab(m_featureDetailsPanel, tr("特征"));
    // Capture and Reconstruct are tools, not permanent tabs: they are inserted
    // on demand.

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(m_tabs);
}

CameraPanel* PropertyPanel::cameraPanel() const
{
    return m_cameraPanel;
}

PointCloudPanel* PropertyPanel::pointCloudPanel() const { return m_pointCloudPanel; }
PointCloudRelationsPanel* PropertyPanel::pointCloudRelationsPanel() const { return m_pointCloudPanel->relationsPanel(); }
ExternalTriggerPanel* PropertyPanel::externalTriggerPanel() const { return m_externalTriggerPanel; }
void PropertyPanel::showPointCloudProperties() { m_tabs->setCurrentWidget(m_pointCloudPanel); }
void PropertyPanel::showExternalTrigger()
{
    // Configuration edits should apply without restarting the client.
    m_externalTriggerPanel->reloadConfiguration();
    if (m_tabs->indexOf(m_externalTriggerPanel) < 0)
        m_tabs->addTab(m_externalTriggerPanel, tr("STEP 采样"));
    m_tabs->setCurrentWidget(m_externalTriggerPanel);
}

void PropertyPanel::showBoundaryFittingDatasetTrigger()
{
    if (!m_boundaryFittingDatasetPanel) {
        m_boundaryFittingDatasetPanel = new ExternalTriggerPanel(
            this, QStringLiteral("buildBoundaryFittingDataset"),
            QStringLiteral("validation/boundaryFittingDataset"));
        m_boundaryFittingDatasetPanel->setObjectName(QStringLiteral("boundaryFittingDatasetTriggerPanel"));
        m_tabs->addTab(m_boundaryFittingDatasetPanel, tr("边界拟合数据"));
    } else {
        m_boundaryFittingDatasetPanel->reloadConfiguration();
    }
    m_tabs->setCurrentWidget(m_boundaryFittingDatasetPanel);
}

FeatureDetailsPanel* PropertyPanel::featureDetailsPanel() const { return m_featureDetailsPanel; }
void PropertyPanel::showFeatureDetails() { m_tabs->setCurrentWidget(m_featureDetailsPanel); }

void PropertyPanel::showProjectionDebug(QWidget* page)
{
    if (m_tabs->indexOf(page) < 0) m_tabs->addTab(page, tr("投影调试"));
    m_tabs->setCurrentWidget(page);
}

void PropertyPanel::removeProjectionDebug(QWidget* page)
{
    const int index = m_tabs->indexOf(page);
    if (index >= 0) {
        m_tabs->removeTab(index);
        // removeTab() only detaches the page: it stays a visible child at its
        // last geometry and would float over the tab bar as a tiny strip.
        page->hide();
    }
}

RenderPanel* PropertyPanel::renderPanel() const
{
    return m_renderPanel;
}

CapturePanel* PropertyPanel::capturePanel() const
{
    return m_capturePanel;
}

ReconstructPanel* PropertyPanel::reconstructPanel() const
{
    return m_reconstructPanel;
}

SketchEntityPanel* PropertyPanel::sketchEntityPanel() const
{
    return m_sketchEntityPanel;
}

void PropertyPanel::showCapturePanel(bool visible)
{
    const int index = m_tabs->indexOf(m_capturePanel);
    if (visible) {
        if (index < 0) {
            // removeTab() only detaches the page, so the panel keeps its shot
            // list, output directory and orbit settings across a hide/show.
            m_tabs->addTab(m_capturePanel, tr("拍摄"));
        }
        m_tabs->setCurrentWidget(m_capturePanel);
    } else if (index >= 0) {
        m_tabs->removeTab(index);
        m_capturePanel->hide();
    }
}

bool PropertyPanel::isCapturePanelVisible() const
{
    return m_tabs->indexOf(m_capturePanel) >= 0;
}

void PropertyPanel::showReconstructPanel(bool visible)
{
    const int index = m_tabs->indexOf(m_reconstructPanel);
    if (visible) {
        if (index < 0) {
            // Detaching keeps the paths and options across a hide/show.
            m_tabs->addTab(m_reconstructPanel, tr("重建"));
        }
        m_tabs->setCurrentWidget(m_reconstructPanel);
    } else if (index >= 0) {
        m_tabs->removeTab(index);
        m_reconstructPanel->hide();
    }
}

bool PropertyPanel::isReconstructPanelVisible() const
{
    return m_tabs->indexOf(m_reconstructPanel) >= 0;
}

void PropertyPanel::showSketchEntityPanel(bool visible)
{
    const int index = m_tabs->indexOf(m_sketchEntityPanel);
    if (visible) {
        if (index < 0) {
            // Like Capture and Reconstruct, the sketch editor is a tool page: it
            // is detached rather than destroyed so the fields keep their state.
            m_tabs->addTab(m_sketchEntityPanel, tr("草图"));
        }
        m_tabs->setCurrentWidget(m_sketchEntityPanel);
    } else if (index >= 0) {
        m_tabs->removeTab(index);
        m_sketchEntityPanel->hide();
    }
}

bool PropertyPanel::isSketchEntityPanelVisible() const
{
    return m_tabs->indexOf(m_sketchEntityPanel) >= 0;
}

void PropertyPanel::showObjectProperties()
{
    // Inserting rather than switching: the page joins the tabs the first time the
    // Model node is picked, and detaching keeps the transform fields across runs.
    if (m_tabs->indexOf(m_objectTab) < 0) {
        m_tabs->insertTab(0, m_objectTab, tr("对象"));
    }
    m_tabs->setCurrentWidget(m_objectTab);
}

void PropertyPanel::showCameraProperties()
{
    m_tabs->setCurrentWidget(m_cameraPanel);
}

QWidget* PropertyPanel::createObjectTab()
{
    auto* tab = new QWidget(this);

    for (auto*& field : m_position) {
        field = makeTransformSpinBox(tab, -100000.0, 100000.0, 0.0, 0.1);
    }
    for (auto*& field : m_rotation) {
        field = makeTransformSpinBox(tab, -360.0, 360.0, 0.0, 1.0);
        field->setSuffix(QStringLiteral("°"));
    }
    for (auto*& field : m_scale) {
        field = makeTransformSpinBox(tab, 0.001, 1000.0, 1.0, 0.1);
    }

    auto* transformGroup = new QGroupBox(tr("变换"), tab);
    auto* transformForm = new QFormLayout(transformGroup);
    transformForm->addRow(tr("位置"), makeVectorEditor(m_position, transformGroup));
    transformForm->addRow(tr("旋转"), makeVectorEditor(m_rotation, transformGroup));
    transformForm->addRow(tr("缩放"), makeVectorEditor(m_scale, transformGroup));

    m_visible = new QCheckBox(tr("可见"), tab);
    m_visible->setChecked(true);
    m_representation = new QComboBox(tab);
    m_representation->addItems({tr("表面"), tr("线框"), tr("点")});
    m_opacity = makeTransformSpinBox(tab, 0.0, 1.0, 1.0, 0.05);
    m_colorButton = new QPushButton(tab);
    updateColorButton();

    auto* displayGroup = new QGroupBox(tr("显示"), tab);
    auto* displayForm = new QFormLayout(displayGroup);
    displayForm->addRow(QString(), m_visible);
    displayForm->addRow(tr("表示方式"), m_representation);
    displayForm->addRow(tr("不透明度"), m_opacity);
    displayForm->addRow(tr("颜色"), m_colorButton);

    // One material serves the viewport preview and the structured-light
    // capture, so what is seen on screen is what the scan will be lit with.
    m_metallic = makeTransformSpinBox(tab, 0.0, 1.0, 0.9, 0.05);
    m_roughness = makeTransformSpinBox(tab, 0.04, 1.0, 0.4, 0.05);
    m_metallic->setObjectName("materialMetallic");
    m_roughness->setObjectName("materialRoughness");
    m_materialPreview = new QCheckBox(tr("材质打光预览"), tab);
    m_materialPreview->setObjectName("materialPreview");
    m_materialPreview->setChecked(true);
    m_materialPreview->setToolTip(
        tr("用结构光投影器模型为模型打光；关闭后恢复普通着色。"));
    auto* materialGroup = new QGroupBox(tr("材质"), tab);
    auto* materialForm = new QFormLayout(materialGroup);
    materialForm->addRow(tr("金属度"), m_metallic);
    materialForm->addRow(tr("粗糙度"), m_roughness);
    materialForm->addRow(QString(), m_materialPreview);
    auto* materialHint =
        new QLabel(tr("基色取上面的对象颜色。这组参数同时用于视口预览和结构光拍摄。"),
                   materialGroup);
    materialHint->setWordWrap(true);
    materialForm->addRow(materialHint);

    auto* layout = new QVBoxLayout(tab);
    layout->addWidget(transformGroup);
    layout->addWidget(displayGroup);
    layout->addWidget(materialGroup);
    layout->addStretch();

    const auto connectTransformFields = [this](const auto& fields) {
        for (QDoubleSpinBox* field : fields) {
            connect(field, qOverload<double>(&QDoubleSpinBox::valueChanged),
                    this, [this](double) { emitTransform(); });
        }
    };
    connectTransformFields(m_position);
    connectTransformFields(m_rotation);
    connectTransformFields(m_scale);

    connect(m_visible, &QCheckBox::toggled, this, &PropertyPanel::objectVisibilityChanged);
    connect(m_representation, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &PropertyPanel::objectRepresentationChanged);
    connect(m_opacity, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &PropertyPanel::objectOpacityChanged);
    connect(m_colorButton, &QPushButton::clicked, this, &PropertyPanel::chooseObjectColor);
    connect(m_metallic, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &PropertyPanel::objectMetallicChanged);
    connect(m_roughness, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &PropertyPanel::objectRoughnessChanged);
    connect(m_materialPreview, &QCheckBox::toggled,
            this, &PropertyPanel::objectMaterialPreviewChanged);

    return tab;
}

void PropertyPanel::emitTransform()
{
    emit objectTransformChanged(
        m_position[0]->value(), m_position[1]->value(), m_position[2]->value(),
        m_rotation[0]->value(), m_rotation[1]->value(), m_rotation[2]->value(),
        m_scale[0]->value(), m_scale[1]->value(), m_scale[2]->value());
}

ObjectPresentation PropertyPanel::presentation() const
{
    ObjectPresentation state;
    for (size_t i=0;i<3;++i) { state.position[i]=m_position[i]->value(); state.rotation[i]=m_rotation[i]->value(); state.scale[i]=m_scale[i]->value(); }
    state.visible=m_visible->isChecked(); state.representation=m_representation->currentIndex();
    state.opacity=m_opacity->value(); state.color=m_objectColor;
    if (m_metallic) state.metallic=m_metallic->value();
    if (m_roughness) state.roughness=m_roughness->value();
    if (m_materialPreview) state.materialPreview=m_materialPreview->isChecked();
    return state;
}
void PropertyPanel::setPresentation(const ObjectPresentation& state)
{
    const QSignalBlocker block(this);
    for (size_t i=0;i<3;++i) { m_position[i]->setValue(state.position[i]); m_rotation[i]->setValue(state.rotation[i]); m_scale[i]->setValue(state.scale[i]); }
    m_visible->setChecked(state.visible); m_representation->setCurrentIndex(state.representation);
    m_opacity->setValue(state.opacity); m_objectColor=state.color; updateColorButton();
    if (m_metallic) m_metallic->setValue(state.metallic);
    if (m_roughness) m_roughness->setValue(state.roughness);
    if (m_materialPreview) m_materialPreview->setChecked(state.materialPreview);
}

void PropertyPanel::chooseObjectColor()
{
    const QColor color = QColorDialog::getColor(m_objectColor, this, tr("对象颜色"));
    if (!color.isValid()) {
        return;
    }
    m_objectColor = color;
    updateColorButton();
    emit objectColorChanged(color);
}

void PropertyPanel::updateColorButton()
{
    if (!m_colorButton) {
        return;
    }
    m_colorButton->setText(m_objectColor.name(QColor::HexRgb));
    m_colorButton->setStyleSheet(QStringLiteral(
        "QPushButton { border-left: 18px solid %1; }").arg(m_objectColor.name()));
}
