#include "ui/panels/PointCloudRelationsPanel.h"

#include <reconstruction/settings/ModuleConfig.h>

#include <QAbstractItemView>
#include <QAction>
#include <QActionGroup>
#include <QFileInfo>
#include <QMenu>
#include <QScrollArea>
#include <QToolButton>
#include <QComboBox>
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QVBoxLayout>
#include <vtkPolyData.h>

#include <algorithm>
#include <set>
#include <QCoreApplication>

namespace {
enum Kind { Category = 0, Region = 1, Relation = 2, PointList = 3, Point = 4, More = 5, DirectionGroup, MoreRelations };
constexpr int KindRole = Qt::UserRole, IdRole = Qt::UserRole + 1, OffsetRole = Qt::UserRole + 2, GroupKeyRole = Qt::UserRole + 3;
constexpr int PageSize = 200;
// Built on first use so the names are translated after the UI language is
// installed; a namespace-scope table would be fixed before main() runs.
const std::vector<std::pair<QString, QString>>& geometries()
{
    static const std::vector<std::pair<QString, QString>> values{
        {"cuboid", QCoreApplication::translate("PointCloudRelationsPanel", "长方体集合")}, {"plane", QCoreApplication::translate("PointCloudRelationsPanel", "平面")}, {"sphere", QCoreApplication::translate("PointCloudRelationsPanel", "球面")},
        {"cylinder", QCoreApplication::translate("PointCloudRelationsPanel", "圆柱面")}, {"cone", QCoreApplication::translate("PointCloudRelationsPanel", "圆锥面")}, {"ring", QCoreApplication::translate("PointCloudRelationsPanel", "环面")}};
    return values;
}
const std::vector<std::pair<QString, QString>>& relationTypes()
{
    static const std::vector<std::pair<QString, QString>> values{
        {"parallel", QCoreApplication::translate("PointCloudRelationsPanel", "平行")}, {"perpendicular", QCoreApplication::translate("PointCloudRelationsPanel", "垂直")}, {"adjacent", QCoreApplication::translate("PointCloudRelationsPanel", "邻近 / 相邻")},
        {"intersect", QCoreApplication::translate("PointCloudRelationsPanel", "相交")}, {"coaxial", QCoreApplication::translate("PointCloudRelationsPanel", "同轴")}, {"tangent", QCoreApplication::translate("PointCloudRelationsPanel", "相切")},
        {"same_radius", QCoreApplication::translate("PointCloudRelationsPanel", "等半径")}, {"coplanar", QCoreApplication::translate("PointCloudRelationsPanel", "共面")}};
    return values;
}
QString label(const std::vector<std::pair<QString, QString>>& values, const QString& key)
{
    if(key=="part")return QCoreApplication::translate("PointCloudRelationsPanel", "部件候选");
    for (const auto& [value, text] : values) if (value == key) return text;
    return key;
}
QTreeWidgetItem* node(QTreeWidgetItem* parent, const QStringList& labels, int kind, qint64 id)
{
    auto* item = new QTreeWidgetItem(parent, labels);
    item->setData(0, KindRole, kind); item->setData(0, IdRole, id);
    for (int column = 0; column < labels.size(); ++column)
        item->setToolTip(column, labels.join(QStringLiteral(" · ")));
    return item;
}
QString itemKey(QTreeWidgetItem* item)
{
    if (item && item->data(0, KindRole).toInt() == DirectionGroup) return item->data(0, GroupKeyRole).toString();
    return item ? QStringLiteral("%1:%2:%3").arg(item->data(0, KindRole).toInt())
        .arg(item->data(0, IdRole).toLongLong()).arg(item->text(0)) : QString();
}
QDoubleSpinBox* tolerance(QWidget* parent, double value)
{
    auto* spin = new QDoubleSpinBox(parent);
    spin->setDecimals(6); spin->setRange(0.000001, 1.0e12); spin->setValue(value);
    return spin;
}
}

PointCloudRelationsPanel::PointCloudRelationsPanel(QWidget* parent) : QWidget(parent)
{
    setObjectName("pointCloudRelationsPanel");
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 6, 6, 6); layout->setSpacing(6);
    m_source = new QLabel(this); m_source->setWordWrap(true);
    m_summary = new QLabel(tr("请先打开点云"), this); m_summary->setWordWrap(true);
    m_selection = new QLabel(this); m_selection->setWordWrap(true);
    m_selection->setObjectName("pointCloudSelectionSummary");
    layout->addWidget(m_source); layout->addWidget(m_summary); layout->addWidget(m_selection);
    m_pages = new QTabWidget(this); m_pages->setObjectName("pointCloudPages");
    layout->addWidget(m_pages, 1);

    const auto makeAction = [this](const QString& text, const char* name) {
        auto* result = new QAction(text, this); result->setObjectName(name); return result;
    };
    m_newRegion = makeAction(tr("从选区新建集合…"), "createPointCollectionAction");
    m_editRegion = makeAction(tr("编辑名称 / 模板…"), "editPointCollectionAction");
    m_showSurface = makeAction(tr("显示表面"), "showCloudRegionSurfaceAction");
    m_showPoints = makeAction(tr("显示原始点云"), "showCloudRegionPointsAction");
    m_inspectBoundary = makeAction(tr("查看平面边界"), "inspectCloudRegionBoundaryAction");
    connect(m_inspectBoundary, &QAction::triggered, this,
        [this] { emit boundaryInspectionRequested(selectedRegion()); });
    m_inspectPhotos = makeAction(tr("在照片中查看轮廓"), "inspectCloudRegionPhotosAction");
    connect(m_inspectPhotos, &QAction::triggered, this,
        [this] { emit facePhotoInspectionRequested(selectedRegion()); });
    auto* displayMode = new QActionGroup(this);
    for (auto* action : {m_showSurface, m_showPoints}) { action->setCheckable(true); displayMode->addAction(action); }
    m_showSurface->setToolTip(tr("按集合的拟合曲面显示，隐藏被表面覆盖的点；其余点保留为点云，无需闭合实体。"));
    connect(m_showSurface, &QAction::triggered, this, [this] { emit regionSurfaceDisplayRequested(selectedRegion(), true); });
    connect(m_showPoints, &QAction::triggered, this, [this] { emit regionSurfaceDisplayRequested(selectedRegion(), false); });
    m_refit = makeAction(tr("按此集合模板重建"), "rebuildSelectedTemplateAction");
    m_append = makeAction(tr("加入当前选区"), "appendCloudSelectionAction");
    m_replace = makeAction(tr("以当前选区替换成员"), "replaceCloudCollectionAction");
    m_unassign = makeAction(tr("解除选中点的归属"), "unassignCloudSelectionAction");
    m_removeRegion = makeAction(tr("删除集合（保留点）"), "removePointCollectionAction");
    m_deleteRegionPoints = makeAction(tr("删除集合内所有点"), "deleteRegionPointsAction");
    m_deleteSelected = makeAction(tr("删除选中点"), "deleteSelectedCloudPointsAction");
    m_addRelation = makeAction(tr("添加关系…"), "addCloudRelationAction");
    m_editRelation = makeAction(tr("编辑关系…"), "editCloudRelationAction");
    m_removeRelation = makeAction(tr("删除关系（保留点和集合）"), "removeCloudRelationAction");
    m_undo = makeAction(tr("撤销点云编辑"), "undoCloudEditAction");

    auto* collections = new QWidget(m_pages);
    auto* collectionLayout = new QVBoxLayout(collections);
    collectionLayout->setContentsMargins(4, 6, 4, 4);
    auto* collectionTools = new QHBoxLayout;
    m_filter = new QLineEdit(collections);
    m_filter->setObjectName("cloudCollectionFilter");
    m_filter->setPlaceholderText(tr("搜索集合"));
    auto* assignment = new QToolButton(collections);
    assignment->setText(tr("选区归属")); assignment->setObjectName("cloudAssignmentButton");
    assignment->setPopupMode(QToolButton::InstantPopup);
    auto* assignments = new QMenu(assignment);
    assignments->addAction(m_newRegion); assignments->addAction(m_append);
    assignments->addAction(m_replace); assignments->addAction(m_unassign);
    assignment->setMenu(assignments);
    collectionTools->addWidget(m_filter, 1); collectionTools->addWidget(assignment);
    collectionLayout->addLayout(collectionTools);
    auto* allBoundaries = new QCheckBox(tr("显示全部候选边界"), collections);
    allBoundaries->setObjectName("showAllAssemblyBoundaries");
    allBoundaries->setToolTip(tr("默认显示已闭合部件和当前选中集合的边界；勾选后查看所有开放候选。"));
    connect(allBoundaries, &QCheckBox::toggled, this, &PointCloudRelationsPanel::showAllBoundariesChanged);
    collectionLayout->addWidget(allBoundaries);
    const auto makeTree = [this](QWidget* parent, const char* name) {
        auto* tree = new QTreeWidget(parent); tree->setObjectName(name);
        tree->setHeaderLabels({tr("集合 / 关系"), tr("类型 / 来源"), tr("点数")});
        tree->setMinimumHeight(180); tree->setUniformRowHeights(true); tree->setIndentation(14);
        tree->setSelectionMode(QAbstractItemView::SingleSelection);
        tree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
        tree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        tree->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
        tree->setContextMenuPolicy(Qt::CustomContextMenu);
        connect(tree, &QTreeWidget::customContextMenuRequested, this,
            [this, tree](const QPoint& pos) { showContextMenu(tree, pos); });
        connect(tree, &QTreeWidget::currentItemChanged, this, [this, tree](QTreeWidgetItem* item) {
            m_activeTree = tree; updateActions();
            if (!item) return;
            const int kind = item->data(0, KindRole).toInt();
            const auto id = item->data(0, IdRole).toLongLong();
            if (kind == Region || kind == PointList) emit regionSelected(static_cast<int>(id));
            if (kind == Relation) emit relationSelected(static_cast<int>(id));
            if (kind == DirectionGroup) {
                m_pickedRegion = 0;
                emit relationGroupSelected(m_relationGrouping.groups[static_cast<std::size_t>(id)].members);
            }
        });
        connect(tree, &QTreeWidget::itemDoubleClicked, this, [this, tree](QTreeWidgetItem* item) {
            if (item->data(0, KindRole).toInt() == Region && item->data(0, IdRole).toInt() > 0) editRegion();
            else if (item->data(0, KindRole).toInt() == Relation) editRelation(false);
            else if (tree == m_tree && item->data(0, KindRole).toInt() == DirectionGroup)
                openRelationGroup(static_cast<std::size_t>(item->data(0, IdRole).toLongLong()));
        });
        return tree;
    };
    m_tree = makeTree(collections, "pointCloudRelationshipTree");
    m_activeTree = m_tree;
    collectionLayout->addWidget(m_tree, 1);
    auto* hint = new QLabel(tr("右键集合可编辑、调整成员或删除；双击编辑。"), collections);
    hint->setWordWrap(true); collectionLayout->addWidget(hint);
    m_pages->addTab(collections, tr("集合"));

    auto* relations = new QWidget(m_pages);
    auto* relationLayout = new QVBoxLayout(relations);
    relationLayout->setContentsMargins(4, 6, 4, 4);
    auto* relationTools = new QHBoxLayout;
    m_relationFilter = new QLineEdit(relations);
    m_relationFilter->setObjectName("cloudRelationFilter");
    m_relationFilter->setPlaceholderText(tr("搜索关系"));
    auto* add = new QToolButton(relations); add->setDefaultAction(m_addRelation);
    m_infer = new QPushButton(tr("更新关系"), relations);
    m_infer->setObjectName("inferCloudRelationsButton");
    relationTools->addWidget(m_relationFilter, 1);
    relationTools->addWidget(add); relationTools->addWidget(m_infer);
    relationLayout->addLayout(relationTools);
    m_relationTree = makeTree(relations, "cloudRelationsTree");
    m_relationTree->headerItem()->setText(2, tr("证据对数"));
    connect(m_relationTree, &QTreeWidget::itemExpanded, this, [this](QTreeWidgetItem* item) {
        if (item->data(0, KindRole).toInt() == DirectionGroup && item->childCount() == 0)
            loadRelationPage(item, 0, PageSize);
    });
    connect(m_relationTree, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* item) {
        if (item->data(0, KindRole).toInt() != MoreRelations) return;
        auto* parent = item->parent();
        const int offset = item->data(0, OffsetRole).toInt();
        delete parent->takeChild(parent->indexOfChild(item));
        loadRelationPage(parent, offset, PageSize);
    });
    relationLayout->addWidget(m_relationTree, 1);
    auto* note = new QLabel(tr("平行集合按方向归组，垂直关系按两个方向汇总。展开可编辑或删除单条记录。"), relations);
    note->setWordWrap(true); relationLayout->addWidget(note);
    m_pages->addTab(relations, tr("关系"));

    auto* photos = new QWidget(m_pages);
    photos->setObjectName("cloudPhotosPage");
    auto* photoLayout = new QVBoxLayout(photos);
    photoLayout->setContentsMargins(4, 6, 4, 4);
    m_detectPhotoEdges = new QPushButton(tr("检测照片轮廓…"), photos);
    m_detectPhotoEdges->setObjectName("detectCloudPhotoEdgesButton");
    m_detectPhotoEdges->setEnabled(false);
    connect(m_detectPhotoEdges, &QPushButton::clicked, this, &PointCloudRelationsPanel::photoDetectionRequested);
    photoLayout->addWidget(m_detectPhotoEdges);
    m_photoStatus = new QLabel(photos);
    m_photoStatus->setObjectName("cloudPhotoEvidenceStatus");
    m_photoStatus->setTextFormat(Qt::PlainText);
    m_photoStatus->setWordWrap(true);
    m_photoStatus->hide();
    photoLayout->addWidget(m_photoStatus);
    photoLayout->addStretch();
    m_pages->addTab(photos, tr("照片"));

    auto* settings = new QWidget;
    auto* form = new QFormLayout(settings);
    form->setContentsMargins(6, 8, 6, 6); form->setRowWrapPolicy(QFormLayout::WrapLongRows);
    m_automaticSurfaces = new QCheckBox(tr("重建后自动按面渲染"), settings);
    m_automaticSurfaces->setObjectName("automaticCloudSurfaceDisplay");
    m_automaticSurfaces->setChecked(true);
    m_automaticSurfaces->setToolTip(tr("识别或重建后，用同色表面替代有覆盖的点云；右键集合可单独切换显示。未拟合、失效或无法成面的部分保留点云。"));
    form->addRow(m_automaticSurfaces);
    connect(m_automaticSurfaces, &QCheckBox::toggled, this, &PointCloudRelationsPanel::automaticSurfaceDisplayChanged);
    m_surfaceTolerance = tolerance(settings, 0.1); m_surfaceTolerance->setObjectName("surfaceFitTolerance");
    m_relationTolerance = tolerance(settings, 1.0);
    double defaultAngle = 2.0;
    try {
        defaultAngle = reconstruction::loadAnalysisSettings().defaultAngleToleranceDegrees;
    } catch (const std::exception&) {
    }
    m_angleTolerance = tolerance(settings, defaultAngle); m_angleTolerance->setRange(0.01, 30);
    m_angleTolerance->setDecimals(2); m_angleTolerance->setSuffix(QStringLiteral("°"));
    form->addRow(tr("拟合距离容差"), m_surfaceTolerance);
    form->addRow(tr("关系距离容差"), m_relationTolerance);
    form->addRow(tr("关系角度容差"), m_angleTolerance);
    auto* units = new QLabel(tr("距离使用原始点云坐标单位。调整容差后可重新识别或重建；更新关系会采用新的关系容差。"), settings);
    units->setWordWrap(true); form->addRow(units);
    auto* settingsScroll = new QScrollArea;
    settingsScroll->setWidgetResizable(true); settingsScroll->setFrameShape(QFrame::NoFrame);
    settingsScroll->setWidget(settings);
    m_pages->addTab(settingsScroll, tr("设置"));

    m_boundaryPage = new QStackedWidget(m_pages);
    m_boundaryPage->setObjectName("cloudBoundaryPage");
    auto* boundaryScroll = new QScrollArea(m_boundaryPage);
    boundaryScroll->setWidgetResizable(true);
    boundaryScroll->setFrameShape(QFrame::NoFrame);
    m_boundaryInspection = boundaryScroll;
    auto* boundaryContent = new QWidget;
    boundaryScroll->setWidget(boundaryContent);
    auto* boundaryLayout = new QVBoxLayout(boundaryContent);
    boundaryLayout->setContentsMargins(6, 8, 6, 6);
    m_boundarySummary = new QLabel(boundaryContent);
    m_boundarySummary->setObjectName("cloudBoundarySummary");
    m_boundarySummary->setWordWrap(true);
    boundaryLayout->addWidget(m_boundarySummary);
    const std::array<QString, 4> layerLabels{tr("显示观测点"), tr("显示拟合面片"),
                                            tr("显示外环（黄色）"), tr("显示内环（粉色）")};
    const std::array<const char*, 4> layerNames{"cloudBoundaryPoints", "cloudBoundarySurface",
                                               "cloudBoundaryOuterRings", "cloudBoundaryInnerRings"};
    for (std::size_t i = 0; i < m_boundaryLayers.size(); ++i) {
        auto*& layer = m_boundaryLayers[i];
        layer = new QCheckBox(layerLabels[i], boundaryContent);
        layer->setObjectName(layerNames[i]);
        layer->setChecked(true);
        boundaryLayout->addWidget(layer);
        connect(layer, &QCheckBox::toggled, this, [this] {
            if (m_boundaryActive)
                emit boundaryInspectionLayersChanged(m_boundaryLayers[0]->isChecked(), m_boundaryLayers[1]->isChecked(),
                                                    m_boundaryLayers[2]->isChecked(), m_boundaryLayers[3]->isChecked());
        });
    }
    m_contourControls = new QWidget(boundaryContent);
    auto* contourLayout = new QVBoxLayout(m_contourControls);
    contourLayout->setContentsMargins(0, 6, 0, 6);
    m_contourOptions = new QWidget(m_contourControls);
    auto* contourOptions = new QFormLayout(m_contourOptions);
    contourOptions->setContentsMargins(0, 0, 0, 0);
    m_contourPrecision = new QComboBox(m_contourOptions);
    m_contourPrecision->setObjectName("cloudContourPrecision");
    m_contourPrecision->addItem(tr("粗"), 2.);
    m_contourPrecision->addItem(tr("中"), 1.);
    m_contourPrecision->addItem(tr("细"), .5);
    m_contourPrecision->addItem(tr("自定义"));
    contourOptions->addRow(tr("轮廓精细度"), m_contourPrecision);
    m_contourTolerance = new QDoubleSpinBox(m_contourOptions);
    m_contourTolerance->setObjectName("cloudContourTolerance");
    m_contourTolerance->setDecimals(6);
    m_contourTolerance->setRange(0, 1e9);
    m_contourTolerance->setKeyboardTracking(false);
    contourOptions->addRow(tr("拟合容差"), m_contourTolerance);
    m_contourCircles = new QCheckBox(tr("识别整圆"), m_contourOptions);
    m_contourCircles->setObjectName("cloudContourRecognizeCircles");
    m_contourCircles->setChecked(true);
    contourOptions->addRow(m_contourCircles);
    m_engineeringContour = new QCheckBox(tr("工程轮廓"), m_contourOptions);
    m_engineeringContour->setObjectName("cloudEngineeringContour");
    contourOptions->addRow(m_engineeringContour);
    m_contourLineTolerance = tolerance(m_contourOptions, 1.);
    m_contourLineTolerance->setObjectName("cloudContourLineTolerance");
    m_contourLineTolerance->setKeyboardTracking(false);
    contourOptions->addRow(tr("长边容差上限"), m_contourLineTolerance);
    m_contourCircleTolerance = tolerance(m_contourOptions, 1.);
    m_contourCircleTolerance->setObjectName("cloudContourCircleTolerance");
    m_contourCircleTolerance->setKeyboardTracking(false);
    contourOptions->addRow(tr("圆孔径向容差"), m_contourCircleTolerance);
    const auto showEngineeringOptions = [this, contourOptions] {
        contourOptions->setRowVisible(m_contourLineTolerance, m_engineeringContour->isChecked());
        contourOptions->setRowVisible(m_contourCircleTolerance,
                                      m_engineeringContour->isChecked() && m_contourCircles->isChecked());
    };
    showEngineeringOptions();
    connect(m_engineeringContour, &QCheckBox::toggled, this, showEngineeringOptions);
    connect(m_contourCircles, &QCheckBox::toggled, this, showEngineeringOptions);
    connect(m_engineeringContour, &QCheckBox::toggled, this, &PointCloudRelationsPanel::contourFitSettingsChanged);
    connect(m_contourLineTolerance, &QDoubleSpinBox::valueChanged, this, &PointCloudRelationsPanel::contourFitSettingsChanged);
    connect(m_contourCircleTolerance, &QDoubleSpinBox::valueChanged, this, &PointCloudRelationsPanel::contourFitSettingsChanged);
    auto* advanced = new QToolButton(m_contourOptions);
    advanced->setText(tr("高级设置"));
    advanced->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    advanced->setArrowType(Qt::RightArrow);
    advanced->setCheckable(true);
    contourOptions->addRow(advanced);
    m_contourEdgeBudget = new QSpinBox(m_contourOptions);
    m_contourEdgeBudget->setObjectName("cloudContourEdgeBudget");
    m_contourEdgeBudget->setRange(1, 10000);
    m_contourEdgeBudget->setValue(256);
    m_contourEdgeBudget->setKeyboardTracking(false);
    contourOptions->addRow(tr("每张草图边数上限"), m_contourEdgeBudget);
    contourOptions->setRowVisible(m_contourEdgeBudget, false);
    connect(advanced, &QToolButton::toggled, this, [this, advanced, contourOptions](bool visible) {
        advanced->setArrowType(visible ? Qt::DownArrow : Qt::RightArrow);
        contourOptions->setRowVisible(m_contourEdgeBudget, visible);
    });
    contourLayout->addWidget(m_contourOptions);
    m_fitContour = new QPushButton(tr("拟合预览"), m_contourControls);
    m_fitContour->setObjectName("fitCloudContour");
    m_createContourSketch = new QPushButton(tr("生成草图"), m_contourControls);
    m_createContourSketch->setObjectName("createCloudContourSketch");
    auto* fitButtons = new QHBoxLayout;
    fitButtons->addWidget(m_fitContour);
    fitButtons->addWidget(m_createContourSketch);
    contourLayout->addLayout(fitButtons);
    m_confirmContour = new QPushButton(tr("用于闭合 B-Rep"), m_contourControls);
    m_confirmContour->setObjectName("confirmCloudContourForBrep");
    m_confirmContour->setCheckable(true);
    m_confirmContour->setEnabled(false);
    connect(m_confirmContour, &QPushButton::clicked, this, &PointCloudRelationsPanel::contourConfirmationChanged);
    contourLayout->addWidget(m_confirmContour);
    m_contourStatus = new QLabel(m_contourControls);
    m_contourStatus->setObjectName("cloudContourStatus");
    m_contourStatus->setWordWrap(true);
    m_contourStatus->setTextFormat(Qt::PlainText);
    contourLayout->addWidget(m_contourStatus);
    boundaryLayout->addWidget(m_contourControls);
    connect(m_contourPrecision, &QComboBox::currentIndexChanged, this, [this] {
        const auto factor = m_contourPrecision->currentData();
        if (factor.isValid()) {
            const QSignalBlocker blocker(m_contourTolerance);
            m_contourTolerance->setValue(std::max(.000001, factor.toDouble()*m_contourSpacing));
        }
        emit contourFitSettingsChanged();
    });
    connect(m_contourTolerance, &QDoubleSpinBox::valueChanged, this, [this] {
        const QSignalBlocker blocker(m_contourPrecision);
        m_contourPrecision->setCurrentIndex(3);
        emit contourFitSettingsChanged();
    });
    connect(m_contourEdgeBudget, &QSpinBox::valueChanged, this, &PointCloudRelationsPanel::contourFitSettingsChanged);
    connect(m_contourCircles, &QCheckBox::toggled, this, &PointCloudRelationsPanel::contourFitSettingsChanged);
    connect(m_fitContour, &QPushButton::clicked, this, [this] {
        emit contourFitRequested(m_contourTolerance->value(), m_contourEdgeBudget->value(), m_contourCircles->isChecked(),
                                 m_engineeringContour->isChecked(), m_contourLineTolerance->value(),
                                 m_contourCircleTolerance->value());
    });
    connect(m_createContourSketch, &QPushButton::clicked, this, &PointCloudRelationsPanel::contourSketchRequested);

    m_closeBoundary = new QPushButton(tr("返回面片列表"), boundaryContent);
    m_closeBoundary->setObjectName("closeCloudBoundaryInspection");
    connect(m_closeBoundary, &QPushButton::clicked, this, &PointCloudRelationsPanel::boundaryInspectionCloseRequested);
    boundaryLayout->addWidget(m_closeBoundary);
    boundaryLayout->addStretch(1);
    m_boundaryPage->addWidget(m_boundaryInspection);
    m_pages->addTab(m_boundaryPage, tr("交线与边界"));
    clearBoundaryInspection();
    connect(m_pages, &QTabWidget::currentChanged, this, [this] {
        if (m_boundaryActive && m_pages->currentWidget() != m_boundaryPage) emit boundaryInspectionCloseRequested();
    });

    m_status = new QLabel(this); m_status->setObjectName("pointCloudRelationStatus");
    m_status->setWordWrap(true); layout->addWidget(m_status);

    m_advancedToggle = new QToolButton(this);
    m_advancedToggle->setObjectName("cloudAdvancedOptionsButton");
    m_advancedToggle->setText(tr("高级选项"));
    m_advancedToggle->setCheckable(true);
    m_advancedToggle->setChecked(false);
    m_advancedToggle->setArrowType(Qt::RightArrow);
    m_advancedToggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_advancedScroll = new QScrollArea(this);
    m_advancedScroll->setObjectName("cloudAdvancedOptionsScroll");
    m_advancedScroll->setWidgetResizable(true);
    m_advancedScroll->setFrameShape(QFrame::NoFrame);
    m_advancedScroll->setMaximumHeight(220);
    m_advancedScroll->hide();
    auto* advancedContent = new QWidget;
    auto* advancedForm = new QFormLayout(advancedContent);
    advancedForm->setContentsMargins(4, 4, 4, 4);
    advancedForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
    m_collectionSort = new QComboBox(advancedContent);
    m_collectionSort->setObjectName("cloudCollectionSort");
    m_collectionSort->addItem(tr("编号"), int(CollectionSort::Id));
    m_collectionSort->addItem(tr("可信度（高 → 低）"), int(CollectionSort::Confidence));
    m_collectionSort->addItem(tr("面积（大 → 小）"), int(CollectionSort::Area));
    advancedForm->addRow(tr("集合排序"), m_collectionSort);
    auto* cutoffRow = new QWidget(advancedContent);
    auto* cutoffLayout = new QHBoxLayout(cutoffRow);
    cutoffLayout->setContentsMargins(0, 0, 0, 0);
    cutoffLayout->setSpacing(6);
    m_confidenceCutoff = new QSlider(Qt::Horizontal, cutoffRow);
    m_confidenceCutoff->setObjectName("cloudConfidenceCutoff");
    m_confidenceCutoff->setRange(0, 100);
    m_confidenceCutoff->setValue(0);
    m_confidenceCutoff->setToolTip(tr("低于该可信度的集合不再显示在集合列表中；0 表示全部显示。"));
    m_confidenceCutoffValue = new QLabel(QStringLiteral("0%"), cutoffRow);
    m_confidenceCutoffValue->setObjectName("cloudConfidenceCutoffValue");
    m_confidenceCutoffValue->setMinimumWidth(42);
    m_confidenceCutoffValue->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    cutoffLayout->addWidget(m_confidenceCutoff, 1);
    cutoffLayout->addWidget(m_confidenceCutoffValue);
    advancedForm->addRow(tr("可信度截断"), cutoffRow);
    auto* more = new QToolButton(advancedContent); more->setText(tr("更多"));
    more->setObjectName("cloudMoreButton"); more->setPopupMode(QToolButton::InstantPopup);
    auto* files = new QMenu(more); files->addAction(m_undo); files->addSeparator();
    auto* save = files->addAction(tr("保存点云标注…")); save->setObjectName("saveCloudAnnotationsAction");
    auto* load = files->addAction(tr("载入点云标注…")); load->setObjectName("loadCloudAnnotationsAction");
    auto* exportCloud = files->addAction(tr("导出工作点云…")); exportCloud->setObjectName("exportWorkingCloudAction");
    m_analysisExportAction = files->addAction(tr("导出识别结果（AI 分析）…"));
    m_analysisExportAction->setObjectName("exportCloudAnalysisAction");
    m_analysisExportAction->setToolTip(tr("面信息、点映射和原始点分开保存，附带按面查询脚本。"));
    more->setMenu(files);
    advancedForm->addRow(more);
    m_advancedScroll->setWidget(advancedContent);
    layout->addWidget(m_advancedToggle);
    layout->addWidget(m_advancedScroll);
    connect(m_advancedToggle, &QToolButton::toggled, this, [this](bool expanded) {
        m_advancedToggle->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
        m_advancedScroll->setVisible(expanded);
    });
    connect(m_collectionSort, &QComboBox::currentIndexChanged, this, [this] {
        m_collectionSortMode = static_cast<CollectionSort>(m_collectionSort->currentData().toInt());
        applyCollectionOrder();
        applyFilter();
    });
    connect(m_confidenceCutoff, &QSlider::valueChanged, this, [this](int value) {
        m_confidenceThreshold = value/100.0;
        m_confidenceCutoffValue->setText(QStringLiteral("%1%").arg(value));
        applyFilter();
    });
    // 拖动过程只更新列表，松开滑块后再同步三维视图中的曲面显隐。
    connect(m_confidenceCutoff, &QSlider::sliderReleased, this, [this] {
        emit confidenceCutoffApplied(m_confidenceThreshold);
    });
    m_cancelCad = new QPushButton(tr("取消 CAD 重建"), this);
    m_cancelCad->setObjectName("cancelCadReconstructionButton"); m_cancelCad->hide();
    layout->addWidget(m_cancelCad);

    connect(m_filter, &QLineEdit::textChanged, this, &PointCloudRelationsPanel::applyFilter);
    connect(m_relationFilter, &QLineEdit::textChanged, this, &PointCloudRelationsPanel::applyFilter);
    connect(m_tree, &QTreeWidget::itemExpanded, this, [this](QTreeWidgetItem* item) {
        if (item->data(0, KindRole).toInt() == PointList && item->childCount() == 0) loadPointPage(item, 0);
    });
    connect(m_tree, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* item) {
        if (item->data(0, KindRole).toInt() != More) return;
        auto* parent = item->parent(); const int offset = item->data(0, OffsetRole).toInt();
        delete parent->takeChild(parent->indexOfChild(item)); loadPointPage(parent, offset);
    });
    connect(m_newRegion, &QAction::triggered, this, &PointCloudRelationsPanel::createRegion);
    connect(m_editRegion, &QAction::triggered, this, &PointCloudRelationsPanel::editRegion);
    connect(m_refit, &QAction::triggered, this, [this] { if (selectedRegion() > 0) emit refitRequested(selectedRegion()); });
    connect(m_append, &QAction::triggered, this, [this] { if (selectedRegion() > 0) emit appendSelectionRequested(selectedRegion()); });
    connect(m_replace, &QAction::triggered, this, [this] { if (selectedRegion() > 0) emit replaceSelectionRequested(selectedRegion()); });
    connect(m_removeRegion, &QAction::triggered, this, [this] { if (selectedRegion() > 0) emit removeRegionRequested(selectedRegion()); });
    connect(m_deleteRegionPoints, &QAction::triggered, this, [this] { if (selectedRegion() >= 0) emit deleteRegionPointsRequested(selectedRegion()); });
    connect(m_unassign, &QAction::triggered, this, &PointCloudRelationsPanel::unassignRequested);
    connect(m_deleteSelected, &QAction::triggered, this, &PointCloudRelationsPanel::deleteSelectedPointsRequested);
    connect(m_addRelation, &QAction::triggered, this, [this] { editRelation(true); });
    connect(m_editRelation, &QAction::triggered, this, [this] { editRelation(false); });
    connect(m_removeRelation, &QAction::triggered, this, [this] { if (selectedRelation()) emit removeRelationRequested(selectedRelation()); });
    connect(m_infer, &QPushButton::clicked, this, &PointCloudRelationsPanel::inferRequested);
    connect(m_undo, &QAction::triggered, this, &PointCloudRelationsPanel::undoRequested);
    connect(save, &QAction::triggered, this, &PointCloudRelationsPanel::saveRequested);
    connect(load, &QAction::triggered, this, &PointCloudRelationsPanel::loadRequested);
    connect(exportCloud, &QAction::triggered, this, &PointCloudRelationsPanel::exportRequested);
    connect(m_analysisExportAction, &QAction::triggered, this, &PointCloudRelationsPanel::analysisExportRequested);
    connect(m_cancelCad, &QPushButton::clicked, this, &PointCloudRelationsPanel::cancelCadRequested);
    connect(m_pages, &QTabWidget::currentChanged, this, [this](int) {
        m_activeTree = m_pages->currentWidget() == m_relationTree->parentWidget() ? m_relationTree : m_tree;
        updateActions();
    });
    setCloudAvailable(false);
}
void PointCloudRelationsPanel::setJunctionPanel(QWidget* panel)
{
    m_junctionPanel = panel;
    m_boundaryPage->addWidget(panel);
    m_boundaryPage->setCurrentWidget(panel);
}

void PointCloudRelationsPanel::showJunctionPage()
{
    if (m_boundaryActive) emit boundaryInspectionCloseRequested();
    m_pages->setCurrentWidget(m_boundaryPage);
}

void PointCloudRelationsPanel::setCloudAvailable(bool available)
{
    for (int i = 0; i < m_pages->count(); ++i) {
        auto* page = m_pages->widget(i);
        if (page != m_boundaryPage) page->setEnabled(available);
    }
    m_advancedToggle->setEnabled(available);
    m_advancedScroll->setEnabled(available);
}

void PointCloudRelationsPanel::showBoundaryInspection(const QString& name, std::size_t points,
                                                       std::size_t triangles, std::size_t outerRings,
                                                       std::size_t innerRings)
{
    m_boundaryActive = true;
    m_boundarySummary->setText(tr("%1\n%2 个观测点，%3 个三角形\n%4 个外环，%5 个候选空洞")
        .arg(name).arg(points).arg(triangles).arg(outerRings).arg(innerRings));
    m_boundaryLayers[0]->setEnabled(points > 0);
    m_boundaryLayers[1]->setEnabled(triangles > 0);
    m_boundaryLayers[2]->setEnabled(outerRings > 0);
    m_boundaryLayers[3]->setEnabled(innerRings > 0);
    m_closeBoundary->setEnabled(true);
    m_boundaryPage->setCurrentWidget(m_boundaryInspection);
    m_pages->setCurrentWidget(m_boundaryPage);
    emit boundaryInspectionLayersChanged(m_boundaryLayers[0]->isChecked(), m_boundaryLayers[1]->isChecked(),
                                        m_boundaryLayers[2]->isChecked(), m_boundaryLayers[3]->isChecked());
}

void PointCloudRelationsPanel::clearBoundaryInspection()
{
    m_boundaryActive = false;
    for (auto* layer : m_boundaryLayers) layer->setEnabled(false);
    m_contourControls->hide();
    setContourConfirmed(false);
    m_closeBoundary->setEnabled(false);
    if (m_junctionPanel) m_boundaryPage->setCurrentWidget(m_junctionPanel);
}

void PointCloudRelationsPanel::configureContourFit(double spacing, bool knownUnits)
{
    m_contourControls->setVisible(spacing > 0);
    m_contourSpacing = spacing;
    const QSignalBlocker precision(m_contourPrecision), tolerance(m_contourTolerance);
    const QSignalBlocker lineTolerance(m_contourLineTolerance), circleTolerance(m_contourCircleTolerance);
    m_contourPrecision->setCurrentIndex(1);
    m_contourTolerance->setSuffix(knownUnits ? QStringLiteral(" mm") : tr(" 源单位"));
    m_contourTolerance->setValue(std::max(.000001, spacing));
    m_contourLineTolerance->setSuffix(m_contourTolerance->suffix());
    m_contourLineTolerance->setValue(3*spacing);
    m_contourCircleTolerance->setSuffix(m_contourTolerance->suffix());
    m_contourCircleTolerance->setValue(1.25*spacing);
    setContourFitState(false, false);
}

void PointCloudRelationsPanel::setContourFitState(bool busy, bool ready, const QString& message)
{
    m_contourOptions->setEnabled(!busy);
    m_fitContour->setEnabled(m_boundaryActive && !busy);
    m_createContourSketch->setEnabled(m_boundaryActive && !busy && ready);
    m_confirmContour->setEnabled(m_boundaryActive && !busy && (ready || m_confirmContour->isChecked()));
    m_contourStatus->setText(message);
    m_contourStatus->setVisible(!message.isEmpty());
}

void PointCloudRelationsPanel::setContourConfirmed(bool confirmed)
{
    m_confirmContour->setChecked(confirmed);
    m_confirmContour->setText(confirmed ? tr("撤销 B-Rep 轮廓确认") : tr("用于闭合 B-Rep"));
    m_confirmContour->setEnabled(m_boundaryActive && m_contourOptions->isEnabled() &&
        (confirmed || m_createContourSketch->isEnabled()));
}
void PointCloudRelationsPanel::setSourceInfo(const QString& path, const QString& unit)
{
    const QString displayUnit = unit == "mm" ? tr("mm（毫米）")
        : unit == "m" ? tr("m（米）") : tr("未知，重建时需确认");
    m_source->setText(path.isEmpty() ? QString() : tr("%1 · 单位：%2").arg(QFileInfo(path).fileName(), displayUnit));
    m_source->setToolTip(path);
}
void PointCloudRelationsPanel::showContextMenu(QTreeWidget* tree, const QPoint& position)
{
    if (!m_document || !isEnabled()) return;
    auto* item = tree->itemAt(position);
    // Right-click changes the command target while retaining the user's 3D
    // selection for append/replace. Ordinary left-click still highlights members.
    { const QSignalBlocker blocker(tree); tree->setCurrentItem(item); }
    m_activeTree = tree; updateActions();
    QMenu menu(this); menu.setObjectName("cloudContextMenu");
    if (selectedRelation()) {
        menu.addAction(m_editRelation); menu.addAction(m_removeRelation);
    } else if (item && tree == m_tree && item->data(0, KindRole).toInt() == DirectionGroup) {
        auto* open = menu.addAction(tr("在关系页查看"));
        const auto& groups = m_relationGrouping.groups;
        const auto& group = groups[static_cast<std::size_t>(item->data(0, IdRole).toLongLong())];
        connect(open, &QAction::triggered, this,
                [this, first = group.firstDirection, second = group.secondDirection] {
            const auto& updated = m_relationGrouping.groups;
            const auto found = std::find_if(updated.begin(), updated.end(), [=](const auto& candidate) {
                return candidate.firstDirection == first && candidate.secondDirection == second;
            });
            if (found != updated.end()) openRelationGroup(static_cast<std::size_t>(found - updated.begin()));
        });
    } else if (selectedRegion() >= 0) {
        if (selectedRegion() > 0) {
            menu.addAction(m_showSurface); menu.addAction(m_showPoints);
            if (m_inspectBoundary->isEnabled()) menu.addAction(m_inspectBoundary);
            if (m_inspectPhotos->isEnabled()) menu.addAction(m_inspectPhotos);
            menu.addSeparator();
            menu.addAction(m_editRegion); menu.addAction(m_refit);
            menu.addSeparator(); menu.addAction(m_append); menu.addAction(m_replace);
            menu.addAction(m_addRelation);
            menu.addSeparator(); menu.addAction(m_removeRegion);
        }
        menu.addAction(m_deleteRegionPoints);
    }
    menu.addSeparator(); menu.addAction(m_newRegion); menu.addAction(m_unassign);
    menu.addAction(m_deleteSelected); menu.addAction(m_undo);
    menu.exec(tree->viewport()->mapToGlobal(position));
}
void PointCloudRelationsPanel::createRegion()
{
    if (!m_document || m_document->selected().empty()) return;
    QDialog dialog(this); dialog.setObjectName("createCloudCollectionDialog");
    dialog.setWindowTitle(tr("从选区新建集合"));
    auto* form = new QFormLayout(&dialog);
    auto* name = new QLineEdit(&dialog); name->setObjectName("pointCloudCollectionName");
    name->setPlaceholderText(tr("留空则自动命名"));
    auto* geometry = new QComboBox(&dialog); geometry->setObjectName("pointCloudTemplateGeometry");
    for (const auto& [key, text] : geometries()) geometry->addItem(text, key);
    form->addRow(tr("名称"), name); form->addRow(tr("几何模板"), geometry);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    form->addRow(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() == QDialog::Accepted)
        emit assignRequested(geometry->currentData().toString(), name->text().trimmed(), 0);
}

void PointCloudRelationsPanel::setDocument(const PointCloudSelection& document, bool available)
{
    m_document = &document;
    setCloudAvailable(available);
    if (m_pickedRegion > 0 && !document.region(m_pickedRegion)) m_pickedRegion = 0;
    const QString previous = itemKey(m_tree->currentItem());
    const QString previousRelation = itemKey(m_relationTree->currentItem());
    const auto* currentCollection = m_tree->currentItem();
    const int previousRegion = currentCollection
        && (currentCollection->data(0, KindRole).toInt() == Region
            || currentCollection->data(0, KindRole).toInt() == PointList)
        ? currentCollection->data(0, IdRole).toInt() : -1;
    std::set<QString> expanded;
    QTreeWidgetItemIterator before(m_tree);
    while (*before) { if ((*before)->isExpanded()) expanded.insert(itemKey(*before)); ++before; }
    std::map<QString, int> expandedGroups;
    for (QTreeWidgetItemIterator it(m_relationTree); *it; ++it) {
        const auto* item = *it;
        if (item->data(0, KindRole).toInt() == DirectionGroup && item->isExpanded())
            expandedGroups.emplace(itemKey(*it), item->data(0, OffsetRole).toInt());
    }
    const QSignalBlocker blocker(m_tree), relationBlocker(m_relationTree);
    m_displayNodes.clear();
    m_tree->clear(); m_relationTree->clear(); m_points.clear();
    m_regionNames.clear();
    m_directionNames.clear();
    m_relationGroupItems.clear();
    m_relationGrouping = groupPointCloudRelations(document.relations());
    for (const auto& region : document.regions()) m_regionNames.emplace(region.id, region.name);
    for (const auto& [direction, members] : m_relationGrouping.directions) {
        auto& names = m_directionNames[direction];
        for (const int member : members) names.append(m_regionNames.at(member));
    }
    std::map<int, std::vector<std::size_t>> groupsByRegion, pairsByRegion;
    for (std::size_t i = 0; i < m_relationGrouping.groups.size(); ++i)
        for (const int member : m_relationGrouping.groups[i].members) groupsByRegion[member].push_back(i);
    for (const auto i : m_relationGrouping.individual) {
        const auto& relation = document.relations()[i];
        pairsByRegion[relation.first].push_back(i);
        pairsByRegion[relation.second].push_back(i);
    }
    for (size_t i = 0; i < document.memberships().size(); ++i) {
        if (document.active(static_cast<vtkIdType>(i))) m_points[document.memberships()[i]].push_back(static_cast<vtkIdType>(i));
    }
    m_summary->setText(available ? tr("有效 %1 / 原始 %2 点 · 已删除 %3\n%4 个集合 · %5 个关系条目")
        .arg(document.activePointCount()).arg(document.memberships().size())
        .arg(document.memberships().size()-static_cast<size_t>(document.activePointCount()))
        .arg(document.regions().size()).arg(m_relationGrouping.groups.size() + m_relationGrouping.individual.size()) : tr("请先打开点云"));
    auto* collections = new QTreeWidgetItem(m_tree, {tr("表面 / 点集合"), QString(), QString()});
    auto* relations = new QTreeWidgetItem(m_relationTree, {tr("关系列表"), QString(), QString()});
    collections->setData(0, IdRole, -1); relations->setData(0, IdRole, -2);
    for (const auto& region : document.regions()) {
        auto* item = node(collections, {region.name, label(geometries(), region.geometry),
            QString::number(m_points[region.id].size())}, Region, region.id);
        item->setToolTip(0, tr("集合 #%1 · %2").arg(region.id).arg(region.name));
        m_displayNodes[region.id] = node(item, {tr("显示方式"),
            m_displayedSurfaces.count(region.id) ? tr("表面") : tr("原始点云")}, Region, region.id);
        if (region.id == previousRegion) m_tree->setCurrentItem(item);
        node(item, {tr("拟合状态"), region.fitStale ? tr("点集已修改，需重新拟合")
            : region.parameters.isEmpty() ? tr("手动集合，尚未拟合") : tr("已拟合")}, Region, region.id);
        if(!region.supportValidation.isEmpty()) {
            const auto& v=region.supportValidation;
            if(v.value("density_evaluated").toBool())node(item,{tr("面密度 / 参考密度"),QString::number(v.value("density_ratio").toDouble(),'g',4)},Region,region.id);
            if(region.geometry=="sphere")node(item,{tr("球面立体角 / 较小展开角"),QStringLiteral("%1 sr / %2°").arg(v.value("solid_angle_sr").toDouble(),0,'g',4).arg(v.value("minor_span_deg").toDouble(),0,'f',1)},Region,region.id);
            if(region.geometry=="cylinder")node(item,{tr("圆柱绕轴展开角"),QStringLiteral("%1°").arg(v.value("angular_span_deg").toDouble(),0,'f',1)},Region,region.id);
        }
        if (!region.parameters.isEmpty()) {
            node(item, {tr("平均残差 / 置信度"), QStringLiteral("%1 / %2").arg(region.residual, 0, 'g', 6)
                .arg(region.confidence, 0, 'f', 3)}, Region, region.id);
            const std::map<QString, QString> names{{"normal", QCoreApplication::translate("PointCloudRelationsPanel", "法向")}, {"offset", QCoreApplication::translate("PointCloudRelationsPanel", "平面偏移")}, {"center", QCoreApplication::translate("PointCloudRelationsPanel", "中心 / 轴点")},
                {"axis", QCoreApplication::translate("PointCloudRelationsPanel", "轴方向")}, {"radius", QCoreApplication::translate("PointCloudRelationsPanel", "半径")}, {"major_radius", QCoreApplication::translate("PointCloudRelationsPanel", "主半径")}, {"minor_radius", QCoreApplication::translate("PointCloudRelationsPanel", "管半径")},
                {"angle", QCoreApplication::translate("PointCloudRelationsPanel", "半角（弧度）")}, {"axial_min", QCoreApplication::translate("PointCloudRelationsPanel", "轴向下界")}, {"axial_max", QCoreApplication::translate("PointCloudRelationsPanel", "轴向上界")}};
            for (auto param = region.parameters.begin(); param != region.parameters.end(); ++param) {
                QString text;
                if (param.value().isArray()) {
                    QStringList components; for (const auto& component : param.value().toArray()) components << QString::number(component.toDouble(), 'g', 6);
                    text = components.join(", ");
                } else if(param.value().isString())text=param.value().toString();
                else if(param.value().isBool())text=param.value().toBool()?tr("是"):tr("否");
                else text = QString::number(param.value().toDouble(), 'g', 6);
                const auto found = names.find(param.key());
                node(item, {found == names.end() ? param.key() : found->second, text}, Region, region.id);
            }
        }
        auto* points = node(item, {tr("所属点（点击展开，每页 200 点）"), QString(), QString::number(m_points[region.id].size())}, PointList, region.id);
        points->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
        auto* linked = node(item, {tr("与其他集合的关系")}, Category, region.id);
        for (const auto group : groupsByRegion[region.id]) appendRelationGroup(linked, group);
        for (const auto pair : pairsByRegion[region.id]) appendRelationNode(linked, document.relations()[pair]);
    }
    auto* unassigned = node(collections, {tr("未归属点"), tr("尚无集合归属"), QString::number(m_points[0].size())}, Region, 0);
    if (previousRegion == 0) m_tree->setCurrentItem(unassigned);
    auto* unassignedPoints = node(unassigned, {tr("所属点（点击展开，每页 200 点）")}, PointList, 0);
    unassignedPoints->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
    for (std::size_t i = 0; i < m_relationGrouping.groups.size(); ++i) {
        auto* item = appendRelationGroup(relations, i);
        m_relationGroupItems.push_back(item);
        const auto expandedGroup = expandedGroups.find(itemKey(item));
        if (expandedGroup != expandedGroups.end()) {
            loadRelationPage(item, 0, std::max(PageSize, expandedGroup->second));
            item->setExpanded(true);
        }
    }
    for (const auto i : m_relationGrouping.individual) appendRelationNode(relations, document.relations()[i]);
    collections->setExpanded(true); relations->setExpanded(true);
    // Restoring expansion is explicit because the tree's signals are blocked.
    QTreeWidgetItemIterator after(m_tree);
    while (*after) {
        auto* item = *after;
        if (expanded.count(itemKey(item))) {
            if (item->data(0, KindRole).toInt() == PointList) loadPointPage(item, 0);
            item->setExpanded(true);
        }
        if (itemKey(item) == previous) m_tree->setCurrentItem(item);
        ++after;
    }
    QTreeWidgetItemIterator relationItems(m_relationTree);
    while (*relationItems) {
        if (itemKey(*relationItems) == previousRelation) m_relationTree->setCurrentItem(*relationItems);
        ++relationItems;
    }
    applyCollectionOrder(); applyFilter(); updateSelection(); updateActions();
}

void PointCloudRelationsPanel::applyCollectionOrder()
{
    auto* category = m_tree->topLevelItem(0);
    if (!m_document || !category) return;
    const QSignalBlocker blocker(m_tree);
    auto* current = m_tree->currentItem();
    std::vector<QTreeWidgetItem*> items;
    for (int i = 0; i < category->childCount(); ++i) items.push_back(category->child(i));
    const auto confidence = [this](int id) {
        const auto* region = m_document->region(id);
        return region ? region->confidence : 0.0;
    };
    const auto area = [this](int id) {
        const auto* region = m_document->region(id);
        return region ? region->supportValidation.value("area").toDouble() : 0.0;
    };
    std::stable_sort(items.begin(), items.end(), [&](QTreeWidgetItem* a, QTreeWidgetItem* b) {
        const int first = a->data(0, IdRole).toInt(), second = b->data(0, IdRole).toInt();
        // The unassigned collection is a utility entry, not a fitted set.
        if (first == 0 || second == 0) return first != 0;
        if (m_collectionSortMode == CollectionSort::Confidence) {
            const double left = confidence(first), right = confidence(second);
            if (left != right) return left > right;
        } else if (m_collectionSortMode == CollectionSort::Area) {
            const double left = area(first), right = area(second);
            if (left != right) return left > right;
        }
        return first < second;
    });
    for (auto* item : items) category->takeChild(category->indexOfChild(item));
    for (auto* item : items) category->addChild(item);
    // Re-inserting detaches the current item, so restore it explicitly.
    if (current) m_tree->setCurrentItem(current);
}

void PointCloudRelationsPanel::appendRelationNode(QTreeWidgetItem* parent, const PointCloudRelation& relation)
{
    const auto& first = m_regionNames.at(relation.first);
    const auto& second = m_regionNames.at(relation.second);
    auto* item = node(parent, {QStringLiteral("%1 ↔ %2").arg(first, second),
        label(relationTypes(), relation.type), QString()}, Relation, relation.id);
    item->setToolTip(0, tr("%1 · 置信度 %2\n点击同时高亮两个集合")
        .arg(relation.automatic ? tr("按容差自动推断") : tr("手动标注"))
        .arg(relation.confidence, 0, 'f', 3));
    node(item, {relation.automatic ? tr("来源：自动推断") : tr("来源：手动标注"),
        tr("置信度 %1").arg(relation.confidence, 0, 'f', 3)}, Relation, relation.id);
}

QTreeWidgetItem* PointCloudRelationsPanel::appendRelationGroup(QTreeWidgetItem* parent, std::size_t index)
{
    const auto& group = m_relationGrouping.groups[index];
    const auto& first = m_directionNames.at(group.firstDirection);
    const auto title = [this](const QStringList& names) {
        return names.size() <= 3 ? names.join(QStringLiteral(", "))
            : tr("%1 等 %2 个集合").arg(names.front()).arg(names.size());
    };
    const bool perpendicular = group.secondDirection != 0;
    const auto second = perpendicular ? m_directionNames.at(group.secondDirection) : QStringList{};
    auto* item = node(parent, {perpendicular ? QStringLiteral("%1 ↔ %2").arg(title(first), title(second)) : title(first),
        perpendicular ? tr("垂直方向组") : tr("平行集合"), QString::number(group.records.size())},
        DirectionGroup, static_cast<qint64>(index));
    item->setData(0, GroupKeyRole, QStringLiteral("group:%1:%2:%3")
        .arg(parent->data(0, IdRole).toInt()).arg(group.firstDirection).arg(group.secondDirection));
    if (parent->treeWidget() == m_relationTree) {
        const auto names = perpendicular
            ? first.join(QStringLiteral(", ")) + QStringLiteral("\n↔ ") + second.join(QStringLiteral(", "))
            : first.join(QStringLiteral(", "));
        item->setToolTip(0, names + QStringLiteral("\n") + tr("点击高亮证据涉及的集合，展开查看已记录的关系对。"));
        item->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
    } else {
        item->setToolTip(0, tr("双击在关系页查看。"));
    }
    return item;
}

void PointCloudRelationsPanel::loadRelationPage(QTreeWidgetItem* item, int offset, int count)
{
    const auto& records = m_relationGrouping.groups[static_cast<std::size_t>(item->data(0, IdRole).toLongLong())].records;
    const int end = offset + std::min(count, static_cast<int>(records.size()) - offset);
    for (int i = offset; i < end; ++i)
        appendRelationNode(item, m_document->relations()[records[static_cast<std::size_t>(i)]]);
    item->setData(0, OffsetRole, end);
    if (static_cast<std::size_t>(end) < records.size()) {
        auto* more = node(item, {tr("加载下一页…（还剩 %1 对）").arg(records.size() - static_cast<std::size_t>(end))},
                          MoreRelations, 0);
        more->setData(0, OffsetRole, end);
    }
}

void PointCloudRelationsPanel::openRelationGroup(std::size_t index)
{
    if (index >= m_relationGroupItems.size()) return;
    auto* item = m_relationGroupItems[index];
    if (item->isHidden()) m_relationFilter->clear();
    m_pages->setCurrentWidget(m_relationTree->parentWidget());
    m_relationTree->setCurrentItem(item);
    item->setExpanded(true);
    m_relationTree->scrollToItem(item);
}

void PointCloudRelationsPanel::loadPointPage(QTreeWidgetItem* item, int offset)
{
    if (!m_document) return;
    const auto& ids = m_points[item->data(0, IdRole).toInt()];
    const int end = std::min(static_cast<int>(ids.size()), offset + PageSize);
    for (int i = offset; i < end; ++i) {
        const vtkIdType id = ids[static_cast<size_t>(i)]; double p[3]; m_document->data()->GetPoint(id, p);
        auto* point = node(item, {tr("点 #%1").arg(id), QStringLiteral("%1, %2, %3")
            .arg(p[0], 0, 'g', 5).arg(p[1], 0, 'g', 5).arg(p[2], 0, 'g', 5)}, Point, id);
        point->setToolTip(0, tr("原始 PLY 点 ID：%1（从 0 开始）").arg(id));
    }
    if (end < static_cast<int>(ids.size())) {
        auto* more = node(item, {tr("加载下一页…（还剩 %1 点）").arg(ids.size()-static_cast<size_t>(end))}, More, 0);
        more->setData(0, OffsetRole, end);
    }
}

int PointCloudRelationsPanel::selectedRegion() const
{
    auto* item = m_activeTree->currentItem();
    while (item) {
        const int kind = item->data(0, KindRole).toInt();
        if (kind == Region || kind == PointList) return item->data(0, IdRole).toInt();
        if (kind == Relation || kind == DirectionGroup || kind == MoreRelations) return -1;
        item = item->parent();
    }
    return -1;
}
int PointCloudRelationsPanel::selectedRelation() const
{
    const auto* item = m_activeTree->currentItem();
    return item && item->data(0, KindRole).toInt() == Relation ? item->data(0, IdRole).toInt() : 0;
}
void PointCloudRelationsPanel::updateActions()
{
    if (!m_document) return;
    const int id = selectedRegion(); const auto* region = m_document->region(id);
    const bool selected = !m_document->selected().empty();
    m_newRegion->setEnabled(selected); m_unassign->setEnabled(selected);
    m_editRegion->setEnabled(region); m_removeRegion->setEnabled(region);
    m_showSurface->setEnabled(region && m_availableSurfaces.count(id));
    m_showPoints->setEnabled(region);
    m_inspectBoundary->setEnabled(region && region->geometry == "plane" && !region->fitStale &&
                                  m_availableSurfaces.count(id));
    m_inspectPhotos->setEnabled(m_photosReady && region && !region->fitStale && !region->parameters.isEmpty() &&
                                 (m_availableSurfaces.count(id) || region->geometry == "plane"));
    m_detectPhotoEdges->setEnabled(!m_busy && !m_photoBusy &&
        std::any_of(m_document->regions().begin(), m_document->regions().end(), [](const auto& candidate) {
            return !candidate.fitStale && !candidate.parameters.isEmpty();
        }));
    m_showSurface->setChecked(region && m_displayedSurfaces.count(id));
    m_showPoints->setChecked(region && !m_displayedSurfaces.count(id));
    m_refit->setEnabled(region && !m_busy && m_document->regionPointCount(id) >= 20);
    m_append->setEnabled(region && selected); m_replace->setEnabled(region && selected);
    m_deleteRegionPoints->setEnabled(id >= 0 && m_document->regionPointCount(id) > 0);
    m_deleteSelected->setEnabled(selected);
    m_addRelation->setEnabled(m_document->regions().size() >= 2);
    m_editRelation->setEnabled(selectedRelation() != 0); m_removeRelation->setEnabled(selectedRelation() != 0);
    m_undo->setEnabled(m_document->canUndo());
    m_infer->setEnabled(!m_busy && m_document->regions().size() >= 2);
    m_analysisExportAction->setEnabled(!m_busy && !m_analysisExportBusy && !m_document->regions().empty());
}
void PointCloudRelationsPanel::setPickedFace(int region)
{
    m_pickedRegion = region;
    updateSelection();
}
void PointCloudRelationsPanel::updateSelection()
{
    if (!m_document) return;
    const auto& selected = m_document->selected();
    QString text = tr("三维视图已选 %1 点").arg(selected.size());
    if (selected.size() == 1) {
        const auto id = selected.front(); double p[3]; m_document->data()->GetPoint(id, p);
        const auto* region = m_document->region(m_document->memberships()[static_cast<size_t>(id)]);
        text += tr("\n点 #%1 → %2\n坐标：%3, %4, %5").arg(id)
            .arg(region ? region->name : tr("未归属"))
            .arg(p[0], 0, 'g', 7).arg(p[1], 0, 'g', 7).arg(p[2], 0, 'g', 7);
    } else if (!selected.empty()) {
        // 单击拟合表面会选中该集合的全部点，优先显示刚点中的集合名称；
        // 其他方式形成的单一集合选区仍按成员归属推断。
        int regionId = m_pickedRegion;
        if (regionId <= 0) {
            regionId = m_document->memberships()[static_cast<size_t>(selected.front())];
            if (!std::all_of(selected.begin(), selected.end(), [this, regionId](vtkIdType id) {
                    return m_document->memberships()[static_cast<size_t>(id)] == regionId;
                })) regionId = 0;
        }
        if (regionId > 0) {
            if (const auto* region = m_document->region(regionId))
                text += tr("\n集合：%1").arg(region->name);
        }
    } else if (m_pickedRegion > 0) {
        // 模型交互模式下单击拟合表面不会改变选区，但仍显示点中面的名称。
        if (const auto* region = m_document->region(m_pickedRegion))
            text += tr("\n集合：%1").arg(region->name);
    }
    m_selection->setText(text); updateActions();
}
void PointCloudRelationsPanel::applyFilter()
{
    for (auto* tree : {m_tree, m_relationTree}) {
        const auto filter = (tree == m_tree ? m_filter : m_relationFilter)->text().trimmed();
        for (int root = 0; root < tree->topLevelItemCount(); ++root) {
            auto* category = tree->topLevelItem(root);
            for (int child = 0; child < category->childCount(); ++child) {
                auto* item = category->child(child);
                bool matches = filter.isEmpty() || (item->text(0)+" "+item->text(1)).contains(filter, Qt::CaseInsensitive);
                if (!matches && item->data(0, KindRole).toInt() == DirectionGroup) {
                    const auto& group = m_relationGrouping.groups[static_cast<std::size_t>(item->data(0, IdRole).toLongLong())];
                    const auto matchesDirection = [&](int id) {
                        if (!id) return false;
                        const auto& names = m_directionNames.at(id);
                        return std::any_of(names.begin(), names.end(), [&](const auto& name) {
                            return name.contains(filter, Qt::CaseInsensitive);
                        });
                    };
                    matches = matchesDirection(group.firstDirection) || matchesDirection(group.secondDirection);
                }
                if (matches && tree == m_tree && m_confidenceThreshold > 0) {
                    const int kind = item->data(0, KindRole).toInt();
                    const int id = item->data(0, IdRole).toInt();
                    if ((kind == Region || kind == PointList) && id > 0 && m_document) {
                        const auto* region = m_document->region(id);
                        if (region && region->confidence < m_confidenceThreshold) matches = false;
                    }
                }
                item->setHidden(!matches);
            }
        }
    }
}
void PointCloudRelationsPanel::editRegion()
{
    const auto* region = m_document ? m_document->region(selectedRegion()) : nullptr;
    if (!region) return;
    const int id = region->id;
    QDialog dialog(this); dialog.setObjectName("editCloudCollectionDialog"); dialog.setWindowTitle(tr("编辑集合"));
    auto* form = new QFormLayout(&dialog);
    auto* name = new QLineEdit(region->name, &dialog); name->setObjectName("pointCloudCollectionName");
    auto* geometry = new QComboBox(&dialog);
    for (const auto& [key, text] : geometries()) geometry->addItem(text, key);
    geometry->setCurrentIndex(geometry->findData(region->geometry));
    form->addRow(tr("名称"), name); form->addRow(tr("模板"), geometry);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    form->addRow(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() == QDialog::Accepted && !name->text().trimmed().isEmpty())
        emit editRegionRequested(id, name->text(), geometry->currentData().toString());
}
void PointCloudRelationsPanel::editRelation(bool create)
{
    if (!m_document) return;
    const auto* current = create ? nullptr : m_document->relation(selectedRelation());
    if (!create && !current) return;
    const int id = current ? current->id : 0;
    QDialog dialog(this); dialog.setWindowTitle(create ? tr("添加关系") : tr("编辑关系"));
    auto* form = new QFormLayout(&dialog);
    auto* first = new QComboBox(&dialog); auto* second = new QComboBox(&dialog); auto* type = new QComboBox(&dialog);
    for (const auto& region : m_document->regions()) if (m_document->regionPointCount(region.id)) {
        first->addItem(region.name, region.id); second->addItem(region.name, region.id);
    }
    for (const auto& [key, text] : relationTypes()) type->addItem(text, key);
    if (current) {
        first->setCurrentIndex(first->findData(current->first)); second->setCurrentIndex(second->findData(current->second));
        type->setCurrentIndex(type->findData(current->type));
    } else if (second->count() > 1) second->setCurrentIndex(1);
    form->addRow(tr("集合 A"), first); form->addRow(tr("关系"), type); form->addRow(tr("集合 B"), second);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog); form->addRow(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() == QDialog::Accepted)
        emit setRelationRequested(id, first->currentData().toInt(), second->currentData().toInt(), type->currentData().toString());
}
void PointCloudRelationsPanel::setBusy(bool busy) { m_busy = busy; updateActions(); }
void PointCloudRelationsPanel::setPhotoEvidenceState(bool busy, bool ready, const QString& status)
{
    m_photoBusy = busy;
    m_photosReady = ready;
    m_photoStatus->setText(status.left(360));
    m_photoStatus->setToolTip(status.toHtmlEscaped());
    m_photoStatus->setVisible(!status.isEmpty());
    updateActions();
}
void PointCloudRelationsPanel::setAnalysisExportBusy(bool busy) { m_analysisExportBusy = busy; updateActions(); }
void PointCloudRelationsPanel::setCadReconstructionBusy(bool busy, bool cancellable)
{
    m_cancelCad->setVisible(busy);
    m_cancelCad->setEnabled(cancellable);
}
void PointCloudRelationsPanel::setStatus(const QString& text) { m_status->setText(text); }
void PointCloudRelationsPanel::setDefaultTolerances(double diagonal)
{
    double surfaceFraction = 0.001, relationFraction = 0.01;
    try {
        const auto settings = reconstruction::loadAnalysisSettings();
        surfaceFraction = settings.surfaceToleranceDiagonalFraction;
        relationFraction = settings.relationToleranceDiagonalFraction;
    } catch (const std::exception&) {
    }
    m_surfaceTolerance->setValue(std::max(0.000001, diagonal*surfaceFraction));
    m_relationTolerance->setValue(std::max(0.000001, diagonal*relationFraction));
}
double PointCloudRelationsPanel::surfaceTolerance() const { return m_surfaceTolerance->value(); }
bool PointCloudRelationsPanel::automaticSurfaceDisplay() const { return m_automaticSurfaces->isChecked(); }
void PointCloudRelationsPanel::setSurfaceDisplayState(const std::set<int>& available, const std::set<int>& displayed)
{
    m_availableSurfaces = available;
    m_displayedSurfaces = displayed;
    for (const auto& entry : m_displayNodes)
        entry.second->setText(1, displayed.count(entry.first) ? tr("表面") : tr("原始点云"));
    updateActions();
}
double PointCloudRelationsPanel::relationTolerance() const { return m_relationTolerance->value(); }
double PointCloudRelationsPanel::angleTolerance() const { return m_angleTolerance->value(); }
