#include "app/BrepInspectionTab.h"
#include "app/BrepStepSession.h"
#include "rendering/OcctShapeTessellator.h"
#include "rendering/PointCloudContour.h"
#include "ui/viewport/VTKViewer.h"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRep_Builder.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>

#include <QCheckBox>
#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStandardItemModel>
#include <QStringList>
#include <QThread>
#include <QTimer>
#include <QVBoxLayout>

#include <vtkActor.h>
#include <vtkCellArray.h>
#include <vtkCellPicker.h>
#include <vtkLine.h>
#include <vtkMath.h>
#include <vtkNew.h>
#include <vtkPlane.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkRendererCollection.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <list>
#include <limits>
#include <map>
#include <numeric>
#include <tuple>
#include <unordered_set>

namespace {
using Label = reconstruction::BrepInspectionCell::Label;
using Attempt = reconstruction::BrepInspectionAttempt;
using EdgeKind = reconstruction::BrepStepEdge::Kind;
enum Layer { CuttingFaces, Cells, FinalSolid, HoleCuts };
enum HoleStage { BeforeCuts, AfterCuts };

vtkSmartPointer<vtkActor> meshActor(vtkPolyData* mesh)
{
    vtkNew<vtkPolyDataMapper> mapper;
    mapper->SetInputData(mesh);
    mapper->ScalarVisibilityOff();
    auto actor = vtkSmartPointer<vtkActor>::New();
    actor->SetMapper(mapper);
    actor->PickableOff();
    return actor;
}

vtkSmartPointer<vtkActor> shapeActor(const TopoDS_Shape& shape, double deflection)
{
    try {
        // Tessellation writes to OCCT's triangulation cache. Use view-owned
        // topology so preview meshing leaves the published CAD intact.
        BRepBuilderAPI_Copy copy(shape, false, false);
        return meshActor(OcctShapeTessellator::tessellate(copy.Shape(), deflection).mesh);
    } catch (const Standard_Failure&) {
        vtkNew<vtkPolyData> empty;
        return meshActor(empty);
    }
}

vtkSmartPointer<vtkActor> observationActor(const std::vector<modeling::Vec3>& observations)
{
    vtkNew<vtkPoints> points;
    points->SetDataTypeToDouble();
    vtkNew<vtkCellArray> vertices;
    for (const auto& point : observations) {
        const auto id = points->InsertNextPoint(point.x, point.y, point.z);
        vertices->InsertNextCell(1, &id);
    }
    vtkNew<vtkPolyData> mesh;
    mesh->SetPoints(points);
    mesh->SetVerts(vertices);
    auto actor = meshActor(mesh);
    actor->GetProperty()->SetPointSize(2.);
    actor->GetProperty()->SetColor(.86, .88, .90);
    actor->GetProperty()->LightingOff();
    return actor;
}

vtkSmartPointer<vtkActor> openContourActor(const std::vector<std::vector<modeling::Vec3>>& edges,
    double red = 1., double green = .6, double blue = .17, double width = 3.)
{
    vtkNew<vtkPoints> points;
    points->SetDataTypeToDouble();
    vtkNew<vtkCellArray> lines;
    for (const auto& edge : edges) {
        lines->InsertNextCell(static_cast<int>(edge.size()));
        for (const auto p : edge) lines->InsertCellPoint(points->InsertNextPoint(p.x, p.y, p.z));
    }
    vtkNew<vtkPolyData> mesh;
    mesh->SetPoints(points);
    mesh->SetLines(lines);
    auto actor = meshActor(mesh);
    actor->GetProperty()->SetColor(red, green, blue);
    actor->GetProperty()->SetLineWidth(width);
    actor->GetProperty()->LightingOff();
    return actor;
}

void styleCell(vtkActor* actor, Label label)
{
    auto* property = actor->GetProperty();
    property->EdgeVisibilityOn();
    switch (label) {
    case Label::Inside:
        property->SetColor(.24, .57, .89);
        property->SetEdgeColor(.12, .29, .45);
        property->SetOpacity(.85);
        break;
    case Label::Outside:
        property->SetColor(.67, .70, .74);
        property->SetEdgeColor(.61, .64, .68);
        property->SetOpacity(.26);
        break;
    case Label::ExteriorAnchor:
        property->SetColor(.92, .57, .28);
        property->SetRepresentationToWireframe();
        property->SetOpacity(.63);
        break;
    case Label::Unclassified:
        property->SetColor(.91, .77, .36);
        property->SetEdgeColor(.64, .48, .22);
        property->SetOpacity(.42);
        break;
    }
}

bool isOutside(Label label)
{
    return label == Label::Outside || label == Label::ExteriorAnchor;
}

void appendLocalContactEvidence(QStringList& evidence, const reconstruction::BrepInspectionAttempt& attempt)
{
    if (attempt.localContacts.empty() && !attempt.unsupportedLocalContacts && !attempt.ambiguousLocalContacts) return;
    evidence << BrepInspectionTab::tr("局部接合 %1 段 · 证据不足 %2 · 配对不唯一 %3")
        .arg(attempt.localContacts.size()).arg(attempt.unsupportedLocalContacts).arg(attempt.ambiguousLocalContacts);
    const auto count = std::min<std::size_t>(8, attempt.localContacts.size());
    for (std::size_t i = 0; i < count; ++i) {
        const auto& contact = attempt.localContacts[i];
        const auto kind = contact.kind == reconstruction::BrepLocalContact::Kind::EdgeToEdge
            ? BrepInspectionTab::tr("边接边") : BrepInspectionTab::tr("边接面内");
        evidence << BrepInspectionTab::tr("%1 · 面片 %2 / %3 · 外推 %4 / %5 mm")
            .arg(kind).arg(contact.patches[0]).arg(contact.patches[1])
            .arg(contact.extensionMm[0], 0, 'g', 5).arg(contact.extensionMm[1], 0, 'g', 5);
    }
}

reconstruction::BrepStepBoundary prepareStepInput(const BrepStepInput& input, const BrepStepSession& session,
    const std::function<bool()>& cancelled)
{
    const auto prepare = [&](const reconstruction::BrepPlanarBoundary& boundary) {
        auto result = reconstruction::prepareBrepStepBoundary(input.id, boundary);
        result.support = input.support;
        return result;
    };
    if (input.confirmed) return prepare(*input.confirmed);
    if (input.observed) {
        const auto& [region, mesh] = *input.observed;
        if (const auto boundary = planarBoundaryOfMesh(region, mesh); boundary && !boundary->regions.empty()) {
            const auto contour = pointCloudContourInput(*boundary, mesh);
            const double scale = session.sourceToMillimeters;
            const auto options = reconstruction::brepEngineeringContourOptions(
                session.toleranceMm, contour.spacing * scale);
            auto fit = fitPointCloudContours(contour, scale, options, cancelled);
            if (!fit.error.isEmpty()) return {input.id, {}, 0, fit.error.toStdString()};
            return prepare({std::move(fit.sketches), {}});
        }
    }
    return {input.id, {}, 0, BrepInspectionTab::tr("识别平面缺少可用的有限面域。").toStdString()};
}
} // namespace

struct BrepInspectionTab::StepState {
    struct Key {
        std::vector<int> inputs;
        reconstruction::BrepStepMode mode = reconstruction::BrepStepMode::Confirmed;
        bool fuseEdges = true;
        bool operator==(const Key& other) const {
            return inputs == other.inputs && mode == other.mode && fuseEdges == other.fuseEdges;
        }
    };
    struct Cached {
        Key key;
        std::shared_ptr<const reconstruction::BrepStepResult> result;
    };
    QWidget* panel = nullptr;
    QListWidget* list = nullptr;
    QSpinBox* index = nullptr;
    QSlider* slider = nullptr;
    QComboBox* mode = nullptr;
    QComboBox* feature = nullptr;
    QCheckBox* compare = nullptr;
    QCheckBox* fuse = nullptr;
    QCheckBox* onlyFused = nullptr;
    QPushButton* locateFusion = nullptr;
    QTimer* timer = nullptr;
    QTimer* advanceTimer = nullptr;
    QTimer* prepareTimer = nullptr;
    QPushButton* automatic = nullptr;
    QPushButton* rollback = nullptr;
    QPushButton* reset = nullptr;
    QPointer<QThread> worker;
    std::shared_ptr<const BrepStepSession> session;
    std::shared_ptr<const std::vector<reconstruction::BrepStepBoundary>> boundaries;
    std::shared_ptr<std::atomic_size_t> preparedCount;
    std::shared_ptr<reconstruction::BrepStepIntersectionCache> intersections;
    std::list<Cached> cache;
    std::optional<Key> running;
    std::optional<Key> shown;
    std::shared_ptr<const reconstruction::BrepStepResult> current;
    std::shared_ptr<const reconstruction::BrepStepResult> previous;
    std::array<vtkSmartPointer<vtkActor>, 2> inputActors;
    std::vector<vtkSmartPointer<vtkActor>> cellActors;
    std::vector<vtkSmartPointer<vtkActor>> splitActors;
    vtkSmartPointer<vtkActor> previousCellsActor;
    std::map<vtkActor*, std::vector<int>> picks;
    std::vector<int> edgeItems;
    QPoint press;
    quint64 generation = 0;
    bool frame = false;

    Key key() const {
        Key result;
        result.mode = static_cast<reconstruction::BrepStepMode>(mode->currentIndex());
        result.fuseEdges = fuse->isChecked();
        for (int i = 0; i < list->count() && int(result.inputs.size()) < index->value(); ++i)
            if (list->item(i)->checkState() == Qt::Checked)
                result.inputs.push_back(list->item(i)->data(Qt::UserRole).toInt());
        return result;
    }

    std::shared_ptr<const reconstruction::BrepStepResult> lookup(const Key& key) {
        const auto entry = std::find_if(cache.begin(), cache.end(), [&](const auto& cached) { return cached.key == key; });
        if (entry == cache.end()) return {};
        cache.splice(cache.begin(), cache, entry);
        return entry->result;
    }
};

BrepInspectionTab::BrepInspectionTab(QWidget* parent)
    : QWidget(parent),
      m_viewer(new VTKViewer(this, nullptr, false)),
      m_attempt(new QComboBox(this)),
      m_layer(new QComboBox(this)),
      m_cell(new QComboBox(this)),
      m_cutter(new QComboBox(this)),
      m_holeStage(new QComboBox(this)),
      m_showOutside(new QCheckBox(tr("显示外部 Cell"), this)),
      m_showPoints(new QCheckBox(tr("工作点云"), this)),
      m_clipAxis(new QComboBox(this)),
      m_clipPosition(new QSlider(Qt::Horizontal, this)),
      m_clipValue(new QLabel(this)),
      m_summary(new QLabel(this)),
      m_details(new QLabel(this)),
      m_evidence(new QPlainTextEdit(this)),
      m_clip(vtkSmartPointer<vtkPlane>::New())
{
    setObjectName(QStringLiteral("brepInspectionTab"));
    m_viewer->setDatumPlanesVisible(false);
    m_attempt->setObjectName(QStringLiteral("brepInspectionAttempt"));
    m_layer->setObjectName(QStringLiteral("brepInspectionLayer"));
    m_cell->setObjectName(QStringLiteral("brepInspectionCell"));
    m_cutter->setObjectName(QStringLiteral("brepInspectionCutter"));
    m_holeStage->setObjectName(QStringLiteral("brepInspectionHoleStage"));
    m_showOutside->setObjectName(QStringLiteral("brepInspectionShowOutside"));
    m_clipAxis->setObjectName(QStringLiteral("brepInspectionClipAxis"));
    m_clipPosition->setObjectName(QStringLiteral("brepInspectionClipPosition"));
    m_summary->setObjectName(QStringLiteral("brepInspectionSummary"));
    m_details->setObjectName(QStringLiteral("brepInspectionDetails"));
    m_evidence->setObjectName(QStringLiteral("brepInspectionEvidence"));
    m_layer->addItems({tr("切分面"), tr("Cell 内外"), tr("最终实体"), tr("孔切除")});
    m_holeStage->addItems({tr("切孔前与刀具"), tr("切孔后")});
    m_holeStage->hide();
    m_clipAxis->addItems({tr("关闭剖切"), QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")});
    m_clipPosition->setRange(0, 1000);
    m_clipPosition->setValue(500);
    m_clipPosition->setEnabled(false);
    m_clipPosition->setAccessibleName(tr("剖切位置"));
    m_layer->setAccessibleName(tr("检查阶段"));
    m_attempt->setAccessibleName(tr("切分尝试"));
    m_cell->setAccessibleName(tr("选中的 Cell"));
    m_cutter->setAccessibleName(tr("选中的切分面"));
    m_holeStage->setAccessibleName(tr("孔切除阶段"));
    m_clipAxis->setAccessibleName(tr("剖切轴"));
    m_summary->setTextFormat(Qt::PlainText);
    m_details->setTextFormat(Qt::PlainText);
    m_summary->setWordWrap(true);
    m_details->setWordWrap(true);
    m_evidence->setAccessibleName(tr("重建证据"));
    m_evidence->setReadOnly(true);
    m_evidence->setMaximumHeight(110);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->addWidget(m_summary);
    auto* controls = m_controls = new QHBoxLayout;
    controls->addWidget(m_attempt);
    controls->addWidget(m_layer);
    controls->addWidget(m_cell);
    controls->addWidget(m_cutter);
    controls->addWidget(m_holeStage);
    controls->addWidget(m_showOutside);
    controls->addWidget(m_showPoints);
    controls->addStretch();
    controls->addWidget(m_clipAxis);
    controls->addWidget(m_clipPosition, 1);
    controls->addWidget(m_clipValue);
    layout->addLayout(controls);
    layout->addWidget(m_details);
    layout->addWidget(m_evidence);
    m_viewportLayout = new QHBoxLayout;
    m_viewportLayout->addWidget(m_viewer, 1);
    layout->addLayout(m_viewportLayout, 1);

    connect(m_layer, &QComboBox::currentIndexChanged, this, [this] {
        if (m_step) populateStepFeatures();
        updateDisplay();
    });
    connect(m_attempt, &QComboBox::currentIndexChanged, this, [this] { updateAttempt(false); });
    connect(m_cell, &QComboBox::currentIndexChanged, this, &BrepInspectionTab::updateDisplay);
    connect(m_cutter, &QComboBox::currentIndexChanged, this, [this] {
        m_cuttingActor = nullptr;
        updateDisplay();
    });
    connect(m_holeStage, &QComboBox::currentIndexChanged, this, &BrepInspectionTab::updateDisplay);
    connect(m_showOutside, &QCheckBox::toggled, this, &BrepInspectionTab::updateDisplay);
    connect(m_showPoints, &QCheckBox::toggled, this, &BrepInspectionTab::updateDisplay);
    connect(m_clipAxis, &QComboBox::currentIndexChanged, this, &BrepInspectionTab::updateClipping);
    connect(m_clipPosition, &QSlider::valueChanged, this, &BrepInspectionTab::updateClipping);
}

BrepInspectionTab::~BrepInspectionTab()
{
    if (m_step && m_step->worker) m_step->worker->requestInterruption();
}

void BrepInspectionTab::showEvent(QShowEvent* event)
{
    QWidget::showEvent(event);
    if (m_framePending) frameResult();
    if (m_step && m_step->frame && m_step->current) displayStep();
}

void BrepInspectionTab::hideEvent(QHideEvent* event)
{
    if (m_step) m_step->automatic->setChecked(false);
    QWidget::hideEvent(event);
}

bool BrepInspectionTab::hasStepSession() const
{
    return m_step && m_step->session;
}

QString BrepInspectionTab::cellLabel(Label label) const
{
    switch (label) {
    case Label::Inside: return tr("内部");
    case Label::Outside: return tr("外部");
    case Label::ExteriorAnchor: return tr("包围盒判外");
    case Label::Unclassified: return tr("未分类");
    }
    return {};
}

void BrepInspectionTab::setResult(const reconstruction::ClosedBrepResult& result, const QString& fileName,
                                  const QString& error)
{
    m_inspection = result.inspection;
    m_attempts = result.attempts;
    m_coverage = result.quality.surfaceCoverage;
    m_preferredAttempt = result.preferredAttempt;
    m_finalSolid = result.solid;
    m_finalActor = nullptr;
    m_pointsActor = nullptr;
    m_visible.clear();
    m_viewer->setInspectionActors({});
    const QSignalBlocker attemptSignals(m_attempt), clipSignals(m_clipAxis);
    m_attempt->clear();
    for (const auto& attempt : m_attempts) {
        auto label = attempt->repairOfAttempt ? tr("局部重切 %1 · %2 mm") : tr("尝试 %1 · %2 mm");
        if (!attempt->localContacts.empty())
            label = tr("局部扩展切分 %1 · %2 mm");
        else if (attempt->automaticPlanarFaceCount)
            label = attempt->contourSewing ? tr("自动轮廓缝合 %1 · %2 mm") : tr("自动拼接后切分 %1 · %2 mm");
        m_attempt->addItem(label.arg(attempt->number).arg(attempt->fuzzyToleranceMm, 0, 'g', 5));
    }
    m_attempt->setCurrentIndex(static_cast<int>(m_preferredAttempt) - 1);
    m_attempt->setEnabled(m_attempts.size() > 1);
    m_clipAxis->setCurrentIndex(0);
    QStringList summary{fileName};
    if (!error.isEmpty()) summary << error.trimmed();
    if (!result.depthSummary.empty()) summary << QString::fromStdString(result.depthSummary);
    m_summary->setText(summary.join(QLatin1Char('\n')));
    m_framePending = true;
    updateAttempt(true);
    if (isVisible()) frameResult();
}

const Attempt& BrepInspectionTab::activeAttempt() const
{
    static const Attempt empty;
    const int index = m_attempt->currentIndex();
    return index >= 0 ? *m_attempts.at(index) : empty;
}

void BrepInspectionTab::updateAttempt(bool preferFinal)
{
    const auto& attempt = activeAttempt();
    const bool finalAvailable = !m_finalSolid.IsNull() && attempt.number == m_preferredAttempt;
    m_cuttingActor = nullptr;
    m_beforeHolesActor = nullptr;
    m_holeToolsActor = nullptr;
    m_cells.assign(attempt.cells.size(), {});
    const QSignalBlocker layerSignals(m_layer), cellSignals(m_cell), cutterSignals(m_cutter),
        holeStageSignals(m_holeStage), outsideSignals(m_showOutside);
    auto* layers = qobject_cast<QStandardItemModel*>(m_layer->model());
    layers->item(CuttingFaces)->setEnabled(!attempt.cuttingFaces.empty());
    layers->item(Cells)->setEnabled(!attempt.cells.empty());
    layers->item(FinalSolid)->setEnabled(finalAvailable);
    layers->item(HoleCuts)->setEnabled(!attempt.holeTools.empty());
    auto* holeStages = qobject_cast<QStandardItemModel*>(m_holeStage->model());
    holeStages->item(AfterCuts)->setEnabled(finalAvailable);
    m_holeStage->setCurrentIndex(BeforeCuts);
    m_cell->clear();
    m_cell->addItem(tr("全部 Cell"));
    for (std::size_t i = 0; i < attempt.cells.size(); ++i) {
        const auto& cell = attempt.cells[i];
        auto label = tr("Cell %1 · %2").arg(i + 1).arg(cellLabel(cell.label));
        if (cell.thinCell) label += tr(" · 薄 Cell");
        m_cell->addItem(label);
    }
    m_cutter->clear();
    m_cutter->addItem(tr("全部切分面"));
    for (std::size_t i = 0; i < attempt.cuttingFaces.size(); ++i)
        m_cutter->addItem(tr("切分面 %1").arg(i + 1));
    if (preferFinal || !layers->item(m_layer->currentIndex())->isEnabled()) {
        if (finalAvailable && preferFinal) m_layer->setCurrentIndex(FinalSolid);
        else if (!attempt.cells.empty()) m_layer->setCurrentIndex(Cells);
        else if (!attempt.cuttingFaces.empty() || attempt.holeTools.empty()) m_layer->setCurrentIndex(CuttingFaces);
        else m_layer->setCurrentIndex(HoleCuts);
    }
    m_showOutside->setChecked(std::none_of(attempt.cells.begin(), attempt.cells.end(),
        [](const auto& cell) { return !isOutside(cell.label); }));
    if (!m_framePending) updateDisplay();
}

void BrepInspectionTab::frameResult()
{
    m_framePending = false;
    updateDisplay();
    m_viewer->resetCamera();
}

void BrepInspectionTab::updateDisplay()
{
    if (m_step) {
        displayStep();
        return;
    }
    if (!m_inspection) return;
    const auto& attempt = activeAttempt();
    const auto& bounds = m_inspection->boundsMm;
    const auto span = std::max({bounds[1] - bounds[0], bounds[3] - bounds[2], bounds[5] - bounds[4]});
    const auto deflection = std::max(1e-5, span * .001);
    const auto layer = m_layer->currentIndex();
    const int cellIndex = m_cell->currentIndex() - 1;
    const int cutterIndex = m_cutter->currentIndex() - 1;
    const bool showHoleCuts = layer == HoleCuts;
    const bool showAfterCuts = showHoleCuts && m_holeStage->currentIndex() == AfterCuts;
    m_cell->setVisible(layer == Cells);
    m_showOutside->setVisible(layer == Cells);
    m_cutter->setVisible(layer == CuttingFaces);
    m_holeStage->setVisible(showHoleCuts);
    m_cell->setEnabled(layer == Cells);
    m_showOutside->setEnabled(layer == Cells && cellIndex < 0);
    QStringList evidence;
    if (!attempt.error.empty()) evidence.append(QString::fromStdString(attempt.error).trimmed());
    if (attempt.number) {
        const QStringList stages{tr("切分面准备完成"), tr("空间划分完成"), tr("Cell 分类完成"),
            tr("内部 Cell 合并完成"), tr("最终表面构建完成"), tr("质检通过")};
        evidence.append(stages.at(static_cast<int>(attempt.stage)));
        if (attempt.automaticPlanarFaceCount) {
            evidence.append(tr("自动工程轮廓面 %1 · 缝合共边 %2 · 金黄色融合边 %3 · 未闭合边 %4")
                .arg(attempt.automaticPlanarFaceCount).arg(attempt.sewnContourEdgeCount)
                .arg(attempt.fusedContourEdges.size()).arg(attempt.openContourEdges.size()));
        } else if (attempt.contourSewing) {
            evidence.append(tr("轮廓缝合 · 已确认面 %1 · 推断侧壁 %2 · 未闭合边 %3")
                .arg(attempt.contourFaceCount).arg(attempt.inferredSideFaceCount).arg(attempt.openContourEdges.size()));
        }
        if (!attempt.contourSewing) {
            evidence.append(tr("外部锚点 %1 · Cell 连通分量 %2 · 内部连通分量 %3 · 共享面 %4")
                .arg(attempt.exteriorAnchorCount).arg(attempt.cellComponentCount).arg(attempt.insideComponentCount)
                .arg(attempt.sharedFaces.size()));
        }
        appendLocalContactEvidence(evidence, attempt);
        if (attempt.wallLimitPatches)
            evidence.append(tr("布尔容差上限 %1 mm · 限制面片 %2、%3")
                .arg(attempt.fuzzyLimitMm, 0, 'g', 6)
                .arg((*attempt.wallLimitPatches)[0]).arg((*attempt.wallLimitPatches)[1]));
        if (attempt.repairOfAttempt && attempt.repairedCuttingFaces)
            evidence.append(tr("来自尝试 %1 · 合并切分面 %2、%3")
                .arg(*attempt.repairOfAttempt)
                .arg((*attempt.repairedCuttingFaces)[0]).arg((*attempt.repairedCuttingFaces)[1]));
        for (const auto& adjustment : attempt.tangentAdjustments)
            evidence.append(tr("内切校正 · 切分面 %1 以切分面 %2 为参考 · 半径增加 %3 mm")
                .arg(adjustment.cuttingFace).arg(adjustment.referenceCuttingFace)
                .arg(adjustment.radiusIncreaseMm, 0, 'g', 6));
    }
    m_visible.clear();
    if (layer == CuttingFaces && !attempt.cuttingFaces.empty()) {
        if (!m_cuttingActor) {
            BRep_Builder builder;
            TopoDS_Compound faces;
            builder.MakeCompound(faces);
            for (std::size_t i = 0; i < attempt.cuttingFaces.size(); ++i)
                if (cutterIndex < 0 || i == static_cast<std::size_t>(cutterIndex))
                    builder.Add(faces, attempt.cuttingFaces[i]);
            m_cuttingActor = shapeActor(faces, deflection);
            m_cuttingActor->GetProperty()->SetColor(.32, .72, .78);
            m_cuttingActor->GetProperty()->SetOpacity(.38);
            m_cuttingActor->GetProperty()->EdgeVisibilityOn();
            m_cuttingActor->GetProperty()->SetEdgeColor(.18, .47, .54);
        }
        m_visible.push_back(m_cuttingActor);
        if (!attempt.openContourEdges.empty()) m_visible.push_back(openContourActor(attempt.openContourEdges));
        if (!attempt.fusedContourEdges.empty())
            m_visible.push_back(openContourActor(attempt.fusedContourEdges, 1., .87, .12, 5.));
        if (!attempt.cuttingIntersectionEdges.empty()) {
            m_visible.push_back(openContourActor(attempt.cuttingIntersectionEdges, .12, .98, .98, 5.));
            evidence.append(tr("亮青色切分交线 %1").arg(attempt.cuttingIntersectionEdges.size()));
        }
        m_details->setText(tr("%1 张切分面").arg(attempt.cuttingFaces.size()));
        const QStringList kinds{tr("平面"), tr("圆柱"), tr("圆锥"), tr("球面"), tr("环面"), tr("自由曲面")};
        for (std::size_t i = 0; i < attempt.cuttingFaceEvidence.size(); ++i) {
            if (cutterIndex >= 0 && i != static_cast<std::size_t>(cutterIndex)) continue;
            const auto& face = attempt.cuttingFaceEvidence[i];
            evidence.append(tr("切分面 %1 · %2 · 面片 %3 · 实体面 %4 · 共享面 %5").arg(i + 1)
                .arg(kinds.at(static_cast<int>(face.kind)))
                .arg(face.patchId ? QString::number(*face.patchId) : QStringLiteral("—"))
                .arg(face.solidFaceCount).arg(face.sharedFaceCount));
            if (face.mergedPatchId) evidence.append(tr("合并来源面片 %1").arg(*face.mergedPatchId));
        }
    } else if (layer == Cells) {
        std::size_t inside = 0, outside = 0, anchors = 0, unknown = 0;
        for (std::size_t i = 0; i < attempt.cells.size(); ++i) {
            const auto& cell = attempt.cells[i];
            inside += cell.label == Label::Inside;
            outside += cell.label == Label::Outside;
            anchors += cell.label == Label::ExteriorAnchor;
            unknown += cell.label == Label::Unclassified;
            if (cellIndex >= 0 ? i != static_cast<std::size_t>(cellIndex) :
                                 isOutside(cell.label) && !m_showOutside->isChecked()) continue;
            if (!m_cells[i]) {
                m_cells[i] = shapeActor(cell.solid, deflection);
                styleCell(m_cells[i], cell.label);
            }
            m_visible.push_back(m_cells[i]);
        }
        if (cellIndex >= 0) {
            const auto& selected = attempt.cells[static_cast<std::size_t>(cellIndex)];
            m_details->setText(tr("Cell %1 · %2 · %3 mm³").arg(cellIndex + 1)
                .arg(cellLabel(selected.label)).arg(selected.volumeMm3, 0, 'g', 7));
            const auto number = [](const std::optional<double>& value) {
                return value ? QString::number(*value, 'g', 5) : QStringLiteral("—");
            };
            evidence.append(tr("穿墙数 %1 · 法向票 %2（%3/%4 个采样）· 内部证据 %5")
                .arg(selected.observedWallCrossings ? QString::number(*selected.observedWallCrossings)
                                                    : QStringLiteral("—"))
                .arg(number(selected.normalVote)).arg(selected.normalVoteSampleCount)
                .arg(selected.interiorSampleCount).arg(number(selected.insideEvidence)));
            if (selected.thinCell) {
                const auto& thin = *selected.thinCell;
                const QStringList statuses{tr("证据不足"), tr("两侧有独立支撑"), tr("疑似重复拟合平面")};
                evidence.append(tr("薄 Cell · 特征厚度 %1 mm · 阈值 %2 mm · %3")
                    .arg(thin.characteristicThicknessMm, 0, 'g', 6).arg(thin.thresholdMm, 0, 'g', 6)
                    .arg(statuses.at(static_cast<int>(thin.status))));
                if (thin.cuttingFaces)
                    evidence.append(tr("切分面 %1、%2 · 间隔 %3 mm · 合计拟合残差 %4 mm")
                        .arg((*thin.cuttingFaces)[0]).arg((*thin.cuttingFaces)[1])
                        .arg(number(thin.planeGapMm)).arg(number(thin.combinedFitResidualMm)));
                if (thin.cuttingFaces)
                    evidence.append(tr("共享观测 %1% · 两侧独占观测 %2%、%3%")
                        .arg(100 * thin.sharedObservationFraction, 0, 'f', 1)
                        .arg(100 * thin.exclusiveObservationFractions[0], 0, 'f', 1)
                        .arg(100 * thin.exclusiveObservationFractions[1], 0, 'f', 1));
            }
            const auto id = static_cast<std::size_t>(cellIndex + 1);
            for (std::size_t i = 0; i < attempt.sharedFaces.size(); ++i) {
                const auto& face = attempt.sharedFaces[i];
                if (face.firstCell != id && face.secondCell != id) continue;
                QStringList cutters;
                for (const auto cutter : face.cuttingFaces) cutters.append(QString::number(cutter));
                evidence.append(tr("共享面 %1 · 相邻 Cell %2 · %3 mm² · 支撑率 %4 · 来源切分面 %5")
                    .arg(i + 1).arg(face.firstCell == id ? face.secondCell : face.firstCell)
                    .arg(face.areaMm2, 0, 'g', 5).arg(number(face.support))
                    .arg(cutters.isEmpty() ? QStringLiteral("—") : cutters.join(QStringLiteral(", "))));
            }
        } else {
            m_details->setText(tr("蓝色内部 %1 · 灰色外部 %2 · 橙色包围盒判外 %3 · 黄色未分类 %4")
                .arg(inside).arg(outside).arg(anchors).arg(unknown));
            const auto thin = std::count_if(attempt.cells.begin(), attempt.cells.end(),
                [](const auto& cell) { return cell.thinCell.has_value(); });
            if (thin) evidence.append(tr("薄 Cell %1 个").arg(thin));
        }
        if (!attempt.holeTools.empty()) {
            m_details->setText(m_details->text() + QStringLiteral("\n") +
                tr("合并 Cell 后应用 %1 个孔刀具，可在「孔切除」查看。").arg(attempt.holeTools.size()));
        }
    } else if ((layer == FinalSolid || showAfterCuts) && !m_finalSolid.IsNull()) {
        if (!m_finalActor) {
            m_finalActor = shapeActor(m_finalSolid, deflection);
            m_finalActor->GetProperty()->SetColor(.81, .83, .86);
        }
        m_visible.push_back(m_finalActor);
        m_details->setText(attempt.holeTools.empty()
            ? tr("通过质检的闭合实体")
            : tr("通过质检的闭合实体 · 已应用 %1 个孔刀具").arg(attempt.holeTools.size()));
        if (m_coverage && m_coverage->surfaceAreaMm2 > 0) {
            const auto& coverage = *m_coverage;
            evidence.append(tr("表面覆盖率 %1% · 有支撑 %2 mm² · 无支撑 %3 mm² · 未测量 %4 mm²")
                .arg(100 * coverage.coveredAreaMm2 / coverage.surfaceAreaMm2, 0, 'f', 1)
                .arg(coverage.coveredAreaMm2, 0, 'g', 6).arg(coverage.uncoveredAreaMm2, 0, 'g', 6)
                .arg(coverage.unmeasuredAreaMm2, 0, 'g', 6));
            for (std::size_t i = 0; i < coverage.faces.size(); ++i) {
                const auto& face = coverage.faces[i];
                evidence.append(tr("实体面 %1 · %2 mm² · 观测支撑 %3").arg(i + 1).arg(face.areaMm2, 0, 'g', 6)
                    .arg(face.sampleCount ? QString::number(100. * face.coveredSampleCount / face.sampleCount, 'f', 1)
                        + QStringLiteral("%") : QStringLiteral("—")));
            }
        }
    } else if (showHoleCuts && !attempt.holeTools.empty()) {
        if (!attempt.solidBeforeHoleCuts.IsNull()) {
            if (!m_beforeHolesActor) {
                m_beforeHolesActor = shapeActor(attempt.solidBeforeHoleCuts, deflection);
                m_beforeHolesActor->GetProperty()->SetColor(.76, .81, .87);
                m_beforeHolesActor->GetProperty()->SetOpacity(.28);
            }
            m_visible.push_back(m_beforeHolesActor);
        }
        if (!m_holeToolsActor) {
            BRep_Builder builder;
            TopoDS_Compound tools;
            builder.MakeCompound(tools);
            for (const auto& tool : attempt.holeTools) builder.Add(tools, tool);
            m_holeToolsActor = shapeActor(tools, deflection);
            m_holeToolsActor->GetProperty()->SetColor(.82, .38, .83);
        }
        m_visible.push_back(m_holeToolsActor);
        m_details->setText(tr("半透明灰色为切孔前基底 · 紫色为 %1 个孔刀具").arg(attempt.holeTools.size()));
        if (attempt.solidBeforeHoleCuts.IsNull())
            m_details->setText(tr("紫色为 %1 个孔刀具，本次切分尚未得到基底。").arg(attempt.holeTools.size()));
    } else {
        m_details->setText(tr("本次重建没有生成切分面"));
    }
    for (const auto& warning : attempt.warnings)
        evidence.append(tr("OCCT 告警 · %1\n%2").arg(QString::fromStdString(warning.operation),
            QString::fromStdString(warning.message).trimmed()));
    m_evidence->setPlainText(evidence.join(QLatin1Char('\n')));
    m_evidence->setVisible(!evidence.isEmpty());
    if (m_showPoints->isChecked()) {
        if (!m_pointsActor) m_pointsActor = observationActor(m_inspection->observationsMm);
        m_visible.push_back(m_pointsActor);
    }
    m_viewer->setInspectionActors(m_visible);
    updateClipping();
}

void BrepInspectionTab::updateClipping()
{
    if (!m_inspection) return;
    const auto axis = m_clipAxis->currentIndex() - 1;
    m_clipPosition->setEnabled(axis >= 0);
    if (axis >= 0) {
        const auto& bounds = m_inspection->boundsMm;
        const auto fraction = m_clipPosition->value() / 1000.;
        const auto value = bounds[2 * axis] + fraction * (bounds[2 * axis + 1] - bounds[2 * axis]);
        double origin[3]{}, normal[3]{};
        origin[axis] = value;
        normal[axis] = 1.;
        m_clip->SetOrigin(origin);
        m_clip->SetNormal(normal);
        m_clipValue->setText(tr("%1 mm").arg(value, 0, 'g', 6));
    } else {
        m_clipValue->clear();
    }
    for (const auto& actor : m_visible) {
        auto* mapper = actor->GetMapper();
        mapper->RemoveAllClippingPlanes();
        if (axis >= 0) mapper->AddClippingPlane(m_clip);
    }
    m_viewer->requestRender();
}

void BrepInspectionTab::createStepControls()
{
    m_step = std::make_unique<StepState>();
    auto& step = *m_step;
    setObjectName(QStringLiteral("brepStepInspectionTab"));
    step.panel = new QWidget(this);
    step.panel->setMaximumWidth(360);
    auto* side = new QVBoxLayout(step.panel);
    side->setContentsMargins(0, 0, 0, 0);
    side->addWidget(new QLabel(tr("平面候选"), step.panel));
    step.list = new QListWidget(step.panel);
    step.list->setObjectName(QStringLiteral("brepStepBoundaryList"));
    side->addWidget(step.list, 1);
    auto* order = new QHBoxLayout;
    auto* up = new QPushButton(tr("上移"), step.panel);
    auto* down = new QPushButton(tr("下移"), step.panel);
    order->addWidget(up);
    order->addWidget(down);
    order->addStretch();
    side->addLayout(order);
    m_viewportLayout->insertWidget(0, step.panel);

    step.index = new QSpinBox(this);
    step.index->setObjectName(QStringLiteral("brepStepIndex"));
    step.index->setPrefix(tr("第 "));
    step.index->setAccessibleName(tr("逐步拼接步数"));
    step.index->setKeyboardTracking(false);
    step.slider = new QSlider(Qt::Horizontal, this);
    step.slider->setAccessibleName(tr("逐步拼接进度"));
    step.mode = new QComboBox(this);
    step.mode->setObjectName(QStringLiteral("brepStepMode"));
    step.mode->addItems({tr("有限轮廓"), tr("试补侧壁"), tr("矩形扩展切分"), tr("局部扩展切分")});
    step.mode->setToolTip(tr("扩展模式用于切分对照。局部扩展根据原始支持点延伸部分边界。"));
    step.feature = new QComboBox(this);
    step.feature->setObjectName(QStringLiteral("brepStepFeature"));
    step.feature->setAccessibleName(tr("检查对象"));
    step.feature->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    step.feature->setMinimumContentsLength(15);
    step.compare = new QCheckBox(tr("对照上一步"), this);
    step.compare->setObjectName(QStringLiteral("brepStepCompare"));
    step.fuse = new QCheckBox(tr("融合邻接边"), this);
    step.fuse->setObjectName(QStringLiteral("brepStepFuseEdges"));
    step.fuse->setToolTip(tr("将容差内且重叠的边对齐到平面公共交线，用金黄色显示融成的共边。"));
    step.fuse->setChecked(true);
    step.onlyFused = new QCheckBox(tr("只看融合边"), this);
    step.onlyFused->setObjectName(QStringLiteral("brepStepOnlyFused"));
    step.locateFusion = new QPushButton(tr("定位融合边"), this);
    step.locateFusion->setObjectName(QStringLiteral("brepStepLocateFusion"));
    step.locateFusion->setEnabled(false);
    step.automatic = new QPushButton(tr("自动插入"), this);
    step.automatic->setCheckable(true);
    step.automatic->setObjectName(QStringLiteral("brepStepAutomatic"));
    step.rollback = new QPushButton(tr("回滚一步"), this);
    step.rollback->setObjectName(QStringLiteral("brepStepRollback"));
    step.reset = new QPushButton(tr("回到起点"), this);
    step.reset->setObjectName(QStringLiteral("brepStepReset"));
    auto* navigation = new QHBoxLayout;
    navigation->addWidget(step.automatic);
    navigation->addWidget(step.rollback);
    navigation->addWidget(step.reset);
    navigation->addWidget(step.index);
    navigation->addWidget(step.slider, 1);
    navigation->addWidget(step.mode);
    navigation->addWidget(step.compare);
    static_cast<QVBoxLayout*>(layout())->insertLayout(1, navigation);
    m_controls->insertWidget(2, step.feature);
    m_controls->insertWidget(3, step.fuse);
    m_controls->insertWidget(4, step.onlyFused);
    m_controls->insertWidget(5, step.locateFusion);

    m_attempt->hide();
    m_cell->hide();
    m_cutter->hide();
    m_layer->clear();
    m_layer->addItems({tr("边与壳"), tr("空间切分")});
    m_showOutside->setText(tr("显示接触包围盒的 Cell"));
    m_showOutside->setChecked(true);
    step.timer = new QTimer(this);
    step.timer->setSingleShot(true);
    step.timer->setInterval(90);
    step.advanceTimer = new QTimer(this);
    step.advanceTimer->setSingleShot(true);
    step.advanceTimer->setInterval(160);
    step.prepareTimer = new QTimer(this);
    step.prepareTimer->setInterval(200);
    connect(step.prepareTimer, &QTimer::timeout, this, [this] {
        const auto& state = *m_step;
        if (!state.session || !state.preparedCount) return;
        m_details->setText(tr("已处理轮廓 %1 / %2").arg(state.preparedCount->load(std::memory_order_relaxed))
            .arg(state.session->inputs.size()));
    });
    connect(step.timer, &QTimer::timeout, this, &BrepInspectionTab::runStep);
    connect(step.index, &QSpinBox::valueChanged, step.slider, &QSlider::setValue);
    connect(step.slider, &QSlider::valueChanged, step.index, &QSpinBox::setValue);
    const auto pauseAndSchedule = [this] {
        m_step->automatic->setChecked(false);
        scheduleStep();
    };
    connect(step.index, &QSpinBox::valueChanged, this, pauseAndSchedule);
    connect(step.mode, &QComboBox::currentIndexChanged, this, [this, pauseAndSchedule](int index) {
        const auto mode = static_cast<reconstruction::BrepStepMode>(index);
        if (mode == reconstruction::BrepStepMode::ExpandedPlanes || mode == reconstruction::BrepStepMode::LocallyExtendedContours)
            m_step->onlyFused->setChecked(false);
        pauseAndSchedule();
    });
    connect(step.fuse, &QCheckBox::toggled, this, pauseAndSchedule);
    connect(step.onlyFused, &QCheckBox::toggled, this, [this](bool enabled) {
        const auto selection = m_step->feature->currentData();
        populateStepFeatures();
        const int item = m_step->feature->findData(selection);
        if (item > 0) m_step->feature->setCurrentIndex(item);
        else displayStep();
        if (enabled) locateStepFusion();
    });
    connect(step.locateFusion, &QPushButton::clicked, this, &BrepInspectionTab::locateStepFusion);
    connect(step.compare, &QCheckBox::toggled, this, &BrepInspectionTab::scheduleStep);
    connect(step.list, &QListWidget::itemChanged, this, pauseAndSchedule);
    connect(step.feature, &QComboBox::currentIndexChanged, this, &BrepInspectionTab::displayStep);
    connect(step.automatic, &QPushButton::toggled, this, [this](bool active) {
        auto& state = *m_step;
        state.automatic->setText(active ? tr("暂停自动插入") : tr("自动插入"));
        state.automatic->setEnabled(active || state.index->value() < state.index->maximum());
        if (active) scheduleStep();
        else state.advanceTimer->stop();
    });
    connect(step.advanceTimer, &QTimer::timeout, this, [this] {
        auto& state = *m_step;
        if (!state.automatic->isChecked() || state.index->value() >= state.index->maximum()) return;
        const QSignalBlocker block(state.index);
        state.index->setValue(state.index->value() + 1);
        scheduleStep();
    });
    connect(step.rollback, &QPushButton::clicked, this, [this] {
        m_step->index->setValue(m_step->index->value() - 1);
    });
    connect(step.reset, &QPushButton::clicked, this, [this] { m_step->index->setValue(0); });
    const auto move = [this, pauseAndSchedule](int offset) {
        auto* list = m_step->list;
        const int row = list->currentRow();
        const int target = row + offset;
        if (row < 0 || target < 0 || target >= list->count()) return;
        list->insertItem(target, list->takeItem(row));
        list->setCurrentRow(target);
        pauseAndSchedule();
    };
    connect(up, &QPushButton::clicked, this, [move] { move(-1); });
    connect(down, &QPushButton::clicked, this, [move] { move(1); });
    m_viewer->installEventFilter(this);
}

void BrepInspectionTab::setStepSession(std::shared_ptr<const BrepStepSession> session)
{
    if (!m_step) createStepControls();
    invalidateStepSession();
    if (session->inputs.empty()) {
        m_summary->setText(tr("尚无已拟合的平面"));
        m_details->setText(tr("请载入点云并运行曲面与关系分析，然后重新打开逐步拼接。"));
        return;
    }
    m_step->session = std::move(session);
    m_step->intersections = std::make_shared<reconstruction::BrepStepIntersectionCache>();
    m_step->frame = true;
    m_inspection = {m_step->session, &m_step->session->inspection};
    m_summary->setText(tr("%1 · 正在后台准备 %2 个平面的有限轮廓")
        .arg(m_step->session->sourceName).arg(m_step->session->inputs.size()));
    m_clipAxis->setCurrentIndex(0);
    runStep();
}

void BrepInspectionTab::invalidateStepSession()
{
    if (!m_step) return;
    auto& step = *m_step;
    ++step.generation;
    if (step.worker) step.worker->requestInterruption();
    step.automatic->setChecked(false);
    step.automatic->setEnabled(false);
    step.rollback->setEnabled(false);
    step.reset->setEnabled(false);
    step.timer->stop();
    step.prepareTimer->stop();
    step.session.reset();
    step.boundaries.reset();
    step.preparedCount.reset();
    step.intersections.reset();
    step.cache.clear();
    step.shown.reset();
    step.current.reset();
    step.previous.reset();
    step.inputActors = {};
    step.cellActors.clear();
    step.splitActors.clear();
    step.previousCellsActor = nullptr;
    step.picks.clear();
    m_inspection.reset();
    m_pointsActor = nullptr;
    m_visible.clear();
    m_viewer->setInspectionActors({});
    step.list->clear();
    step.index->setEnabled(false);
    step.slider->setEnabled(false);
    populateStepFeatures();
    m_details->clear();
    m_evidence->clear();
    m_summary->setText(tr("点云或确认轮廓已变化，请重新打开逐步拼接。"));
}

void BrepInspectionTab::scheduleStep()
{
    auto& step = *m_step;
    if (!step.boundaries) return;
    step.advanceTimer->stop();
    int count = 0;
    for (int i = 0; i < step.list->count(); ++i)
        count += step.list->item(i)->checkState() == Qt::Checked;
    const QSignalBlocker indexSignal(step.index), sliderSignal(step.slider);
    step.index->setRange(0, count);
    step.slider->setRange(0, count);
    step.index->setEnabled(count > 0);
    step.slider->setEnabled(count > 0);
    step.slider->setValue(step.index->value());
    step.index->setSuffix(tr(" / %1").arg(count));
    step.automatic->setEnabled(step.automatic->isChecked() || step.index->value() < count);
    step.rollback->setEnabled(step.index->value() > 0);
    step.reset->setEnabled(step.index->value() > 0);
    step.timer->start();
}

void BrepInspectionTab::runStep()
{
    auto& step = *m_step;
    if (!step.session) return;
    const auto session = step.session;
    const auto generation = step.generation;
    if (!step.boundaries) {
        if (step.worker) return;
        auto prepared = std::make_shared<std::vector<reconstruction::BrepStepBoundary>>();
        step.preparedCount = std::make_shared<std::atomic_size_t>(0);
        auto* worker = QThread::create([session, prepared, progress = step.preparedCount] {
            const auto* thread = QThread::currentThread();
            const auto cancelled = [thread] { return thread->isInterruptionRequested(); };
            for (const auto& input : session->inputs) {
                if (cancelled()) return;
                prepared->push_back(prepareStepInput(input, *session, cancelled));
                progress->store(prepared->size(), std::memory_order_relaxed);
            }
        });
        step.worker = worker;
        connect(worker, &QThread::finished, worker, &QObject::deleteLater);
        connect(worker, &QThread::finished, this, [this, generation, prepared] {
            auto& state = *m_step;
            state.worker = nullptr;
            state.prepareTimer->stop();
            state.preparedCount.reset();
            if (generation != state.generation) {
                runStep();
                return;
            }
            state.boundaries = prepared;
            std::vector<std::size_t> order(prepared->size());
            std::iota(order.begin(), order.end(), 0);
            const auto usableByDefault = [&](std::size_t i) {
                const auto& input = state.session->inputs[i];
                return (*prepared)[i].error.empty() && (input.confirmed || input.supportAccepted.value_or(true));
            };
            std::vector<double> areas;
            for (const auto i : order) {
                if (usableByDefault(i)) areas.push_back((*prepared)[i].areaMm2);
            }
            if (areas.empty()) {
                for (const auto& face : *prepared)
                    if (face.error.empty()) areas.push_back(face.areaMm2);
            }
            std::sort(areas.begin(), areas.end());
            const auto middle = areas.size() / 2;
            const double referenceArea = areas.empty() ? 1. : std::max(1e-12,
                .5 * (areas[(areas.size() - 1) / 2] + areas[middle]));
            std::vector<double> scores(prepared->size());
            for (const auto i : order) {
                const auto& input = state.session->inputs[i];
                const double confidenceWeight = .25 + .75 * std::clamp(input.confidence, 0., 1.);
                const double supportWeight = input.supportAccepted.value_or(false) ? 1. : .85;
                scores[i] = std::log1p((*prepared)[i].areaMm2 / referenceArea) * confidenceWeight * supportWeight;
            }
            const auto rank = [&](std::size_t i) {
                const auto& input = state.session->inputs[i];
                return std::make_tuple(!(*prepared)[i].error.empty(), !usableByDefault(i),
                    -scores[i], -(*prepared)[i].areaMm2, input.residualMm, input.id);
            };
            std::sort(order.begin(), order.end(), [&](auto a, auto b) { return rank(a) < rank(b); });
            int usable = 0;
            bool autoStart = false;
            {
                const QSignalBlocker listSignals(state.list);
                for (const auto i : order) {
                    const auto& input = state.session->inputs[i];
                    const auto& face = (*prepared)[i];
                    const auto support = input.supportAccepted
                        ? (*input.supportAccepted ? tr("支撑通过") : tr("支撑未通过"))
                        : tr("无支撑验证");
                    auto caption = tr("#%1 %2\n%3 mm² · 可信度 %4 · 排序分 %5\n%6 · 残差 %7 mm · %8")
                        .arg(input.id).arg(input.name).arg(face.areaMm2, 0, 'g', 5)
                        .arg(input.confidence, 0, 'f', 2).arg(scores[i], 0, 'g', 3)
                        .arg(support).arg(input.residualMm, 0, 'g', 4)
                        .arg(input.confirmed ? tr("人工确认") : tr("自动工程轮廓"));
                    if (!face.error.empty()) caption += tr("\n轮廓无效");
                    auto* item = new QListWidgetItem(caption, state.list);
                    item->setData(Qt::UserRole, static_cast<int>(i));
                    item->setData(Qt::UserRole + 1, input.confirmed.has_value());
                    const bool include = usableByDefault(i);
                    item->setCheckState(include ? Qt::Checked : Qt::Unchecked);
                    if (!face.error.empty()) {
                        item->setFlags(item->flags() & ~Qt::ItemIsUserCheckable);
                        item->setToolTip(QString::fromStdString(face.error));
                    } else {
                        item->setToolTip(tr("排序分 %1 · 面积基准 %2 mm²")
                            .arg(scores[i], 0, 'g', 5).arg(referenceArea, 0, 'g', 5));
                        if (include) {
                            ++usable;
                            autoStart |= !input.confirmed;
                        }
                    }
                }
            }
            {
                const QSignalBlocker block(state.index);
                state.index->setRange(0, usable);
                state.index->setValue(autoStart ? 0 : std::min(usable, 1));
            }
            m_summary->setText(tr("%1 · %2 个平面候选，默认勾选 %3 个 · 容差 %4 mm")
                .arg(state.session->sourceName).arg(prepared->size()).arg(usable)
                .arg(state.session->toleranceMm, 0, 'g', 5));
            scheduleStep();
            state.automatic->setChecked(autoStart && isVisible());
        });
        step.prepareTimer->start();
        worker->start();
        return;
    }

    const auto key = step.key();
    auto before = key;
    const bool compare = step.compare->isChecked() && !key.inputs.empty();
    if (compare) before.inputs.pop_back();
    const auto current = step.lookup(key);
    if (current) {
        const auto previous = compare ? step.lookup(before) : nullptr;
        if (step.previous != previous) step.previousCellsActor = nullptr;
        step.previous = previous;
        step.shown = key;
        if (step.current != current) {
            step.current = current;
            step.inputActors = {};
            step.cellActors.assign(current->partition.cells.size(), {});
            step.splitActors.assign(current->splitFaces.size(), {});
            populateStepFeatures();
        }
        displayStep();
        if (!compare || previous) {
            if (step.automatic->isChecked()) {
                if (step.index->value() == step.index->maximum() ||
                    !current->partition.error.empty() || !current->sewingError.empty())
                    step.automatic->setChecked(false);
                else step.advanceTimer->start();
            }
            return;
        }
    } else {
        m_details->setText(step.shown
            ? tr("正在计算第 %1 步 · 当前显示第 %2 步").arg(key.inputs.size()).arg(step.shown->inputs.size())
            : tr("正在计算第 %1 步…").arg(key.inputs.size()));
    }
    const auto missing = current ? before : key;
    if (step.worker) {
        if (step.running && !(*step.running == missing)) step.worker->requestInterruption();
        return;
    }

    auto result = std::make_shared<reconstruction::BrepStepResult>();
    auto complete = std::make_shared<bool>(false);
    auto* worker = QThread::create([session, prepared = step.boundaries, intersections = step.intersections,
                                   missing, result, complete] {
        std::vector<const reconstruction::BrepStepBoundary*> inputs;
        for (const auto i : missing.inputs) inputs.push_back(&prepared->at(i));
        const auto* thread = QThread::currentThread();
        const auto cancelled = [thread] { return thread->isInterruptionRequested(); };
        if (cancelled()) return;
        *result = reconstruction::inspectBrepStep(inputs, session->inspection.boundsMm,
            session->toleranceMm, missing.mode, cancelled, intersections.get(), missing.fuseEdges,
            session->relatedPatches);
        *complete = !cancelled();
    });
    step.running = missing;
    step.worker = worker;
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    connect(worker, &QThread::finished, this, [this, generation, missing, result, complete] {
        auto& state = *m_step;
        state.worker = nullptr;
        state.running.reset();
        if (*complete && generation == state.generation) {
            state.cache.push_front({missing, result});
            if (state.cache.size() > 6) state.cache.pop_back();
        }
        if (!state.timer->isActive()) runStep();
    });
    worker->start();
}

void BrepInspectionTab::populateStepFeatures()
{
    auto& step = *m_step;
    const QSignalBlocker block(step.feature);
    step.feature->clear();
    step.edgeItems.clear();
    const bool cellsView = m_layer->currentIndex() == Cells;
    const bool onlyFused = !cellsView && step.onlyFused->isChecked();
    step.onlyFused->setVisible(!cellsView);
    step.locateFusion->setVisible(!cellsView);
    step.locateFusion->setEnabled(false);
    step.feature->addItem(onlyFused ? tr("全部融合边") : tr("全部检查对象"));
    if (!step.current) return;
    if (cellsView) {
        for (std::size_t i = 0; i < step.current->partition.cells.size(); ++i)
            step.feature->addItem(tr("Cell %1").arg(i + 1));
        for (std::size_t i = 0; i < step.current->splitFaces.size(); ++i)
            step.feature->addItem(tr("分割面片 %1 · %2 个相邻 Cell")
                .arg(i + 1).arg(step.current->splitFaces[i].cells.size()));
    } else {
        const QStringList kinds{tr("相交线"), tr("缝合共边"), tr("自由边"), tr("非流形边"), tr("融合边"), tr("扩展切分交线")};
        step.edgeItems.assign(step.current->edges.size(), -1);
        for (std::size_t i = 0; i < step.current->edges.size(); ++i) {
            const auto kind = step.current->edges[i].kind;
            if (kind == EdgeKind::Fused) step.locateFusion->setEnabled(true);
            if (onlyFused && kind != EdgeKind::Fused) continue;
            step.edgeItems[i] = step.feature->count();
            step.feature->addItem(tr("%1 · %2").arg(kinds.at(int(kind))).arg(i + 1), static_cast<int>(i));
        }
    }
}

void BrepInspectionTab::locateStepFusion()
{
    auto& step = *m_step;
    if (!step.current || m_layer->currentIndex() == Cells) return;
    const auto selection = step.feature->currentData();
    const int selected = selection.isValid() ? selection.toInt() : -1;
    const auto& edges = step.current->edges;
    const bool locateSelected = selected >= 0 && edges[selected].kind == EdgeKind::Fused;
    const double inf = std::numeric_limits<double>::infinity();
    double bounds[]{inf, -inf, inf, -inf, inf, -inf};
    for (std::size_t i = 0; i < edges.size(); ++i) {
        if (edges[i].kind != EdgeKind::Fused || (locateSelected && i != static_cast<std::size_t>(selected))) continue;
        for (const auto& p : edges[i].pointsMm) {
            bounds[0] = std::min(bounds[0], p.x); bounds[1] = std::max(bounds[1], p.x);
            bounds[2] = std::min(bounds[2], p.y); bounds[3] = std::max(bounds[3], p.y);
            bounds[4] = std::min(bounds[4], p.z); bounds[5] = std::max(bounds[5], p.z);
        }
    }
    if (!std::isfinite(bounds[0])) return;
    m_clipAxis->setCurrentIndex(0);
    auto* renderer = m_viewer->renderWindow()->GetRenderers()->GetFirstRenderer();
    renderer->ResetCamera(bounds);
    m_viewer->applyCamera(m_viewer->cameraParameters());
}

namespace {
std::optional<double> nearbyFreeEdgeGap(const reconstruction::BrepStepEdge& edge,
    const std::vector<reconstruction::BrepStepEdge>& edges, double maxGap)
{
    if (edge.kind != EdgeKind::Free || edge.sources.empty() || edge.pointsMm.size() != 2) return {};
    const auto start = edge.pointsMm.front();
    const auto end = edge.pointsMm.back();
    const double midpoint[]{.5 * (start.x + end.x), .5 * (start.y + end.y), .5 * (start.z + end.z)};
    double direction[]{end.x - start.x, end.y - start.y, end.z - start.z};
    vtkMath::Normalize(direction);
    std::optional<double> nearest;
    for (const auto& other : edges) {
        if (other.kind != EdgeKind::Free || other.sources.empty() ||
            other.sources == edge.sources || other.pointsMm.size() != 2) continue;
        const auto a = other.pointsMm.front(), b = other.pointsMm.back();
        const double p[]{a.x, a.y, a.z}, q[]{b.x, b.y, b.z};
        double v[]{b.x - a.x, b.y - a.y, b.z - a.z};
        vtkMath::Normalize(v);
        if (std::abs(vtkMath::Dot(v, direction)) < .99) continue;
        double t = 0;
        const double gap = std::sqrt(vtkLine::DistanceToLine(midpoint, p, q, t));
        if (t >= 0 && t <= 1 && gap <= maxGap && (!nearest || gap < *nearest)) nearest = gap;
    }
    return nearest;
}
} // namespace

void BrepInspectionTab::displayStep()
{
    auto& step = *m_step;
    if (!m_inspection || !step.shown) return;
    m_visible.clear();
    step.picks.clear();
    const auto& key = *step.shown;
    const bool expanded = key.mode == reconstruction::BrepStepMode::ExpandedPlanes ||
        key.mode == reconstruction::BrepStepMode::LocallyExtendedContours;
    const bool cellsView = m_layer->currentIndex() == Cells;
    const bool onlyFused = !cellsView && step.onlyFused->isChecked();
    if (m_showPoints->isChecked() && !onlyFused) {
        if (!m_pointsActor) m_pointsActor = observationActor(m_inspection->observationsMm);
        m_visible.push_back(m_pointsActor);
    }
    m_showOutside->setVisible(cellsView);
    if (!step.current) {
        m_details->setText(tr("正在计算第 %1 步…").arg(key.inputs.size()));
        m_evidence->clear();
    } else {
        const auto& result = *step.current;
        const int selected = step.feature->currentIndex();
        const auto sourceNames = [this](const std::vector<reconstruction::PatchId>& ids) {
            QStringList values;
            for (const auto id : ids) values.append(QStringLiteral("#%1").arg(id));
            return values.isEmpty() ? tr("—") : values.join(QStringLiteral(", "));
        };
        const auto latest = key.inputs.empty() ? 0 : step.session->inputs[key.inputs.back()].id;
        const auto& bounds = m_inspection->boundsMm;
        const auto deflection = std::max(1e-5,
            std::max({bounds[1] - bounds[0], bounds[3] - bounds[2], bounds[5] - bounds[4]}) * .001);
        const auto registerPick = [&](const vtkSmartPointer<vtkActor>& actor, std::vector<int> items) {
            actor->PickableOn();
            step.picks.emplace(actor.GetPointer(), std::move(items));
            m_visible.push_back(actor);
        };
        BRep_Builder builder;
        const auto addInputFaces = [&](bool highlight) {
            auto& actor = step.inputActors[highlight];
            if (actor) {
                m_visible.push_back(actor);
                return;
            }
            TopoDS_Compound faces;
            builder.MakeCompound(faces);
            bool added = false;
            for (const auto& face : result.contourFaces) {
                if ((face.source == latest) != highlight) continue;
                builder.Add(faces, face.shape);
                added = true;
            }
            if (added) {
                actor = shapeActor(faces, deflection);
                if (highlight) actor->GetProperty()->SetColor(.25, .71, 1.);
                else actor->GetProperty()->SetColor(.59, .64, .72);
                actor->GetProperty()->SetOpacity(highlight ? .55 : .26);
                m_visible.push_back(actor);
            }
        };
        QStringList evidence;
        if (latest) evidence << tr("本步加入 %1 %2").arg(sourceNames({latest}), step.session->inputs[key.inputs.back()].name);
        else evidence << tr("起始包围盒");
        if (!result.sewingError.empty()) evidence << QString::fromStdString(result.sewingError);
        if (!result.partition.error.empty()) evidence << QString::fromStdString(result.partition.error);
        if (result.partition.inferredSideFaceCount)
            evidence << tr("试补侧壁 %1 张").arg(result.partition.inferredSideFaceCount);
        appendLocalContactEvidence(evidence, result.partition);
        if (step.compare->isChecked() && !step.previous && latest)
            evidence << tr("正在准备上一步的对照…");
        const auto countEdges = [](const auto& value, EdgeKind kind) {
            return std::count_if(value.edges.begin(), value.edges.end(), [kind](const auto& edge) {
                return edge.kind == kind;
            });
        };
        const auto cuttingEdgeSummary = tr("亮青色切分交线 %1").arg(countEdges(result, EdgeKind::CuttingIntersection));
        if (!cellsView) {
            const auto selection = step.feature->currentData();
            const int edgeIndex = selection.isValid() ? selection.toInt() : -1;
            if (onlyFused) {
                std::unordered_set<reconstruction::PatchId> sources;
                for (std::size_t i = 0; i < result.edges.size(); ++i) {
                    const auto& edge = result.edges[i];
                    if (edge.kind == EdgeKind::Fused && (edgeIndex < 0 || i == static_cast<std::size_t>(edgeIndex)))
                        sources.insert(edge.sources.begin(), edge.sources.end());
                }
                if (!sources.empty()) {
                    TopoDS_Compound context;
                    builder.MakeCompound(context);
                    for (const auto& face : result.contourFaces)
                        if (sources.count(face.source)) builder.Add(context, face.shape);
                    auto actor = shapeActor(context, deflection);
                    actor->GetProperty()->SetColor(.59, .64, .72);
                    actor->GetProperty()->SetOpacity(.18);
                    m_visible.push_back(actor);
                } else evidence << tr("本步没有融合边。");
            } else {
                addInputFaces(false);
                addInputFaces(true);
            }
            if (!onlyFused && key.inputs.empty() && !result.partition.cells.empty()) {
                auto& actor = step.cellActors.front();
                if (!actor) {
                    actor = shapeActor(result.partition.cells.front().solid, deflection);
                    styleCell(actor, Label::ExteriorAnchor);
                }
                m_visible.push_back(actor);
            }
            if (!onlyFused && result.partition.inferredSideFaceCount) {
                TopoDS_Compound inferred;
                builder.MakeCompound(inferred);
                for (std::size_t i = 0; i < result.partition.cuttingFaces.size(); ++i)
                    if (!result.partition.cuttingFaceEvidence[i].patchId)
                        builder.Add(inferred, result.partition.cuttingFaces[i]);
                auto actor = shapeActor(inferred, deflection);
                actor->GetProperty()->SetColor(.82, .52, .89);
                actor->GetProperty()->SetOpacity(.48);
                m_visible.push_back(actor);
            }
            const std::array<std::array<double, 3>, 6> colors{{
                {.26, .72, 1.}, {.22, .85, .47}, {1., .58, .16}, {.95, .28, .70}, {1., .87, .12}, {.12, .98, .98}}};
            if (!onlyFused && step.previous) {
                std::vector<std::vector<modeling::Vec3>> ghost;
                for (const auto& edge : step.previous->edges)
                    if (edge.kind == EdgeKind::Free) ghost.push_back(edge.pointsMm);
                if (!ghost.empty()) m_visible.push_back(openContourActor(ghost, .65, .69, .73, 5.));
                evidence << tr("上一步灰线为自由边 · 自由边 %1 → %2 · 闭壳 %3 → %4")
                    .arg(countEdges(*step.previous, EdgeKind::Free)).arg(countEdges(result, EdgeKind::Free))
                    .arg(step.previous->closedShells).arg(result.closedShells);
            }
            for (std::size_t kind = 0; kind < colors.size(); ++kind) {
                std::vector<std::vector<modeling::Vec3>> lines;
                std::vector<int> items;
                for (std::size_t i = 0; i < result.edges.size(); ++i) {
                    if (step.edgeItems[i] < 0 || static_cast<std::size_t>(result.edges[i].kind) != kind) continue;
                    lines.push_back(result.edges[i].pointsMm);
                    items.push_back(step.edgeItems[i]);
                }
                if (lines.empty()) continue;
                const auto& color = colors[kind];
                const auto edgeKind = static_cast<EdgeKind>(kind);
                const double width = edgeKind == EdgeKind::Fused || edgeKind == EdgeKind::CuttingIntersection ? 5. :
                    edgeKind == EdgeKind::Intersection ? 1. : 3.;
                registerPick(openContourActor(lines, color[0], color[1], color[2], width),
                    std::move(items));
            }
            if (edgeIndex >= 0) {
                const auto& edge = result.edges.at(edgeIndex);
                m_visible.push_back(edge.kind == EdgeKind::Fused
                    ? openContourActor({edge.pointsMm}, 1., .94, .32, 7.)
                    : openContourActor({edge.pointsMm}, 1., 1., .82, 5.));
                evidence << tr("来源面片 %1 · 边长 %2 mm")
                    .arg(sourceNames(edge.sources)).arg(edge.lengthMm, 0, 'g', 6);
                if (edge.maxAdjustmentMm)
                    evidence << tr("融合时端点最大移动 %1 mm").arg(*edge.maxAdjustmentMm, 0, 'g', 6);
                const auto gap = nearbyFreeEdgeGap(edge, result.edges, 8 * step.session->toleranceMm);
                if (gap) evidence << tr("此边中点到附近平行自由边约 %1 mm").arg(*gap, 0, 'g', 5);
            }
            const auto intersections = expanded ? cuttingEdgeSummary :
                tr("蓝色相交线 %1").arg(countEdges(result, EdgeKind::Intersection));
            m_details->setText(tr("开放壳 %1 · 闭壳 %2 · %3 · 绿色共边 %4 · 橙色自由边 %5 · 紫色非流形边 %6 · 金黄色融合边 %7")
                .arg(result.openShells).arg(result.closedShells)
                .arg(intersections).arg(countEdges(result, EdgeKind::Shared))
                .arg(countEdges(result, EdgeKind::Free)).arg(countEdges(result, EdgeKind::NonManifold))
                .arg(countEdges(result, EdgeKind::Fused)));
        } else {
            evidence << tr("布尔容差 %1 mm").arg(result.partition.fuzzyToleranceMm, 0, 'g', 5);
            const auto& cells = result.partition.cells;
            const int cellCount = static_cast<int>(cells.size());
            if (step.previous) {
                auto& actor = step.previousCellsActor;
                if (!actor && !step.previous->partition.cells.empty()) {
                    TopoDS_Compound ghost;
                    builder.MakeCompound(ghost);
                    for (const auto& cell : step.previous->partition.cells) builder.Add(ghost, cell.solid);
                    actor = shapeActor(ghost, deflection);
                    actor->GetProperty()->SetColor(.65, .69, .73);
                    actor->GetProperty()->SetRepresentationToWireframe();
                    actor->GetProperty()->SetOpacity(.27);
                }
                if (actor) m_visible.push_back(actor);
                evidence << tr("灰色线框为上一步 · Cell %1 → %2 · 分割面片 %3 → %4")
                    .arg(step.previous->partition.cells.size()).arg(cellCount)
                    .arg(step.previous->splitFaces.size()).arg(result.splitFaces.size());
            }
            for (int i = 0; i < cellCount; ++i) {
                const auto& cell = cells[i];
                if (selected == 0 && !m_showOutside->isChecked() && cell.label == Label::ExteriorAnchor) continue;
                if (selected > 0 && selected <= cellCount && selected != i + 1) continue;
                if (selected > cellCount) {
                    const auto& neighbors = result.splitFaces[selected - cellCount - 1].cells;
                    if (std::find(neighbors.begin(), neighbors.end(), static_cast<std::size_t>(i + 1)) == neighbors.end())
                        continue;
                }
                auto& actor = step.cellActors[i];
                if (!actor) actor = shapeActor(cell.solid, deflection);
                styleCell(actor, cell.label);
                if (selected == i + 1) {
                    actor->GetProperty()->SetColor(.51, .82, 1.);
                    evidence << tr("Cell %1 · %2 mm³ · %3").arg(i + 1).arg(cell.volumeMm3, 0, 'g', 6)
                        .arg(cell.label == Label::ExteriorAnchor ? tr("接触包围盒") : tr("未分类"));
                }
                registerPick(actor, {i + 1});
            }
            std::size_t shared = 0;
            for (std::size_t i = 0; i < result.splitFaces.size(); ++i) {
                const auto& face = result.splitFaces[i];
                shared += face.cells.size() == 2;
                const int item = cellCount + static_cast<int>(i) + 1;
                if (selected > cellCount && selected != item) continue;
                if (selected > 0 && selected <= cellCount &&
                    std::find(face.cells.begin(), face.cells.end(), static_cast<std::size_t>(selected)) == face.cells.end()) continue;
                const auto added = latest && std::find(face.sources.begin(), face.sources.end(), latest) != face.sources.end();
                auto& actor = step.splitActors[i];
                if (!actor) actor = shapeActor(face.shape, deflection);
                auto* property = actor->GetProperty();
                if (face.localContourExtension) property->SetColor(.09, .86, .82);
                else if (face.sources.empty()) property->SetColor(.82, .52, .89);
                else if (added || selected == item) property->SetColor(.25, .71, 1.);
                else property->SetColor(.46, .76, .66);
                property->SetOpacity(selected == item ? .92 : added ? .75 : .36);
                property->EdgeVisibilityOn();
                registerPick(actor, {item});
                if (selected == item || (selected > 0 && selected <= cellCount)) {
                    QStringList neighbors;
                    for (const auto id : face.cells) neighbors << QString::number(id);
                    evidence << tr("分割面片 %1 · 来源 %2 · 相邻 Cell %3 · 面积 %4 mm²")
                        .arg(i + 1).arg(sourceNames(face.sources))
                        .arg(neighbors.isEmpty() ? tr("无") : neighbors.join(QStringLiteral(", ")))
                        .arg(face.areaMm2, 0, 'g', 6);
                }
            }
            std::vector<std::vector<modeling::Vec3>> merged, cuttingIntersections;
            for (const auto& edge : result.edges) {
                if (edge.kind == EdgeKind::Fused) merged.push_back(edge.pointsMm);
                if (edge.kind == EdgeKind::CuttingIntersection) cuttingIntersections.push_back(edge.pointsMm);
            }
            if (!merged.empty()) m_visible.push_back(openContourActor(merged, 1., .87, .12, 5.));
            if (!cuttingIntersections.empty())
                m_visible.push_back(openContourActor(cuttingIntersections, .12, .98, .98, 5.));
            m_details->setText(tr("Cell %1 · 双侧共享面 %2 · 其他分割面片 %3 · 金黄色融合边 %4")
                .arg(cellCount).arg(shared).arg(result.splitFaces.size() - shared).arg(merged.size()) +
                (expanded ? QStringLiteral(" · ") + cuttingEdgeSummary : QString{}));
        }
        m_evidence->setPlainText(evidence.join(QLatin1Char('\n')));
    }
    m_viewer->setInspectionActors(m_visible);
    updateClipping();
    if (step.frame && step.current && isVisible()) {
        step.frame = false;
        m_viewer->resetCamera();
    }
}

bool BrepInspectionTab::eventFilter(QObject* watched, QEvent* event)
{
    if (m_step && watched == m_viewer) {
        if (event->type() == QEvent::MouseButtonPress) {
            const auto* mouse = static_cast<QMouseEvent*>(event);
            m_step->press = mouse->position().toPoint();
        } else if (event->type() == QEvent::MouseButtonRelease && !m_step->picks.empty()) {
            const auto* mouse = static_cast<QMouseEvent*>(event);
            const auto point = mouse->position().toPoint();
            if (mouse->button() == Qt::LeftButton && (point - m_step->press).manhattanLength() <= 4) {
                vtkNew<vtkCellPicker> picker;
                picker->PickFromListOn();
                for (const auto& item : m_step->picks) picker->AddPickList(item.first);
                const auto ratio = m_viewer->devicePixelRatioF();
                auto* window = m_viewer->renderWindow();
                if (picker->Pick(point.x() * ratio, window->GetSize()[1] - 1 - point.y() * ratio, 0,
                        window->GetRenderers()->GetFirstRenderer())) {
                    const auto found = m_step->picks.find(picker->GetActor());
                    if (found != m_step->picks.end()) {
                        const auto& items = found->second;
                        const auto cell = picker->GetCellId();
                        if (items.size() == 1) m_step->feature->setCurrentIndex(items.front());
                        else if (cell >= 0 && static_cast<std::size_t>(cell) < items.size())
                            m_step->feature->setCurrentIndex(items[cell]);
                    }
                }
            }
        }
    }
    return QWidget::eventFilter(watched, event);
}
