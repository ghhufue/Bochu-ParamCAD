#include "app/BrepInspectionTab.h"
#include "rendering/OcctShapeTessellator.h"
#include "ui/viewport/VTKViewer.h"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRep_Builder.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>

#include <QCheckBox>
#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QSignalBlocker>
#include <QSlider>
#include <QStandardItemModel>
#include <QStringList>
#include <QVBoxLayout>

#include <vtkActor.h>
#include <vtkCellArray.h>
#include <vtkNew.h>
#include <vtkPlane.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>

#include <algorithm>

namespace {
using Label = reconstruction::BrepInspectionCell::Label;
using Attempt = reconstruction::BrepInspectionAttempt;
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

vtkSmartPointer<vtkActor> openContourActor(const std::vector<std::vector<modeling::Vec3>>& edges)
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
    actor->GetProperty()->SetColor(1., .6, .17);
    actor->GetProperty()->SetLineWidth(3.);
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
} // namespace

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
    auto* controls = new QHBoxLayout;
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
    layout->addWidget(m_viewer, 1);

    connect(m_layer, &QComboBox::currentIndexChanged, this, &BrepInspectionTab::updateDisplay);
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

BrepInspectionTab::~BrepInspectionTab() = default;

void BrepInspectionTab::showEvent(QShowEvent* event)
{
    QWidget::showEvent(event);
    if (m_framePending) frameResult();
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
    for (const auto& attempt : m_attempts)
        m_attempt->addItem((attempt->repairOfAttempt ? tr("局部重切 %1 · %2 mm") : tr("尝试 %1 · %2 mm"))
            .arg(attempt->number).arg(attempt->fuzzyToleranceMm, 0, 'g', 5));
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
        if (attempt.contourSewing) {
            evidence.append(tr("轮廓缝合 · 已确认面 %1 · 推断侧壁 %2 · 未闭合边 %3")
                .arg(attempt.contourFaceCount).arg(attempt.inferredSideFaceCount).arg(attempt.openContourEdges.size()));
        } else {
            evidence.append(tr("外部锚点 %1 · Cell 连通分量 %2 · 内部连通分量 %3 · 共享面 %4")
                .arg(attempt.exteriorAnchorCount).arg(attempt.cellComponentCount).arg(attempt.insideComponentCount)
                .arg(attempt.sharedFaces.size()));
        }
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
