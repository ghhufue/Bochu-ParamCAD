#include "app/PlanarJunctionPanel.h"

#include "app/FacePhotoDialog.h"
#include "app/ProjectPaths.h"
#include "core/PointCloudDocument.h"
#include "io/PreparedPhotoEdges.h"
#include "io/SurfaceEvidenceAdapter.h"
#include "ui/viewport/VTKViewer.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QThread>
#include <QVBoxLayout>

#include <vtkActor.h>
#include <vtkCellArray.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkRendererCollection.h>

#include <algorithm>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace {

using reconstruction::PlanarSurfaceInput;

void copyMesh(PlanarSurfaceInput& destination, const PointCloudSurfaceMesh& mesh)
{
    destination.vertices.clear();
    destination.triangles.clear();
    destination.vertices.reserve(mesh.positions.size());
    destination.triangles.reserve(mesh.triangles.size());
    for (const auto& [x, y, z] : mesh.positions) destination.vertices.push_back({x, y, z});
    for (const auto& [a, b, c] : mesh.triangles)
        destination.triangles.push_back({std::size_t(a), std::size_t(b), std::size_t(c)});
}

void restoreMesh(AnalysisBundlePlane& plane)
{
    if (!plane.surface.triangles.empty()) return;
    PointCloudRegion region;
    region.id = plane.surface.id;
    region.geometry = QStringLiteral("plane");
    const auto [n, offset] = plane.surface.plane;
    region.parameters = {{"normal", QJsonArray{n.x, n.y, n.z}}, {"offset", offset}};
    PlyCloud cloud;
    cloud.positions.reserve(plane.observations.size());
    for (const auto point : plane.observations)
        cloud.positions.push_back({float(point.x), float(point.y), float(point.z)});
    std::vector<vtkIdType> rows(cloud.positions.size());
    std::iota(rows.begin(), rows.end(), vtkIdType{0});
    copyMesh(plane.surface, meshPointCloudSurface(region, cloud, rows));
}

vtkRenderer* renderer(VTKViewer* viewer)
{
    return viewer->renderWindow()->GetRenderers()->GetFirstRenderer();
}

vtkSmartPointer<vtkActor> actor(vtkPolyData* data, const std::array<double, 3>& color, double lineWidth = 0)
{
    vtkNew<vtkPolyDataMapper> mapper;
    mapper->SetInputData(data);
    auto result = vtkSmartPointer<vtkActor>::New();
    result->SetMapper(mapper);
    result->PickableOff();
    result->GetProperty()->SetColor(color[0], color[1], color[2]);
    if (lineWidth > 0) {
        result->GetProperty()->LightingOff();
        result->GetProperty()->SetLineWidth(float(lineWidth));
        mapper->SetResolveCoincidentTopologyToPolygonOffset();
        mapper->SetRelativeCoincidentTopologyLineOffsetParameters(0, lineWidth > 3 ? -8 : -4);
    }
    return result;
}

vtkSmartPointer<vtkActor> surfaceActor(const reconstruction::FittedPlanarSurface& surface,
                                      const std::array<double, 3>& color)
{
    vtkNew<vtkPoints> points;
    points->SetDataTypeToDouble();
    vtkNew<vtkCellArray> cells;
    for (const auto p : surface.vertices) points->InsertNextPoint(p.x, p.y, p.z);
    for (const auto& [a, b, c] : surface.triangles) {
        const vtkIdType ids[]{vtkIdType(a), vtkIdType(b), vtkIdType(c)};
        cells->InsertNextCell(3, ids);
    }
    vtkNew<vtkPolyData> data;
    data->SetPoints(points);
    data->SetPolys(cells);
    return actor(data, color);
}

void addLine(vtkPoints* points, vtkCellArray* cells, const std::vector<modeling::Vec3>& vertices, bool closed)
{
    std::vector<vtkIdType> ids;
    ids.reserve(vertices.size() + 1);
    for (const auto p : vertices) ids.push_back(points->InsertNextPoint(p.x, p.y, p.z));
    if (closed) ids.push_back(ids.front());
    cells->InsertNextCell(static_cast<vtkIdType>(ids.size()), ids.data());
}

vtkSmartPointer<vtkActor> lineActor(vtkPoints* points, vtkCellArray* cells,
                                  const std::array<double, 3>& color, double width)
{
    vtkNew<vtkPolyData> data;
    data->SetPoints(points);
    data->SetLines(cells);
    return actor(data, color, width);
}

} // namespace

PlanarJunctionPanel::PlanarJunctionPanel(PointCloudDocument* document, VTKViewer* documentViewer, QWidget* parent)
    : QWidget(parent), m_document(document), m_documentViewer(documentViewer)
{
    setObjectName(QStringLiteral("planarJunctionPanel"));
    auto* controls = new QVBoxLayout(this);
    controls->setContentsMargins(4, 6, 4, 4);
    auto* sources = new QHBoxLayout;
    m_openBundle = new QPushButton(tr("打开分析包…"), this);
    m_useDocument = new QPushButton(tr("使用当前点云"), this);
    sources->addWidget(m_openBundle);
    sources->addWidget(m_useDocument);
    controls->addLayout(sources);
    connect(m_openBundle, &QPushButton::clicked, this, [this] {
        const auto path = QFileDialog::getExistingDirectory(this, tr("选择 .pcad-analysis 目录"), m_bundle);
        if (path.isEmpty()) return;
        QString error;
        if (!openBundle(path, error)) m_status->setText(error);
    });
    connect(m_useDocument, &QPushButton::clicked, this, &PlanarJunctionPanel::useDocument);
    m_filter = new QLineEdit(this);
    m_filter->setPlaceholderText(tr("按名称或 ID 筛选平面"));
    m_planes = new QListWidget(this);
    m_planes->setObjectName(QStringLiteral("planarJunctionFaces"));
    m_fit = new QPushButton(tr("拟合所选面片"), this);
    m_fit->setObjectName(QStringLiteral("fitPlanarJunctionsButton"));
    m_inspectBoundary = new QPushButton(tr("查看平面边界"), this);
    m_inspectBoundary->setObjectName(QStringLiteral("inspectPlanarJunctionBoundaryButton"));
    m_inspectPhotos = new QPushButton(tr("在照片中定位面片…"), this);
    m_inspectPhotos->setObjectName(QStringLiteral("inspectFacePhotosButton"));
    auto* fitActions = new QHBoxLayout;
    fitActions->addWidget(m_fit);
    fitActions->addWidget(m_inspectBoundary);
    m_openPreview = new QPushButton(tr("显示交线视图"), this);
    m_openPreview->setObjectName(QStringLiteral("showPlanarJunctionViewportButton"));
    m_fitCamera = new QPushButton(tr("适应视图"), this);
    auto* viewActions = new QHBoxLayout;
    viewActions->addWidget(m_openPreview);
    viewActions->addWidget(m_fitCamera);
    m_visibleFace = new QComboBox(this);
    m_visibleFace->setObjectName(QStringLiteral("planarJunctionVisibleFace"));
    m_boundaries = new QCheckBox(tr("显示边界"), this);
    m_boundaries->setChecked(true);
    m_intersections = new QCheckBox(tr("显示交线"), this);
    m_intersections->setChecked(true);
    m_report = new QPlainTextEdit(this);
    m_report->setObjectName(QStringLiteral("planarJunctionReport"));
    m_report->setReadOnly(true);

    controls->addWidget(m_filter);
    controls->addWidget(m_planes, 2);
    controls->addLayout(fitActions);
    controls->addWidget(m_inspectPhotos);
    controls->addLayout(viewActions);
    controls->addWidget(m_visibleFace);
    controls->addWidget(m_boundaries);
    controls->addWidget(m_intersections);
    controls->addWidget(m_report, 1);
    m_status = new QLabel(this);
    m_status->setWordWrap(true);
    controls->addWidget(m_status);
    connect(m_filter, &QLineEdit::textChanged, this, [this](const QString& value) {
        const auto query = value.trimmed();
        for (int i = 0; i < m_planes->count(); ++i) {
            auto* item = m_planes->item(i);
            item->setHidden(!item->text().contains(query, Qt::CaseInsensitive));
        }
    });
    connect(m_planes, &QListWidget::itemChanged, this, &PlanarJunctionPanel::updateFitAction);
    connect(m_planes, &QListWidget::currentItemChanged, this, &PlanarJunctionPanel::updateFitAction);
    connect(m_fit, &QPushButton::clicked, this, &PlanarJunctionPanel::fitSelected);
    connect(m_inspectPhotos, &QPushButton::clicked, this, &PlanarJunctionPanel::inspectPhotos);
    connect(m_inspectBoundary, &QPushButton::clicked, this, [this] {
        if (const auto* item = m_planes->currentItem(); item && m_bundle.isEmpty())
            emit boundaryInspectionRequested(item->data(Qt::UserRole).toInt());
    });
    connect(m_openPreview, &QPushButton::clicked, this, &PlanarJunctionPanel::showPreview);
    connect(m_fitCamera, &QPushButton::clicked, this, [this] {
        showPreview();
        m_viewer->resetCamera();
    });
    connect(m_visibleFace, &QComboBox::currentIndexChanged, this, [this] {
        updateVisibility();
        if (m_visibleFace->count() > 1) m_viewer->resetCamera();
    });
    connect(m_boundaries, &QCheckBox::toggled, this, &PlanarJunctionPanel::updateVisibility);
    connect(m_intersections, &QCheckBox::toggled, this, &PlanarJunctionPanel::updateVisibility);
    connect(m_document, &PointCloudDocument::documentChanged, this, [this] {
        if (m_bundle.isEmpty() && m_surfaceRevision != m_document->selection().surfaceRevision())
            useDocument();
    });
    connect(m_document, &PointCloudDocument::cloudChanged, this, [this] {
        ++m_photoGeneration;
        if (m_photoWorker) m_photoWorker->requestInterruption();
        if (m_worker) m_worker->requestInterruption();
        m_preparedPhotos.reset();
        m_photoStatus.clear();
        if (m_photoDialog) m_photoDialog->close();
        updatePhotoState();
    });

    useDocument();
}

PlanarJunctionPanel::~PlanarJunctionPanel()
{
    if (m_worker) {
        m_worker->requestInterruption();
        m_worker->wait();
    }
    if (m_photoWorker) {
        m_photoWorker->requestInterruption();
        m_photoWorker->wait();
    }
    delete m_viewer.data();
}

VTKViewer* PlanarJunctionPanel::viewport() const
{
    return m_viewer.data();
}

void PlanarJunctionPanel::showPreview()
{
    if (!m_viewer) {
        m_viewer = new VTKViewer(this, nullptr, false);
        m_viewer->setObjectName(QStringLiteral("planarJunctionViewport"));
        m_viewer->setDatumPlanesVisible(false);
    }
    emit viewportRequested(m_viewer.data());
}

bool PlanarJunctionPanel::openBundle(const QString& directory, QString& error)
{
    if (m_worker) return false;
    try {
        auto planes = listAnalysisBundlePlanes(directory);
        m_bundle = directory;
        listPlanes(planes);
        m_status->setText(tr("分析包：%1").arg(QDir::toNativeSeparators(directory)));
        return true;
    } catch (const std::exception& failure) {
        error = QString::fromUtf8(failure.what());
        return false;
    }
}

void PlanarJunctionPanel::useDocument()
{
    if (m_worker) m_worker->requestInterruption();
    m_bundle.clear();
    const auto& selection = m_document->selection();
    m_surfaceRevision = selection.surfaceRevision();
    std::vector<AnalysisBundlePlaneEntry> entries;
    for (const auto& region : selection.regions()) {
        if (region.geometry == "plane" && regionEvidence(region))
            entries.push_back({region.id, region.name});
    }
    listPlanes(entries);
    m_status->setText(entries.empty() ? tr("请打开分析包，或先在主窗口识别平面。")
                                    : tr("当前点云：%1").arg(m_document->sourcePath()));
}

void PlanarJunctionPanel::listPlanes(const std::vector<AnalysisBundlePlaneEntry>& entries)
{
    const QSignalBlocker blocker(m_planes);
    m_planes->clear();
    m_filter->clear();
    for (const auto& entry : entries) {
        auto* item = new QListWidgetItem(QStringLiteral("%1 (#%2)").arg(entry.name).arg(entry.id), m_planes);
        item->setData(Qt::UserRole, entry.id);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        item->setCheckState(Qt::Unchecked);
    }
    clearFit();
    updateFitAction();
}

QString PlanarJunctionPanel::planeName(int id) const
{
    for (int i = 0; i < m_planes->count(); ++i) {
        const auto* item = m_planes->item(i);
        if (item->data(Qt::UserRole).toInt() == id) return item->text();
    }
    return QString::number(id);
}

void PlanarJunctionPanel::updateFitAction()
{
    m_openBundle->setEnabled(!m_worker);
    m_useDocument->setEnabled(!m_worker);
    int checked = 0;
    for (int i = 0; i < m_planes->count(); ++i)
        checked += m_planes->item(i)->checkState() == Qt::Checked;
    m_fit->setEnabled(!m_worker && checked > 0);
    m_inspectBoundary->setEnabled(m_bundle.isEmpty() && m_planes->currentItem());
    m_inspectPhotos->setEnabled(!m_worker && !m_photoWorker && m_bundle.isEmpty() && m_planes->currentItem());
    updatePhotoState();
    m_openPreview->setEnabled(!m_surfaces.empty());
    m_fitCamera->setEnabled(!m_surfaces.empty());
}

void PlanarJunctionPanel::fitSelected()
{
    if (m_worker) return;
    std::vector<int> ids;
    for (int i = 0; i < m_planes->count(); ++i) {
        const auto* item = m_planes->item(i);
        if (item->checkState() == Qt::Checked) ids.push_back(item->data(Qt::UserRole).toInt());
    }
    if (ids.empty()) return;
    const auto bundle = m_bundle;
    const auto revision = m_surfaceRevision;
    std::vector<AnalysisBundlePlane> inputs;
    if (bundle.isEmpty()) {
        const auto& selection = m_document->selection();
        for (const auto id : ids) {
            const auto* region = selection.region(id);
            const auto evidence = region ? regionEvidence(*region) : std::nullopt;
            const auto* plane = evidence ? std::get_if<reconstruction::PlaneEvidence>(&*evidence) : nullptr;
            if (!plane) {
                m_status->setText(tr("平面已更改，请重新选择。"));
                return;
            }
            auto& input = inputs.emplace_back();
            input.surface.id = id;
            input.surface.plane = plane->plane;
            input.surface.residual = region->residual;
            if (const auto* mesh = m_documentViewer->pointCloudSurfaceMesh(id)) copyMesh(input.surface, *mesh);
            if (input.surface.triangles.empty()) {
                const auto& positions = selection.sourceCloud().positions;
                for (const auto row : selection.regionPoints(id)) {
                    const auto& [x, y, z] = positions[std::size_t(row)];
                    input.observations.push_back({x, y, z});
                }
            }
        }
    }

    showPreview();
    struct Result {
        reconstruction::PlanarSurfaceJunctionResult geometry;
        QString error;
    };
    const auto result = std::make_shared<Result>();
    m_worker = QThread::create([bundle, ids = std::move(ids), inputs = std::move(inputs), result]() mutable {
        const auto cancelled = [] { return QThread::currentThread()->isInterruptionRequested(); };
        try {
            if (!bundle.isEmpty()) inputs = loadAnalysisBundlePlanes(bundle, ids);
            std::vector<PlanarSurfaceInput> ready;
            for (auto& input : inputs) {
                if (cancelled()) return;
                restoreMesh(input);
                if (input.surface.triangles.empty()) {
                    result->error = tr("平面 #%1 缺少可拟合的有限网格。").arg(input.surface.id);
                    return;
                }
                ready.push_back(std::move(input.surface));
            }
            result->geometry = reconstruction::fitPlanarSurfaceJunctions(std::move(ready), cancelled);
        } catch (const std::exception& failure) {
            result->error = QString::fromUtf8(failure.what());
        }
    });
    m_worker->setParent(this);
    connect(m_worker, &QThread::finished, this, [this, result, bundle, revision] {
        std::exchange(m_worker, nullptr)->deleteLater();
        updateFitAction();
        if (bundle.isEmpty() && revision != m_surfaceRevision) return;
        if (!result->error.isEmpty()) m_status->setText(result->error);
        else showFit(result->geometry);
    });
    updateFitAction();
    m_status->setText(tr("正在拟合面片与交线…"));
    m_worker->start();
}

void PlanarJunctionPanel::inspectPhotos()
{
    const auto* item = m_planes->currentItem();
    if (m_worker || m_photoWorker || !item || !m_bundle.isEmpty()) return;
    const int id = item->data(Qt::UserRole).toInt();
    if (m_preparedPhotos) {
        inspectPreparedPhotos(id);
        return;
    }
    const auto revision = m_surfaceRevision;
    const auto manifest = QFileDialog::getOpenFileName(this, tr("选择照片标定文件"),
        m_photoManifest.isEmpty() ? QFileInfo(m_document->sourcePath()).absolutePath() : m_photoManifest,
        tr("照片标定和采集清单 (*.json)"));
    if (manifest.isEmpty() || revision != m_surfaceRevision || !m_bundle.isEmpty()) return;
    inspectPhotoViews(id, manifest, {});
}

void PlanarJunctionPanel::updatePhotoState()
{
    const bool busy = m_photoWorker || m_worker;
    emit photoStateChanged(busy, m_preparedPhotos && !busy, m_photoStatus);
}

void PlanarJunctionPanel::preparePhotos()
{
    if (m_photoWorker || m_worker || m_document->selection().regions().empty()) return;
    const auto generation = m_photoGeneration;
    const auto directory = QFileDialog::getExistingDirectory(this, tr("选择标定照片文件夹"),
        m_photoDirectory.isEmpty() ? QFileInfo(m_document->sourcePath()).absolutePath() : m_photoDirectory);
    if (directory.isEmpty() || generation != m_photoGeneration || m_photoWorker || m_worker) return;
    m_photoDirectory = directory;

    struct Result {
        std::shared_ptr<const multiview::PreparedPhotoEdges> prepared;
        QString error;
    };
    const auto result = std::make_shared<Result>();
    const auto unit = m_document->sourceUnit();
    const auto root = ProjectPaths::projectRoot();
    QStringList pythonArguments;
    const auto python = ProjectPaths::pythonInterpreter(pythonArguments);
    m_photoWorker = QThread::create([directory, unit, python, pythonArguments, root, result] {
        const auto cancelled = [] { return QThread::currentThread()->isInterruptionRequested(); };
        try {
            result->prepared = multiview::preparePhotoEdges(directory, unit, python, pythonArguments, root, cancelled);
        } catch (const std::exception& failure) {
            if (!cancelled()) result->error = QString::fromUtf8(failure.what());
        }
    });
    m_photoWorker->setParent(this);
    connect(m_photoWorker, &QThread::finished, this, [this, result, generation] {
        std::exchange(m_photoWorker, nullptr)->deleteLater();
        if (generation == m_photoGeneration) {
            if (result->prepared) {
                if (m_photoDialog) m_photoDialog->close();
                m_preparedPhotos = result->prepared;
                m_photoStatus = tr("已检测 %1 张照片。切到「集合」，右击面片查看轮廓。").arg(m_preparedPhotos->photos.size());
            } else {
                m_photoStatus = result->error;
                if (m_preparedPhotos) m_photoStatus += tr("\n仍可查看上一次成功检测的照片。");
            }
        }
        updateFitAction();
    });
    m_photoStatus = tr("正在检测照片轮廓…");
    updateFitAction();
    m_photoWorker->start();
}

void PlanarJunctionPanel::inspectPreparedPhotos(int id)
{
    if (m_preparedPhotos && !m_photoWorker && !m_worker) inspectPhotoViews(id, {}, m_preparedPhotos);
}

void PlanarJunctionPanel::inspectPhotoViews(int id, const QString& manifest,
                                           std::shared_ptr<const multiview::PreparedPhotoEdges> prepared)
{
    const auto& selection = m_document->selection();
    const auto revision = selection.surfaceRevision();
    const auto generation = m_photoGeneration;
    const auto* region = selection.region(id);
    const auto evidence = region ? regionEvidence(*region) : std::nullopt;
    const auto* plane = evidence ? std::get_if<reconstruction::PlaneEvidence>(&*evidence) : nullptr;
    if (!region || region->fitStale || !evidence || (!prepared && !plane)) return;
    const auto name = region->name;

    AnalysisBundlePlane target;
    target.surface.id = id;
    if (plane) target.surface.plane = plane->plane;
    target.surface.residual = region->residual;
    if (const auto* mesh = m_documentViewer->pointCloudSurfaceMesh(id)) copyMesh(target.surface, *mesh);
    const auto& positions = selection.sourceCloud().positions;
    if (plane && target.surface.triangles.empty()) {
        for (const auto row : selection.regionPoints(id)) {
            const auto& p = positions[std::size_t(row)];
            target.observations.push_back({p[0], p[1], p[2]});
        }
    }

    multiview::VisibilityScene scene;
    scene.normal = plane ? plane->plane.normal : modeling::Vec3{};
    scene.residual = std::max(0., region->residual);
    scene.sampleSpacing = region->supportValidation.value("reference_spacing").toDouble();
    for (const auto& candidate : selection.regions()) {
        if (candidate.id == id || candidate.fitStale) continue;
        const auto* mesh = m_documentViewer->pointCloudSurfaceMesh(candidate.id);
        if (!mesh || mesh->triangles.empty()) continue;
        PlanarSurfaceInput copied;
        copyMesh(copied, *mesh);
        scene.otherSurfaces.push_back({std::move(copied.vertices), std::move(copied.triangles)});
    }
    scene.otherPoints.reserve(positions.size());
    for (std::size_t row = 0; row < positions.size(); ++row) {
        if (!selection.deleted()[row] && selection.memberships()[row] != id)
            scene.otherPoints.push_back(positions[row]);
    }

    struct Result {
        std::vector<multiview::FacePhotoView> views;
        QString error;
    };
    const auto result = std::make_shared<Result>();
    const auto unit = m_document->sourceUnit();
    m_worker = QThread::create([manifest, unit, planar = plane != nullptr, prepared,
                                target = std::move(target), scene = std::move(scene), result]() mutable {
        const auto cancelled = [] { return QThread::currentThread()->isInterruptionRequested(); };
        try {
            std::vector<multiview::CalibratedPhoto> photos;
            if (prepared) {
                photos.reserve(prepared->photos.size());
                for (const auto& item : prepared->photos) photos.push_back(item.photo);
            } else {
                photos = multiview::loadCalibratedPhotos(manifest, unit);
            }
            if (cancelled()) return;
            if (planar) restoreMesh(target);
            if (target.surface.triangles.empty()) {
                result->error = tr("所选面片缺少受点云支持的有限网格。");
                return;
            }
            if (planar) {
                std::vector<PlanarSurfaceInput> input;
                input.push_back(std::move(target.surface));
                auto fitted = reconstruction::fitPlanarSurfaceJunctions(std::move(input), cancelled);
                if (cancelled() || fitted.surfaces.empty()) return;
                auto& face = fitted.surfaces.front();
                scene.target = {std::move(face.vertices), std::move(face.triangles)};
                for (auto& boundary : face.boundaries) scene.boundaries.push_back(std::move(boundary.vertices));
            } else {
                scene.target = {std::move(target.surface.vertices), std::move(target.surface.triangles)};
            }
            result->views = multiview::projectFaceToPhotos(scene, photos, cancelled);
            if (!prepared || cancelled()) return;
            using multiview::Visibility;
            auto& views = result->views;
            const auto absent = std::remove_if(views.begin(), views.end(), [](const auto& view) {
                return !view.sampleCounts[std::size_t(Visibility::Visible)] &&
                       std::none_of(view.edges.begin(), view.edges.end(), [](const auto& run) {
                           return run.state == Visibility::Visible;
                       });
            });
            views.erase(absent, views.end());
            for (auto& view : views) {
                if (cancelled()) return;
                const auto item = std::find_if(prepared->photos.begin(), prepared->photos.end(), [&](const auto& photo) {
                    return photo.photo.path == view.photo.path && photo.photo.id == view.photo.id;
                });
                if (item == prepared->photos.end()) throw std::runtime_error("Missing prepared image evidence");
                multiview::matchDetectedPhotoEdges(view, multiview::loadPreparedPhotoEdges(*item), cancelled);
            }
        } catch (const std::exception& failure) {
            if (!cancelled()) result->error = QString::fromUtf8(failure.what());
        }
    });
    m_worker->setParent(this);
    connect(m_worker, &QThread::finished, this, [this, result, revision, generation, manifest, name, ready = bool(prepared)] {
        std::exchange(m_worker, nullptr)->deleteLater();
        const bool sameCloud = generation == m_photoGeneration;
        const bool sameSurfaces = revision == m_document->selection().surfaceRevision();
        if (sameCloud && !sameSurfaces && ready && m_preparedPhotos)
            m_photoStatus = tr("已检测 %1 张照片。切到「集合」，右击面片查看轮廓。").arg(m_preparedPhotos->photos.size());
        updateFitAction();
        if (!sameCloud || !sameSurfaces || (!ready && !m_bundle.isEmpty())) return;
        if (!result->error.isEmpty()) {
            m_status->setText(result->error);
            if (ready) {
                m_photoStatus = result->error;
                updatePhotoState();
            }
            return;
        }
        if (ready) {
            m_photoStatus = result->views.empty() ? tr("这组照片里未找到该面片的可见区域。")
                : tr("该面片在 %1 张照片中可见。").arg(result->views.size());
            updatePhotoState();
        }
        if (result->views.empty()) return;
        if (m_photoDialog) m_photoDialog->close();
        if (!manifest.isEmpty()) m_photoManifest = manifest;
        m_status->setText(tr("已检查 %1 张标定照片。").arg(result->views.size()));
        m_photoDialog = new FacePhotoDialog(name, std::move(result->views), this);
        m_photoDialog->show();
    });
    if (prepared) m_photoStatus = tr("正在匹配面片与照片中的检测轮廓…");
    updateFitAction();
    m_status->setText(tr("正在计算面片在照片中的投影与遮挡…"));
    m_worker->start();
}

void PlanarJunctionPanel::clearFit()
{
    if (m_photoDialog) m_photoDialog->close();
    if (m_viewer) {
        auto* scene = renderer(m_viewer);
        for (const auto& face : m_surfaces) {
            scene->RemoveActor(face.surface);
            scene->RemoveActor(face.boundary);
        }
        for (const auto& seam : m_seams) scene->RemoveActor(seam.actor);
        m_viewer->requestRender();
    }
    m_surfaces.clear();
    m_seams.clear();
    const QSignalBlocker blocker(m_visibleFace);
    m_visibleFace->clear();
    m_visibleFace->addItem(tr("全部面片"), 0);
    m_visibleFace->setEnabled(false);
    m_report->clear();
}

void PlanarJunctionPanel::showFit(const reconstruction::PlanarSurfaceJunctionResult& result)
{
    clearFit();
    auto* scene = renderer(m_viewer);
    QStringList report;
    for (const auto& face : result.surfaces) {
        const auto rgb = PointCloudActor::regionColor(face.id);
        const std::array<double, 3> color{rgb[0] / 255., rgb[1] / 255., rgb[2] / 255.};
        auto fill = surfaceActor(face, color);

        vtkNew<vtkPoints> points;
        points->SetDataTypeToDouble();
        vtkNew<vtkCellArray> lines;
        for (const auto& boundary : face.boundaries) addLine(points, lines, boundary.vertices, true);
        auto outline = lineActor(points, lines, {.82, .93, 1.}, 1.8);
        scene->AddActor(fill);
        scene->AddActor(outline);
        m_surfaces.push_back({face.id, std::move(fill), std::move(outline)});
        m_visibleFace->addItem(planeName(face.id), face.id);
        report.push_back(tr("%1：%2").arg(planeName(face.id), face.boundaryAdjusted
            ? tr("边界已贴合交线") : tr("保留观测边界")));
    }

    std::size_t count = 0;
    for (const auto& junction : result.junctions) {
        QString summary;
        using Kind = reconstruction::PlanarJunctionKind;
        if (junction.kind == Kind::NearlyParallel) {
            summary = tr("平行或接近平行");
        } else if (junction.segments.empty()) {
            summary = tr("有限面域无交线");
        } else {
            vtkNew<vtkPoints> points;
            points->SetDataTypeToDouble();
            vtkNew<vtkCellArray> lines;
            for (const auto& [a, b] : junction.segments) addLine(points, lines, {a, b}, false);
            auto seam = lineActor(points, lines, {1., .63, .07}, 3.6);
            scene->AddActor(seam);
            m_seams.push_back({junction.first, junction.second, std::move(seam)});
            count += junction.segments.size();
            summary = tr("%1 段交线").arg(junction.segments.size());
        }
        report.push_back(tr("%1 × %2：%3").arg(planeName(junction.first), planeName(junction.second), summary));
    }
    m_report->setPlainText(report.join(QLatin1Char('\n')));
    m_visibleFace->setEnabled(!m_surfaces.empty());
    updateFitAction();
    updateVisibility();
    m_viewer->resetCamera();
    m_status->setText(tr("已拟合 %1 个面片，找到 %2 段交线。").arg(m_surfaces.size()).arg(count));
}

void PlanarJunctionPanel::updateVisibility()
{
    const int selected = m_visibleFace->currentData().toInt();
    for (const auto& face : m_surfaces) {
        const bool visible = !selected || face.id == selected;
        face.surface->SetVisibility(visible);
        face.boundary->SetVisibility(visible && m_boundaries->isChecked());
    }
    for (const auto& seam : m_seams)
        seam.actor->SetVisibility(m_intersections->isChecked() &&
            (!selected || seam.first == selected || seam.second == selected));
    if (m_viewer) m_viewer->requestRender();
}
