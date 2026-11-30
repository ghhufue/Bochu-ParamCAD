#include "app/CaptureWorkspaceController.h"
#include "app/CapturePlan.h"
#include "app/CaptureSettings.h"
#include "app/ProjectPaths.h"
#include "ui/panels/CameraPanel.h"
#include "ui/panels/CapturePanel.h"
#include "ui/panels/PropertyPanel.h"
#include "ui/panels/RenderPanel.h"
#include "ui/panels/ReconstructPanel.h"
#include "capture/CaptureSessionController.h"
#include "capture/VtkProjectionBackend.h"
#include "capture/MitsubaBackend.h"
#include "capture/QualityEvaluation.h"
#include "capture/ScanPlanner.h"
#include "io/StepModelLoader.h"
#include "ui/viewport/VTKViewer.h"

#include <QAction>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFutureWatcher>
#include <QMessageBox>
#include <QPromise>
#include <QThreadPool>
#include <algorithm>
#include <exception>
#include <cmath>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <utility>

namespace {

capture::MitsubaBackend* mitsubaBackend(const capture::ScanOptions& options)
{
    QStringList prefix;
    const auto python = ProjectPaths::pythonInterpreter(prefix);
    const auto worker = QDir(ProjectPaths::projectRoot()).filePath("core/reconstruction/render_structured_light.py");
    return new capture::MitsubaBackend(python, prefix, worker,
        options.samplesPerPixel, options.maxPathDepth, options.randomSeed);
}

std::vector<OrbitRing> captureRings()
{
    try {
        return loadCaptureSettings().orbitRings();
    } catch (const std::exception&) {
        return sphericalCaptureRings();
    }
}

capture::Matrix4 capturePose(const CameraParameters& camera)
{
    return capture::lookAt({camera.position[0],camera.position[1],camera.position[2]},
        {camera.target[0],camera.target[1],camera.target[2]}, {camera.up[0],camera.up[1],camera.up[2]});
}

capture::Device photoDevice(QSize size, double fieldOfView, bool parallel = false)
{
    capture::Device device;
    device.width = size.width();
    device.height = size.height();
    const double focal = parallel ? size.height() / 2.
        : size.height() / (2 * std::tan(fieldOfView * std::acos(-1.) / 360.));
    device.K = {focal, 0, size.width() / 2., 0, focal, size.height() / 2., 0, 0, 1};
    return device;
}

QString coverageChanged()
{
    return workspaceTr("拍摄条件已变更，请重新计算覆盖。");
}

}

CaptureWorkspaceController::CaptureWorkspaceController(
    CaptureController* captureController, const CaptureWorkspaceUi& ui,
    QWidget* dialogParent, QObject* parent)
    : WorkspaceController(dialogParent, parent), m_captureController(captureController), m_ui(ui)
{
    auto* panel = m_ui.propertyPanel->capturePanel();
    panel->setBaseDirectory(m_captureController->baseDirectory());
    panel->setDefaultDistance(m_captureController->currentDistance());
    m_structured=new capture::CaptureSessionController(new capture::VtkProjectionBackend,this);
    connect(m_structured, &capture::CaptureSessionController::completed, this, [this](const QString& directory) {
        if (!m_renderedPhotos) emit structuredCaptureCompleted(directory);
    });
    connect(m_structured, &capture::CaptureSessionController::failed, this, [this](const QString& error) {
        if (!m_renderedPhotos) emit structuredCaptureFailed(error);
    });
    connect(m_structured, &capture::CaptureSessionController::cancelled, this, [this](const QString& directory) {
        if (!m_renderedPhotos) emit structuredCaptureCancelled(directory);
    });
}

CaptureWorkspaceController::~CaptureWorkspaceController()
{
    if (m_coverage && m_coverage->pending) m_coverage->pending->cancel();
}

void CaptureWorkspaceController::connectUi()
{
    CapturePanel* capturePanel = m_ui.propertyPanel->capturePanel();
    auto* renderPanel = m_ui.propertyPanel->renderPanel();
    capturePanel->setOutputSize({renderPanel->outputWidth(), renderPanel->outputHeight()});
    connect(renderPanel, &RenderPanel::outputSizeChanged, capturePanel, &CapturePanel::setOutputSize);
    connect(capturePanel, &CapturePanel::outputSizeChanged, renderPanel, &RenderPanel::setOutputSize);
    connect(capturePanel, &CapturePanel::stepSourceRequested, this, &CaptureWorkspaceController::chooseStepSource);
    connect(capturePanel, &CapturePanel::mainSourceRequested, this, &CaptureWorkspaceController::useMainSource);
    connect(capturePanel, &CapturePanel::coverageRequested, this, &CaptureWorkspaceController::previewCoverage);
    connect(capturePanel, &CapturePanel::coverageCleared, this, [this] { clearCoverage(); });
    connect(capturePanel, &CapturePanel::coverageInputsChanged, this, [this] {
        if (m_coverage) clearCoverage(coverageChanged());
    });
    watchCoverageViewport(m_ui.viewer);
    connect(capturePanel,&CapturePanel::structuredScanRequested,this,[this](bool multiple){startStructuredScan(multiple);});
    connect(capturePanel,&CapturePanel::structuredCancelRequested,m_structured,&capture::CaptureSessionController::cancel);
    connect(m_structured,&capture::CaptureSessionController::progress,this,[this,capturePanel](int done,int total) {
        capturePanel->setStatusText((m_renderedPhotos ? workspaceTr("真实渲染拍摄：%1/%2 张")
            : workspaceTr("结构光拍摄：%1/%2 帧")).arg(done).arg(total));
    });
    const auto release=[this,capturePanel] {capturePanel->setStructuredBusy(false);emit captureBusyChanged(false);};
    connect(m_structured,&capture::CaptureSessionController::completed,this,[this,capturePanel,release](const QString& directory) {
        if (m_renderedPhotos) {
            auto batch = std::move(*m_renderedPhotos);
            m_renderedPhotos.reset();
            const bool saved = m_captureController->registerRenderedPhotos(directory, std::move(batch.shots), batch.rings, batch.size);
            release();
            if (!saved) {
                const auto error = m_captureController->lastError();
                capturePanel->setStatusText(error);
                emit logError(error);
                return;
            }
            const auto message = workspaceTr("真实渲染拍摄完成：%1").arg(directory);
            capturePanel->setStatusText(message);
            emit logInfo(message);
            emit statusMessage(message, 5000);
            return;
        }
        release();capturePanel->setStatusText(workspaceTr("结构光拍摄完成：%1").arg(directory));
        m_ui.propertyPanel->reconstructPanel()->setImageDirectory(directory);
        emit logInfo(workspaceTr("Structured-light capture completed: %1").arg(directory));
        emit statusMessage(workspaceTr("拍摄完成，可在图像重建页生成点云"),5000);
    });
    connect(m_structured,&capture::CaptureSessionController::failed,this,[this,capturePanel,release](const QString& error) {
        m_renderedPhotos.reset();
        release();capturePanel->setStatusText(error);emit logError(error);
    });
    connect(m_structured,&capture::CaptureSessionController::cancelled,this,[this,capturePanel,release](const QString&) {
        const auto text = m_renderedPhotos ? workspaceTr("真实渲染拍摄已取消") : workspaceTr("结构光拍摄已取消");
        m_renderedPhotos.reset();
        release();capturePanel->setStatusText(text);
    });
    connect(m_ui.captureToolAction, &QAction::triggered, this, [this] {
        if (m_stepViewer) emit stepViewportRequested(m_stepViewer);
        m_ui.propertyPanel->showCapturePanel(true);
    });
    connect(capturePanel, &CapturePanel::baseDirectoryChanged,
            m_captureController, &CaptureController::setBaseDirectory);
    connect(capturePanel, &CapturePanel::capturePhotoRequested,
            this, &CaptureWorkspaceController::capturePhoto);
    connect(capturePanel, &CapturePanel::captureOrbitRequested,
            this, &CaptureWorkspaceController::captureOrbit);

    connect(m_captureController, &CaptureController::shotsChanged, this, [this, capturePanel]() {
        capturePanel->setShots(m_captureController->shots());
    });
    connect(m_captureController, &CaptureController::progressChanged,
            this, [this, capturePanel](const QString& message) {
                capturePanel->setStatusText(message);
                emit statusMessage(message, 4000);
            });
    connect(m_captureController, &CaptureController::batchStateChanged,
            this, [this, capturePanel](bool running) {
                capturePanel->setBusy(running);
                emit captureBusyChanged(running);
                // The orbit sweep drives the camera directly, so the panel must
                // stop echoing it back while the batch owns the pose.
                m_ui.propertyPanel->cameraPanel()->setFeedbackSuppressed(running);
                if (running) {
                    capturePanel->setStatusText(workspaceTr("正在环绕拍摄…"));
                } else {
                    // The pose was restored while feedback was still suppressed,
                    // so re-read the live camera instead of trusting the stale
                    // readout to happen to match.
                    auto* viewer = m_stepViewer ? m_stepViewer.data() : m_ui.viewer;
                    m_ui.propertyPanel->cameraPanel()->setParameters(viewer->cameraParameters());
                }
            });
    connect(m_captureController, &CaptureController::captureFailed,
            this, [this](const QString& message) {
                emit logError(message);
                QMessageBox::warning(m_dialogParent, workspaceTr("拍摄"), message);
            });
}

bool CaptureWorkspaceController::structuredScanRunning() const {return m_structured->isRunning();}
void CaptureWorkspaceController::cancelStructuredScan() {m_structured->cancel();}

bool CaptureWorkspaceController::startStructuredScan(bool multipleStations,const QString& outputDirectory)
{
    auto* panel=m_ui.propertyPanel->capturePanel();
    if(m_structured->isRunning())return false;
    clearCoverage();
    auto* viewer = showCaptureViewport();
    try {
        const auto camera=viewer->cameraParameters();
        if(camera.parallelProjection)throw std::invalid_argument("Structured-light capture requires a perspective camera");
        auto options=panel->structuredOptions();options.fieldOfViewDegrees=camera.fieldOfView;
        // The material is a property of the model, not of this capture, so the
        // scan uses exactly the values the viewport preview is showing.
        const auto material = m_stepViewer ? ObjectPresentation{} : m_ui.propertyPanel->presentation();
        options.material.metallic=material.metallic;
        options.material.roughness=material.roughness;
        if(options.renderBackend=="mitsuba") {
            m_structured->setBackend(mitsubaBackend(options));
        } else if(options.renderBackend=="vtk")m_structured->setBackend(new capture::VtkProjectionBackend);
        else throw std::invalid_argument("Unknown capture rendering backend");
        QString directory=outputDirectory;
        if(directory.isEmpty()) {
            const QString base=m_captureController->baseDirectory();
            const QString stamp=QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
            directory=QDir(base).filePath(stamp);
            for(int i=2;QFileInfo::exists(directory);++i)directory=QDir(base).filePath(stamp+"-"+QString::number(i));
        }
        const auto pose=capturePose(camera);
        if(!multipleStations)options.distance=std::hypot(camera.position[0]-camera.target[0],
            camera.position[1]-camera.target[1],camera.position[2]-camera.target[2]);
        auto job=capture::planScan(viewer->captureGeometry(),options,directory,multipleStations?nullptr:&pose);
        panel->setStructuredBusy(true);emit captureBusyChanged(true);
        if(!m_structured->start(std::move(job))) {
            panel->setStructuredBusy(false);emit captureBusyChanged(false);
            throw std::runtime_error(m_structured->lastError().toStdString());
        }
        return true;
    } catch(const std::exception& e) {
        const QString error=QString::fromUtf8(e.what());panel->setStatusText(error);emit logError(error);return false;
    }
}

void CaptureWorkspaceController::previewCoverage()
{
    if (m_structured->isRunning()) return;
    clearCoverage();
    auto* panel = m_ui.propertyPanel->capturePanel();
    auto* viewer = showCaptureViewport();
    auto geometry = viewer->objectVisible() ? viewer->captureGeometry() : capture::Geometry{};
    if (geometry.triangles.empty()) {
        panel->resetCoverage(workspaceTr("请选择有可渲染曲面的 STEP 模型。"));
        return;
    }

    const auto camera = viewer->cameraParameters();
    const bool structured = panel->mode() == CapturePanel::Mode::StructuredLight;
    if (structured && camera.parallelProjection) {
        panel->resetCoverage(workspaceTr("结构光拍摄需要透视相机。"));
        return;
    }
    auto options = panel->structuredOptions();
    options.fieldOfViewDegrees = camera.fieldOfView;
    const bool viewportPhotos = !structured && options.renderBackend == "vtk";
    const bool parallel = viewportPhotos && !m_stepViewer && camera.parallelProjection;
    const double halfHeight = parallel ? viewer->parallelScale() : 0.0;
    std::vector<capture::CoverageStation> stations;
    if (!structured) {
        const auto* render = m_ui.propertyPanel->renderPanel();
        const QSize size = viewportPhotos ? viewer->captureSourceSize()
                                          : QSize(render->outputWidth(), render->outputHeight());
        if (size.isEmpty()) {
            panel->resetCoverage(workspaceTr("拍摄视口的尺寸无效。"));
            return;
        }
        const auto device = photoDevice(size, camera.fieldOfView, parallel);
        for (const auto& view : orbitCaptureViews(captureRings(), panel->distance(), camera, !m_stepViewer))
            stations.push_back({{device, capturePose(view.camera), halfHeight,
                                 viewportPhotos ? 0. : .001, viewportPhotos ? 0. : 1e9}, std::nullopt});
    }

    auto promise = std::make_shared<QPromise<capture::ViewCoverage>>();
    auto* watcher = new QFutureWatcher<capture::ViewCoverage>(this);
    m_coverage = CoveragePreview{viewer, watcher, camera, halfHeight, viewportPhotos,
                                structured || (viewportPhotos && !m_stepViewer),
                                !structured && m_stepViewer};
    panel->setCoveragePending();
    connect(watcher, &QFutureWatcherBase::finished, this, [this, watcher, panel] {
        watcher->deleteLater();
        if (!m_coverage || m_coverage->pending != watcher) return;
        auto viewer = m_coverage->viewer;
        m_coverage->pending = nullptr;
        try {
            const auto result = watcher->future().takeResult();
            if (!viewer || result.patches.empty()) {
                clearCoverage(workspaceTr("没有可用于覆盖预览的表面。"));
                return;
            }
            viewer->setCaptureCoverage(result);
            if (m_coverage) panel->setCoverageResult(result.uncoveredFraction, result.stationCount);
        } catch (const std::exception& error) {
            clearCoverage(workspaceTr("覆盖计算失败。"));
            emit logError(QString::fromUtf8(error.what()));
        } catch (...) {
            clearCoverage(workspaceTr("覆盖计算失败。"));
        }
    });
    promise->start();
    watcher->setFuture(promise->future());
    QThreadPool::globalInstance()->start([promise, geometry = std::move(geometry), options,
                                          structured, stations = std::move(stations)]() mutable {
        try {
            const auto cancelled = [&] { return promise->isCanceled(); };
            if (!cancelled()) {
                if (structured) {
                    auto job = capture::planScan(std::move(geometry), options, QStringLiteral("coverage"));
                    stations = capture::scanCoverageStations(job, options.renderBackend == "vtk");
                    geometry = std::move(job.geometry);
                }
                promise->addResult(capture::estimateViewCoverage(geometry, stations, cancelled));
            }
        } catch (...) {
            promise->setException(std::current_exception());
        }
        promise->finish();
    });
}

void CaptureWorkspaceController::clearCoverage(const QString& message)
{
    auto previous = std::exchange(m_coverage, std::nullopt);
    if (previous) {
        if (previous->pending) previous->pending->cancel();
        if (previous->viewer) previous->viewer->clearCaptureCoverage();
    }
    m_ui.propertyPanel->capturePanel()->resetCoverage(message);
}

void CaptureWorkspaceController::watchCoverageViewport(VTKViewer* viewer)
{
    const auto invalidate = [this, viewer] {
        if (m_coverage && m_coverage->viewer == viewer) clearCoverage(coverageChanged());
    };
    connect(viewer, &VTKViewer::bodyShapeChanged, this, invalidate);
    connect(viewer, &VTKViewer::objectTransformChanged, this, invalidate);
    connect(viewer, &VTKViewer::objectVisibilityChanged, this, invalidate);
    connect(viewer, &VTKViewer::captureViewportResized, this, [this, viewer, invalidate] {
        if (m_coverage && m_coverage->viewer == viewer && m_coverage->usesViewportSize) invalidate();
    });
    connect(viewer, &VTKViewer::cameraChanged, this, [this, viewer, invalidate](const CameraParameters& camera) {
        if (!m_coverage || m_coverage->viewer != viewer) return;
        const auto& preview = *m_coverage;
        if (std::abs(preview.camera.fieldOfView - camera.fieldOfView) > 1e-8 ||
            (preview.usesProjection && preview.camera.parallelProjection != camera.parallelProjection) ||
            (preview.parallelHalfHeight > 0 && std::abs(preview.parallelHalfHeight - viewer->parallelScale()) > 1e-8) ||
            (preview.usesCameraTarget && !std::equal(std::begin(camera.target), std::end(camera.target),
                std::begin(preview.camera.target), [](double a, double b) { return std::abs(a - b) < 1e-8; })))
            invalidate();
    });
}

void CaptureWorkspaceController::captureImage()
{
    emit documentViewportRequested();
    // A single-frame capture is named after the moment it was taken and offered
    // inside the project's outputs folder; a relative default would resolve
    // against the process working directory and could land outside the project.
    // The folder is created up front because the save dialog cannot start in a
    // directory that does not exist yet.
    const QString screenshotsRoot = ProjectPaths::screenshotsRoot();
    QDir().mkpath(screenshotsRoot);
    const QString defaultPath = QDir(screenshotsRoot).filePath(
        QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"))
        + QStringLiteral(".png"));

    QString filePath = QFileDialog::getSaveFileName(m_dialogParent, workspaceTr("拍摄图像"), defaultPath, workspaceTr("PNG 图像 (*.png)"));
    if (filePath.isEmpty()) {
        return;
    }
    if (!filePath.endsWith(QStringLiteral(".png"), Qt::CaseInsensitive)) {
        filePath += QStringLiteral(".png");
    }

    RenderPanel* renderPanel = m_ui.propertyPanel->renderPanel();
    if (m_ui.viewer->captureImage(filePath, renderPanel->outputWidth(), renderPanel->outputHeight())) {
        emit logInfo(workspaceTr("Image captured: %1").arg(QFileInfo(filePath).fileName()));
        emit statusMessage(workspaceTr("图像已保存到 %1").arg(filePath), 5000);
    } else {
        emit logError(workspaceTr("Failed to capture image: %1").arg(filePath));
        QMessageBox::warning(m_dialogParent, workspaceTr("拍摄图像"), workspaceTr("图像无法保存。"));
    }
}

void CaptureWorkspaceController::captureViewport(VTKViewer* viewer)
{
    const QString screenshotsRoot = ProjectPaths::screenshotsRoot();
    if (!QDir().mkpath(screenshotsRoot)) {
        const QString message = workspaceTr("无法创建截图目录：%1").arg(screenshotsRoot);
        emit logError(message);
        QMessageBox::warning(m_dialogParent, workspaceTr("视图截图"), message);
        return;
    }

    // A timestamped name keeps every press; the suffix avoids overwriting two
    // captures taken within the same second.
    const QString stamp = QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"));
    QString filePath = QDir(screenshotsRoot).filePath(stamp + QStringLiteral(".png"));
    for (int suffix = 1; QFileInfo::exists(filePath); ++suffix) {
        filePath = QDir(screenshotsRoot).filePath(
            QStringLiteral("%1_%2.png").arg(stamp).arg(suffix));
    }

    if (viewer->captureViewport(filePath)) {
        emit logInfo(workspaceTr("Viewport screenshot saved: %1").arg(filePath));
        emit statusMessage(workspaceTr("截图已保存到 %1").arg(filePath), 5000);
    } else {
        const QString message = workspaceTr("视图截图保存失败：%1").arg(filePath);
        emit logError(message);
        QMessageBox::warning(m_dialogParent, workspaceTr("视图截图"), message);
    }
}

void CaptureWorkspaceController::capturePhoto()
{
    if (m_structured->isRunning()) return;
    clearCoverage();
    auto* viewer = showCaptureViewport();
    if (m_ui.propertyPanel->capturePanel()->structuredOptions().renderBackend == "mitsuba") {
        startRenderedPhotos(viewer, {}, 0.);
        return;
    }
    const RenderPanel* renderPanel = m_ui.propertyPanel->renderPanel();
    if (m_captureController->captureSingle(renderPanel->outputWidth(),
                                           renderPanel->outputHeight(), m_stepViewer)) {
        const CaptureShot& shot = m_captureController->shots().back();
        emit logInfo(workspaceTr("Photo captured: %1/%2").arg(shot.groupName, shot.imageName));
    }
}

void CaptureWorkspaceController::captureOrbit(double distance)
{
    if (m_structured->isRunning()) return;
    clearCoverage();
    auto* viewer = showCaptureViewport();
    const auto rings = captureRings();
    if (m_ui.propertyPanel->capturePanel()->structuredOptions().renderBackend == "mitsuba") {
        startRenderedPhotos(viewer, rings, distance);
        return;
    }

    const RenderPanel* renderPanel = m_ui.propertyPanel->renderPanel();
    const std::size_t before = m_captureController->shots().size();
    if (m_captureController->captureOrbit(rings, distance,
                                          renderPanel->outputWidth(),
                                          renderPanel->outputHeight(), m_stepViewer)) {
        const std::size_t captured = m_captureController->shots().size() - before;
        emit logInfo(workspaceTr("Spherical capture finished: %1 photos")
                    .arg(captured));
    }
}

void CaptureWorkspaceController::syncCaptureDistance()
{
    const double distance = m_stepViewer ? OrbitCamera::fromCamera(m_stepViewer->cameraParameters()).distance
                                        : m_captureController->currentDistance();
    m_ui.propertyPanel->capturePanel()->setDefaultDistance(distance);
}

void CaptureWorkspaceController::captureSettingsChanged()
{
    if (m_coverage && m_ui.propertyPanel->capturePanel()->mode() == CapturePanel::Mode::Spherical)
        clearCoverage(coverageChanged());
}

VTKViewer* CaptureWorkspaceController::showCaptureViewport()
{
    if (m_stepViewer) {
        emit stepViewportRequested(m_stepViewer);
        return m_stepViewer;
    }
    emit documentViewportRequested();
    return m_ui.viewer;
}

void CaptureWorkspaceController::chooseStepSource()
{
    if (m_structured->isRunning()) return;
    const auto path = QFileDialog::getOpenFileName(m_dialogParent, workspaceTr("选择拍摄用的 STEP 模型"),
        m_stepPath, workspaceTr("STEP 文件 (*.step *.stp)"));
    if (path.isEmpty() || m_structured->isRunning()) return;
    LoadedModel model;
    QString error;
    StepModelLoader loader(StepModelLoader::Placement::Preserve);
    auto* panel = m_ui.propertyPanel->capturePanel();
    if (!loader.load(path, model, error)) {
        panel->setStatusText(error);
        emit logError(error);
        return;
    }
    if (!m_stepViewer) {
        m_stepViewer = new VTKViewer(m_dialogParent, nullptr, false);
        m_stepViewer->setObjectName("stepCaptureViewport");
        watchCoverageViewport(m_stepViewer);
        auto* render = m_ui.propertyPanel->renderPanel();
        connect(render, &RenderPanel::backgroundColorChanged, m_stepViewer, &VTKViewer::setBackgroundColor);
        connect(render, &RenderPanel::lightingChanged, m_stepViewer, &VTKViewer::setLightingEnabled);
        const auto presentation = render->presentation();
        m_stepViewer->setBackgroundColor(presentation.background);
        m_stepViewer->setLightingEnabled(presentation.lighting);
    }
    clearCoverage();
    m_stepPath = model.sourcePath;
    m_stepViewer->setBodyShape(model.shape);
    m_stepViewer->setParallelProjection(false);
    emit stepViewportRequested(m_stepViewer);
    m_stepViewer->resetCamera();
    syncCaptureDistance();
    panel->setCaptureSource(m_stepPath);
    panel->setStatusText(workspaceTr("已载入拍摄对象：%1").arg(QFileInfo(path).fileName()));
}

void CaptureWorkspaceController::useMainSource()
{
    if (m_structured->isRunning()) return;
    clearCoverage();
    emit documentViewportRequested();
    if (m_stepViewer) emit stepViewportDismissed(m_stepViewer);
}

void CaptureWorkspaceController::detachStepViewport(VTKViewer* viewer)
{
    if (viewer != m_stepViewer) return;
    clearCoverage();
    m_stepViewer.clear();
    m_ui.propertyPanel->capturePanel()->setCaptureSource({});
    syncCaptureDistance();
}

void CaptureWorkspaceController::startRenderedPhotos(
    VTKViewer* viewer, const std::vector<OrbitRing>& rings, double distance)
{
    auto* panel = m_ui.propertyPanel->capturePanel();
    try {
        auto geometry = viewer->captureGeometry();
        if (geometry.triangles.empty()) {
            panel->setStatusText(workspaceTr("请选择有可渲染曲面的 STEP 模型。"));
            return;
        }
        auto camera = viewer->cameraParameters();
        camera.parallelProjection = false;
        const auto current = OrbitCamera::fromCamera(camera);
        auto options = panel->structuredOptions();
        const auto material = m_stepViewer ? ObjectPresentation{} : m_ui.propertyPanel->presentation();
        options.material.metallic = material.metallic;
        options.material.roughness = material.roughness;
        const auto* render = m_ui.propertyPanel->renderPanel();
        const QSize size(render->outputWidth(), render->outputHeight());

        capture::RenderJob job;
        job.rgbPhotos = true;
        job.geometry = std::move(geometry);
        job.material = options.material;
        job.camera = photoDevice(size, camera.fieldOfView);
        job.ambient = panel->photoAmbient();
        job.lightIntensity = 2.5;
        job.referenceDistance = rings.empty() ? current.distance : distance;
        RenderedPhotos batch{{}, rings, size};
        const auto add = [&](const CameraParameters& view, const OrbitParameters& orbit) {
            const int index = static_cast<int>(batch.shots.size());
            job.stations.push_back({QString("s%1").arg(index, 3, 10, QLatin1Char('0')), capturePose(view)});
            CaptureShot shot;
            shot.imageName = capture::rgbPhotoName(index);
            shot.azimuthDeg = orbit.azimuthDeg;
            shot.elevationDeg = orbit.elevationDeg;
            shot.distance = orbit.distance;
            shot.camera = view;
            batch.shots.push_back(shot);
        };
        if (rings.empty()) add(camera, current);
        for (const auto& view : orbitCaptureViews(rings, distance, camera, !m_stepViewer))
            add(view.camera, view.orbit);
        job.directory = m_captureController->createGroupDirectory();
        if (job.directory.isEmpty()) return;
        job.id = QDir(job.directory).dirName();
        m_structured->setBackend(mitsubaBackend(options));
        m_renderedPhotos = std::move(batch);
        panel->setStructuredBusy(true);
        panel->setStatusText(workspaceTr("正在准备真实渲染拍摄…"));
        emit captureBusyChanged(true);
        if (!m_structured->start(std::move(job))) {
            m_renderedPhotos.reset();
            panel->setStructuredBusy(false);
            emit captureBusyChanged(false);
            throw std::runtime_error(m_structured->lastError().toStdString());
        }
    } catch (const std::exception& failure) {
        const auto error = QString::fromUtf8(failure.what());
        panel->setStatusText(error);
        emit logError(error);
    }
}

