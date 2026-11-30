#include "app/MainWindow.h"
#include "app/UiLanguage.h"
#include "app/CadReconstructionTask.h"
#include "app/CaptureController.h"
#include "app/PointCloudWorkspaceController.h"
#include "app/ModelingController.h"
#include "app/ModelViewController.h"
#include "io/StepModelLoader.h"
#include "io/CalibratedPhotoSet.h"
#include "io/ProjectStore.h"
#include "app/ReconstructionController.h"
#include "capture/QualityEvaluation.h"
#include "capture/ScanPlanner.h"
#include "ui/panels/CapturePanel.h"
#include "ui/panels/PointCloudRelationsPanel.h"
#include "ui/panels/PointCloudPanel.h"
#include "ui/panels/PropertyPanel.h"
#include "ui/panels/ModelingPanel.h"
#include "ui/panels/FeatureDetailsPanel.h"
#include "ui/panels/RenderPanel.h"
#include "ui/panels/SketchPanel.h"
#include "ui/panels/SketchToolPalette.h"
#include "ui/viewport/VTKViewer.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Writer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <QAction>
#include <QAbstractButton>
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QDialog>
#include <QDockWidget>
#include <QSpinBox>
#include <QToolButton>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QImage>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <QToolBar>
#include <QTreeWidget>
#include <QTabWidget>
#include <QTextBrowser>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

QAction* action(MainWindow& window, const QString& text)
{
    for (auto* candidate : window.findChildren<QAction*>()) {
        if (candidate->text() == text) return candidate;
    }
    throw std::runtime_error("missing window action");
}

void verifyMainMenu(MainWindow& window)
{
    require(window.findChildren<QToolBar*>(QString{}, Qt::FindDirectChildrenOnly).isEmpty(),
            "main window has no toolbar");
    const auto verify = [&](const char* command, const char* menu) {
        auto* item = action(window, QString::fromLatin1(command));
        int entries = 0;
        for (const auto* menuAction : window.menuBar()->actions()) {
            if (const auto* entry = menuAction->menu(); entry && entry->actions().contains(item)) {
                require(entry->title() == QLatin1String(menu), "command is in the intended top-level menu");
                ++entries;
            }
        }
        require(entries == 1, "command appears once in the main menus");
    };
    verify("Open Model", "&File");
    for (const auto* command : {"New Sketch", "Reconstruct Point Cloud",
                                "Analyze Surfaces and Relations", "Generate Closed B-Rep",
                                "Parametric Modeling", "Edit parameters by text"}) {
        verify(command, "&Tools");
    }
    QMenu* toolsMenu = nullptr;
    for (auto* menuAction : window.menuBar()->actions()) {
        if (menuAction->menu() && menuAction->menu()->title() == QLatin1String("&Tools")) {
            toolsMenu = menuAction->menu();
        }
    }
    require(toolsMenu, "main menu bar exposes Tools");
    auto* captureMenu = window.findChild<QMenu*>("captureMenu");
    require(captureMenu && toolsMenu->actions().contains(captureMenu->menuAction()) &&
                captureMenu->menuAction()->text() == QStringLiteral("Capture"),
            "Tools exposes the capture submenu");
    for (const auto* command : {"Viewport screenshot", "Capture STEP...", "Capture Image"}) {
        require(captureMenu->actions().contains(action(window, QString::fromLatin1(command))),
                "capture submenu groups the screenshot and capture commands");
    }
}

bool sameVector(const double first[3], const double second[3]);

void verifyCoverageOcclusion()
{
    capture::Geometry geometry;
    geometry.positions = {{-1,-1,0}, {1,-1,0}, {0,1,0}, {-1,-1,1}, {1,-1,1}, {0,1,1}};
    geometry.triangles = {{0,1,2}, {3,4,5}};
    const capture::CoverageView front{{}, capture::lookAt({0,0,10}, {0,0,0}, {0,1,0}), 2.1};
    const capture::CoverageView back{{}, capture::lookAt({0,0,-10}, {0,0,0}, {0,1,0}), 2.1};
    const auto photos = capture::estimateViewCoverage(geometry, {{front, {}}, {front, {}}});
    require(std::abs(photos.uncoveredFraction - .5) < 1e-8 &&
            std::all_of(photos.patches.begin(), photos.patches.end(), [](const auto& patch) {
                return patch.count == (patch.vertices[0][2] > 0 ? 2 : 0);
            }), "each patch counts the camera views that see it through the viewport");
    const auto scan = capture::estimateViewCoverage(geometry, {{front, back}});
    require(scan.uncoveredFraction == 1, "a station cannot cover a point shadowed from its projector");
    auto narrow = front;
    narrow.parallelHalfHeight = .5;
    const auto cropped = capture::estimateViewCoverage(geometry, {{narrow, {}}});
    require(cropped.uncoveredFraction > .5 && cropped.uncoveredFraction < 1,
            "the view boundary leaves partial coverage on a large triangle");
}

void verifyStepCapture(MainWindow& window, VTKViewer* mainView, const QTemporaryDir& temp)
{
    const auto path = temp.filePath("offset-part.step");
    STEPControl_Writer writer;
    const auto shape = BRepPrimAPI_MakeBox(gp_Pnt(40, 20, 10), 10, 8, 6).Shape();
    require(writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone &&
            writer.Write(QFile::encodeName(path).constData()) == IFSelect_RetDone, "create offset STEP fixture");
    const auto* document = mainView->pointCloudDocument();
    const auto source = document->sourcePath();
    const auto revision = document->revision();
    const auto originalShape = mainView->displayedBody();
    auto* properties = window.findChild<PropertyPanel*>();
    auto* panel = properties->capturePanel();
    auto* dock = window.findChild<QDockWidget*>("propertyDock");
    dock->hide();
    action(window, "Capture STEP...")->trigger();
    require(dock->isVisible() && panel->isVisible(), "Tools opens the existing Capture page and Properties dock");
    auto* browse = panel->findChild<QPushButton*>("captureStepBrowseButton");
    QTimer::singleShot(0, &window, [&] {
        auto* picker = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        if (!picker) return;
        picker->setAttribute(Qt::WA_DontShowOnScreen);
        picker->selectFile(path);
        QMetaObject::invokeMethod(picker, "accept", Qt::QueuedConnection);
    });
    browse->click();
    auto* preview = window.findChild<VTKViewer*>("stepCaptureViewport");
    auto* tabs = window.findChild<QTabWidget*>("viewportTabs");
    require(preview && tabs->currentWidget() == preview && preview->hasBody() && !preview->hasPointCloud(),
            "the STEP model is shown by itself in the capture viewport");
    const auto centered = preview->cameraParameters();
    const double expected[] = {45, 24, 13};
    require(sameVector(centered.target, expected), "STEP keeps its file placement for photo calibration");
    panel->findChild<QSpinBox*>("capturePhotoWidth")->setValue(160);
    panel->findChild<QSpinBox*>("capturePhotoHeight")->setValue(120);
    require(properties->renderPanel()->outputWidth() == 160 && properties->renderPanel()->outputHeight() == 120,
            "the existing render and capture pages share photo output dimensions");
    const auto root = temp.filePath("step-photos");
    panel->setBaseDirectory(root);
    emit panel->baseDirectoryChanged(root);
    auto* capture = window.findChild<CaptureController*>();
    auto* photo = panel->findChild<QPushButton*>("capturePhotoButton");
    auto* mode = panel->findChild<QComboBox*>("captureMode");
    auto* structured = panel->findChild<QPushButton*>("scanMultipleButton");
    auto* calculate = panel->findChild<QPushButton*>("captureCoverageButton");
    auto* clear = panel->findChild<QPushButton*>("clearCaptureCoverageButton");
    auto* coverage = panel->findChild<QLabel*>("captureCoverageStatus");
    const auto calculateCoverage = [&] {
        calculate->click();
        QElapsedTimer timer;
        timer.start();
        while (!calculate->isEnabled() && timer.elapsed() < 15000) {
            QApplication::processEvents();
            QThread::msleep(5);
        }
        require(calculate->isEnabled() && clear->isEnabled(), qPrintable(coverage->text()));
    };
    require(photo->isVisible() && !structured->isVisible(), "spherical mode only shows photo controls");
    calculateCoverage();
    require(coverage->text().contains("62"), "spherical coverage uses the capture ring plan");
    mode->setCurrentIndex(1);
    require(!photo->isVisible() && structured->isVisible() && !clear->isEnabled(),
            "structured mode shows its own controls and clears spherical coverage");
    auto* stationCount = panel->findChild<QSpinBox*>("scanStationCount");
    stationCount->setValue(1);
    calculateCoverage();
    require(coverage->text().contains("Views checked: 1") && coverage->text().contains("zero coverage"),
            "one structured-light station leaves uncovered areas on the STEP box");
    auto viewingOrbit = OrbitCamera::fromCamera(centered);
    viewingOrbit.azimuthDeg += 90;
    preview->applyCamera(OrbitCamera::toCamera(viewingOrbit, centered, false));
    require(clear->isEnabled(), "orbiting the viewport keeps the coverage available for inspection");
    preview->applyCamera(centered);
    const auto heatmapPath = temp.filePath("step-coverage.png");
    require(preview->captureViewport(heatmapPath), "capture the coverage overlay");
    const QImage heatmap(heatmapPath);
    bool hasRed = false;
    for (int y = heatmap.height()/3; y < heatmap.height()*2/3 && !hasRed; ++y)
        for (int x = heatmap.width()/3; x < heatmap.width()*2/3 && !hasRed; ++x) {
            const auto color = heatmap.pixelColor(x, y);
            hasRed = color.red() > 200 && color.red() > color.green() + 65 && color.red() > color.blue() + 65;
        }
    require(hasRed, "the coverage preview colors unseen STEP surface red");
    stationCount->setValue(2);
    require(!clear->isEnabled(), "changing the station count invalidates the overlay");
    mode->setCurrentIndex(0);
    require(sameVector(centered.position, preview->cameraParameters().position),
            "coverage preview keeps the capture camera pose");
    const auto screenshotRoot = qEnvironmentVariable("PARAMCAD_STEP_CAPTURE_PREVIEW_DIR");
    const auto verify = [&](std::size_t first, std::size_t count, const QString& screenshot) {
        require(capture->shots().size() == first + count, "capture publishes every successful photo");
        const auto shot = capture->shots()[first];
        const QDir group(QDir(root).filePath(shot.groupName));
        const auto calibrated = multiview::loadCalibratedPhotos(group.filePath("manifest.json"), "m");
        require(calibrated.size() == count && calibrated.front().camera.imageSize == QSize(160, 120),
                "camera manifest and original photo dimensions load in the contour workflow");
        require(std::abs(calibrated.front().camera.center.x - shot.camera.position[0]*.001) < 1e-8,
                "STEP camera millimetres convert to point-cloud metres");
        const QImage image(group.filePath(shot.imageName));
        const auto center = image.pixelColor(80, 60);
        const bool varying = center != image.pixelColor(5, 5);
        require(varying, "capture shows the positioned part against the scene background");
        if (!screenshotRoot.isEmpty() && !screenshot.isEmpty())
            require(image.save(QDir(screenshotRoot).filePath(screenshot)), "save the verified capture example");
        return center;
    };
    auto first = capture->shots().size();
    photo->click();
    const auto blue = verify(first, 1, "vtk.png");
    require(blue.blue() > blue.red(), "VTK captures the blue preview surface");
    first = capture->shots().size();
    panel->findChild<QPushButton*>("captureOrbitButton")->click();
    verify(first, 62, {});
    require(tabs->currentWidget() == preview && sameVector(centered.position, preview->cameraParameters().position),
            "spherical capture keeps the capture view active and restores its camera");
    std::cout << "Verified VTK STEP capture, including the orbit." << std::endl;

    if (qEnvironmentVariableIsSet("PARAMCAD_STEP_CAPTURE_MITSUBA")) {
        auto* renderer = panel->findChild<QComboBox*>("scanRenderer");
        renderer->setCurrentIndex(renderer->findData("mitsuba"));
        panel->findChild<QSpinBox*>("scanSamples")->setValue(64);
        const auto wait = [&] {
            QElapsedTimer timer;
            timer.start();
            while (!photo->isEnabled() && timer.elapsed() < 120000) {
                QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
                QThread::msleep(10);
            }
            require(photo->isEnabled() && panel->findChild<QLabel*>("captureStatus")->text().contains("completed"),
                    qPrintable(panel->findChild<QLabel*>("captureStatus")->text()));
        };
        first = capture->shots().size();
        photo->click();
        wait();
        verify(first, 1, "mitsuba.png");
        panel->findChild<QSpinBox*>("scanSamples")->setValue(1);
        first = capture->shots().size();
        panel->findChild<QPushButton*>("captureOrbitButton")->click();
        wait();
        verify(first, 62, {});
        renderer->setCurrentIndex(renderer->findData("vtk"));
        std::cout << "Verified Mitsuba STEP capture, including the orbit." << std::endl;
    }
    panel->findChild<QPushButton*>("captureMainSourceButton")->click();
    QCoreApplication::processEvents();
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    require(!window.findChild<VTKViewer*>("stepCaptureViewport") && mainView->hasPointCloud() &&
            document->sourcePath() == source && document->revision() == revision &&
            (originalShape.IsNull() ? mainView->displayedBody().IsNull() : mainView->displayedBody().IsSame(originalShape)),
            "returning to the main view preserves its loaded cloud, analysis and CAD");
    std::cout << "Returned to the main point-cloud view." << std::endl;
}

void chooseFile(MainWindow& window, QAction* command, const QString& path)
{
    // Exercise the real action/dialog path without displaying modal UI.
    bool dialogFound = false;
    QTimer::singleShot(0, &window, [&window, path, &dialogFound] {
        auto* dialog = window.findChild<QFileDialog*>();
        if (!dialog) return;
        dialogFound = true;
        dialog->setAttribute(Qt::WA_DontShowOnScreen);
        dialog->selectFile(path);
        QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
    });
    command->trigger();
    require(dialogFound, "file dialog was parented to window");
}

bool sameVector(const double first[3], const double second[3])
{
    for (int i = 0; i < 3; ++i) {
        if (std::abs(first[i] - second[i]) > 1.0e-6) return false;
    }
    return true;
}

double volume(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties);
    return properties.Mass();
}

int solidCount(const TopoDS_Shape& shape)
{
    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(shape, TopAbs_SOLID, solids);
    return solids.Extent();
}

void verifyExport(MainWindow& window, const QString& chosenPath,
                  const QString& outputPath, const TopoDS_Shape& expected)
{
    auto* viewer = window.findChild<VTKViewer*>();
    auto* model = window.findChild<ModelingController*>();
    const auto revision = model->revision();
    const auto displayedRevision = viewer->bodyRevision();
    chooseFile(window, action(window, "Export CAD..."), chosenPath);
    StepModelLoader loader;
    LoadedModel loaded;
    QString error;
    require(loader.load(outputPath, loaded, error), "UI export produces importable STEP");
    require(BRepCheck_Analyzer(loaded.shape).IsValid() && loaded.solidCount == solidCount(expected)
            && std::abs(volume(loaded.shape) - volume(expected)) < 1.0e-4,
            "UI export retains current solid, cut geometry and millimetre scale");
    require(model->revision() == revision && viewer->bodyRevision() == displayedRevision,
            "export preserves model history and displayed body");
}

void waitForCad(MainWindow& window, bool includeAnalysis = false)
{
    auto* task = window.findChild<CadReconstructionTask*>();
    auto* reconstruct = action(window, "Generate Parametric CAD");
    QElapsedTimer elapsed;
    elapsed.start();
    while ((task->isRunning() || (includeAnalysis && !reconstruct->isEnabled()))
           && elapsed.elapsed() < 30000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
        QThread::msleep(1);
    }
    require(!task->isRunning() && (!includeAnalysis || reconstruct->isEnabled()), "CAD/analysis completed within deadline");
}

void verifyFeatureDetails(MainWindow& window)
{
    auto* model = window.findChild<ModelingController*>();
    auto* list = window.findChild<ModelingPanel*>();
    auto* properties = window.findChild<PropertyPanel*>();
    auto* details = properties->featureDetailsPanel();
    auto* text = details->findChild<QTextBrowser*>("featureDetailsText");
    const auto revision = model->revision();
    for (const auto& f : model->features()) {
        list->selectFeature(f.id);
        require(properties->findChild<QTabWidget*>()->currentWidget() == details
                && text->toPlainText().contains(QString::fromStdString(f.name)),
                "actual feature list selection opens current details in Properties");
        if (const auto* extrusion = std::get_if<modeling::ExtrudeFeatureParams>(&f.params)) {
            require(text->toPlainText().contains(QString::number(extrusion->depth,'g',12) + " mm")
                    && text->toPlainText().contains(QCoreApplication::translate(
                        "FeatureDetailsPanel", "草图轮廓（%1 个元素）").section("%1",0,0)),
                    "reconstructed extrusion shows fitted depth and its source sketch");
        }
    }
    require(model->revision() == revision, "viewing details preserves the parametric model");
    properties->showPointCloudProperties();
    model->modelRebuilt();
    require(properties->findChild<QTabWidget*>()->currentWidget() == properties->pointCloudPanel()
            && !text->toPlainText().contains("选择一项"),
            "rebuild updates retained feature details without stealing the active tab");
    properties->showFeatureDetails();
}

void replayDenseCloud(const QString& path, const QString& previewPath = {})
{
    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    window.show();
    QCoreApplication::processEvents();
    auto* document = window.findChild<PointCloudDocument*>();
    auto* model = window.findChild<ModelingController*>();
    auto* task = window.findChild<CadReconstructionTask*>();
    auto* reconstruct = action(window, "Generate Parametric CAD");
    QElapsedTimer elapsed;
    elapsed.start();
    QString error;
    require(document->load(path, error), error.toStdString().c_str());
    const auto originalCloudRevision = document->revision();
    const auto originalModelRevision = model->revision();
    bool previewedSurfaces = false;
    bool previewedSolid = false;
    bool previewPreservedRevisions = true;
    QObject::connect(task, &CadReconstructionTask::previewChanged, &window,
        [&](const CadReconstructionPreview& preview) {
            if (!previewedSurfaces && !preview.surfaces.empty()) {
                previewedSurfaces = true;
                std::cout << "First surface preview at " << elapsed.elapsed() << " ms." << std::endl;
            }
            if (!previewedSolid && preview.solid && !preview.solid->IsNull()) {
                previewedSolid = true;
                std::cout << "First solid preview at " << elapsed.elapsed() << " ms." << std::endl;
            }
            previewPreservedRevisions &= task->isRunning() && document->revision() == originalCloudRevision
                && model->revision() == originalModelRevision;
        });
    std::cout << "Dense cloud load: " << elapsed.elapsed() << " ms, "
              << document->pointCount() << " points." << std::endl;
    QObject::connect(task, &CadReconstructionTask::stageChanged, &window,
        [&](CadReconstructionTask::Stage stage) {
            std::cout << "CAD stage " << static_cast<int>(stage) << " at "
                      << elapsed.elapsed() << " ms." << std::endl;
        });
    QObject::connect(model, &ModelingController::modelRebuilt, &window, [&] {
        std::cout << "CAD model rebuilt at " << elapsed.elapsed() << " ms." << std::endl;
    });
    QObject::connect(document, &PointCloudDocument::documentChanged, &window, [&] {
        std::cout << "Cloud annotations updated at " << elapsed.elapsed() << " ms." << std::endl;
    });
    elapsed.restart();
    reconstruct->trigger();
    qint64 longestDispatch = elapsed.elapsed();
    std::cout << "Reconstruct action returned after " << longestDispatch << " ms." << std::endl;
    while ((task->isRunning() || !reconstruct->isEnabled()) && elapsed.elapsed() < 60000) {
        QElapsedTimer dispatch;
        dispatch.start();
        QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
        longestDispatch = std::max(longestDispatch, dispatch.elapsed());
        QThread::msleep(1);
    }
    std::cout << "Dense reconstruction and analysis: " << elapsed.elapsed()
              << " ms; longest GUI dispatch: " << longestDispatch << " ms." << std::endl;
    require(!task->isRunning() && reconstruct->isEnabled(), "dense CAD and analysis complete");
    require(!model->features().empty() && BRepCheck_Analyzer(model->bodyShape()).IsValid(),
            "dense reconstruction publishes a valid parametric body");
    if (qEnvironmentVariableIntValue("PCAD_DISABLE_CACHE"))
        require(previewedSurfaces && previewedSolid && previewPreservedRevisions,
                "dense CAD previews surfaces and a solid before editing the documents");
    require(longestDispatch < 5000, "dense reconstruction must keep GUI dispatches below Windows hang detection");
    verifyFeatureDetails(window);
    if (!previewPath.isEmpty()) {
        window.resize(1600,1000);
        QCoreApplication::processEvents();
        require(window.grab().save(previewPath), "save real feature details workspace preview");
    }
}

void testCadReconstruction(MainWindow& window, const QString& cloudPath)
{
    auto* viewer = window.findChild<VTKViewer*>();
    auto* model = window.findChild<ModelingController*>();
    auto* workspace = window.findChild<PointCloudWorkspaceController*>();
    auto* task = window.findChild<CadReconstructionTask*>();
    auto* reconstruct = action(window, "Generate Parametric CAD");
    auto* cancel = action(window, "Cancel CAD Reconstruction");
    auto* cancelButton = window.findChild<QPushButton*>("cancelCadReconstructionButton");
    auto* status = window.findChild<QLabel*>("pointCloudRelationStatus");
    QString error;
    require(viewer->pointCloudDocument()->load(cloudPath, error), "load metric CAD fixture");
    const auto initialRevision = model->revision();
    const auto initialBodyRevision = viewer->bodyRevision();
    int starts = 0;
    bool commitsOnOwner = true;
    const auto started = QObject::connect(task, &CadReconstructionTask::runningChanged, &window,
        [&](bool running) { starts += running; });
    const auto rebuilt = QObject::connect(model, &ModelingController::modelRebuilt, &window,
        [&] { commitsOnOwner &= QThread::currentThread() == window.thread(); });
    action(window, "Analyze Surfaces and Relations")->trigger();
    require(!task->isRunning() && !reconstruct->isEnabled(), "surface phase does not start solid recognition");
    waitForCad(window, true);
    const auto& selection = viewer->pointCloudDocument()->selection();
    require(starts == 0 && model->revision() == initialRevision && viewer->bodyRevision() == initialBodyRevision
            && !selection.regions().empty() && !selection.relations().empty(),
            "surface phase publishes surfaces and relations and waits for explicit CAD generation");
    reconstruct->trigger();
    require(task->isRunning() && !reconstruct->isEnabled() && cancel->isEnabled()
            && !cancelButton->isHidden(), "running reconstruction exposes cancel and prevents duplicate commands");
    workspace->reconstructCad();
    require(starts == 1, "direct duplicate intent does not launch another worker");
    waitForCad(window, true);
    require(model->revision() > initialRevision && viewer->hasBody() && commitsOnOwner,
            "background candidate commits to model on GUI thread");
    require(!cancel->isEnabled() && cancelButton->isHidden(), "completion restores controls");
    verifyFeatureDetails(window);
    const QString exportPath = QFileInfo(cloudPath).dir().filePath("reconstructed.step");
    verifyExport(window, exportPath, exportPath, model->bodyShape());

    const auto completedRevision = model->revision();
    reconstruct->trigger();
    cancelButton->click();
    waitForCad(window);
    require(model->revision() == completedRevision && status->text().contains("已取消"),
            "cancel button discards pending reconstruction without modifying model");

    reconstruct->trigger();
    modeling::FeatureId sketchId = modeling::kInvalidFeatureId;
    require(model->addSketch({}, sketchId), "edit model while CAD worker owns snapshot");
    const auto editedRevision = model->revision();
    waitForCad(window);
    require(model->revision() == editedRevision && status->text().contains("未应用"),
            "model revision prevents old candidate from overwriting new commands");

    reconstruct->trigger();
    viewer->pointCloudDocument()->selectPoint(0);
    viewer->pointCloudDocument()->deleteSelectedPoints();
    waitForCad(window);
    require(model->revision() == editedRevision && viewer->pointCloudDocument()->pointCount() == 599
            && status->text().contains("未应用"), "point deletion invalidates candidate and preserves working cloud");

    require(viewer->pointCloudDocument()->load(cloudPath, error), "restore metric cloud");
    reconstruct->trigger();
    require(viewer->pointCloudDocument()->load(cloudPath, error), "replace cloud with identical file while worker is pending");
    waitForCad(window);
    require(model->revision() == editedRevision && status->text().contains("未应用"),
            "cloud revision invalidates same-file replacement");

    reconstruct->trigger();
    window.findChild<ReconstructionController*>()->finished(cloudPath, 600, "fixed", false);
    waitForCad(window, true);
    require(model->revision() == editedRevision && viewer->pointCloudDocument()->selection().regions().empty(),
            "loading a new photo cloud discards stale CAD analysis and leaves surface recognition explicit");

    reconstruct->trigger();
    viewer->setBodyShape(BRepPrimAPI_MakeBox(2, 3, 4).Shape());
    const auto importedRevision = viewer->bodyRevision();
    waitForCad(window);
    require(model->revision() == editedRevision && viewer->bodyRevision() == importedRevision
            && status->text().contains("未应用"), "imported display model is protected independently of feature history");

    reconstruct->trigger();
    action(window, "Close Model")->trigger();
    waitForCad(window);
    require(model->revision() == editedRevision && status->text().contains("已取消"),
            "closing model cancels pending CAD replacement");

    reconstruct->trigger();
    viewer->pointCloudDocument()->clear();
    waitForCad(window);
    require(!reconstruct->isEnabled() && !cancel->isEnabled() && model->revision() == editedRevision,
            "clearing cloud prevents model commit and leaves reconstruction disabled");

    // Confirming unknown scale uses a nested event loop. A document replacement
    // inside that dialog must not pair old observations with the new revision.
    require(viewer->pointCloudDocument()->load(cloudPath, error), "load scale-dialog fixture");
    QFile metadata(QFileInfo(cloudPath).dir().filePath(QFileInfo(cloudPath).completeBaseName() + ".json"));
    require(metadata.open(QIODevice::WriteOnly | QIODevice::Truncate), "remove metric scale for modal test");
    metadata.write("{\"unit\":\"arbitrary\"}"); metadata.close();
    bool declined = false;
    QTimer::singleShot(0, &window, [&] {
        auto* box = window.findChild<QMessageBox*>();
        if (!box) return;
        box->setAttribute(Qt::WA_DontShowOnScreen);
        declined = true;
        box->button(QMessageBox::No)->click();
    });
    reconstruct->trigger();
    require(declined && !task->isRunning() && reconstruct->isEnabled() && model->revision() == editedRevision,
            "declining unknown scale starts no work and restores controls");
    bool confirmed = false;
    bool replaced = false;
    QTimer::singleShot(0, &window, [&] {
        auto* box = window.findChild<QMessageBox*>();
        if (!box) return;
        box->setAttribute(Qt::WA_DontShowOnScreen);
        replaced = viewer->pointCloudDocument()->load(cloudPath, error);
        workspace->reconstructCad();
        confirmed = true;
        box->button(QMessageBox::Yes)->click();
    });
    reconstruct->trigger();
    require(confirmed && replaced && !task->isRunning() && reconstruct->isEnabled()
            && status->text().contains("请重新启动"), "nested scale dialog cannot launch stale or duplicate snapshot");
    require(metadata.open(QIODevice::WriteOnly | QIODevice::Truncate), "restore metric metadata");
    metadata.write("{\"unit\":\"mm\"}"); metadata.close();
    QObject::disconnect(started);
    QObject::disconnect(rebuilt);

    auto closing = std::make_unique<MainWindow>();
    require(closing->findChild<VTKViewer*>()->pointCloudDocument()->load(cloudPath, error), "load CAD shutdown fixture");
    action(*closing, "Generate Parametric CAD")->trigger();
    require(closing->findChild<CadReconstructionTask*>()->isRunning(), "worker running when window is destroyed");
    closing.reset();
    QCoreApplication::processEvents();
}

void testGuidedReconstruction(const QString& cloudPath)
{
    MainWindow window;
    auto* document = window.findChild<VTKViewer*>()->pointCloudDocument();
    auto* model = window.findChild<ModelingController*>();
    auto* task = window.findChild<CadReconstructionTask*>();
    auto* relations = window.findChild<PointCloudRelationsPanel*>();
    auto* assign = window.findChild<QAction*>("createPointCollectionAction");
    auto* rebuild = window.findChild<QAction*>("cadWithoutProjectionAction");
    auto* status = window.findChild<QLabel*>("pointCloudRelationStatus");
    QString error;
    require(document->load(cloudPath, error), "load guided workflow fixture");
    // Compact worker IDs differ from original IDs after editing the cloud.
    document->selectPoint(0);
    document->deleteSelectedPoints();
    std::vector<vtkIdType> selected;
    for (int i = 100; i < 200; ++i) selected.push_back(i);
    document->select(selected);
    bool created = false;
    QTimer::singleShot(0, &window, [&] {
        auto* dialog = relations->findChild<QDialog*>("createCloudCollectionDialog");
        if (!dialog) return;
        dialog->setAttribute(Qt::WA_DontShowOnScreen);
        auto* geometry = dialog->findChild<QComboBox*>("pointCloudTemplateGeometry");
        geometry->setCurrentIndex(geometry->findData("plane"));
        created = true; dialog->accept();
    });
    assign->trigger();
    require(created, "menu creates a manual collection through the template dialog");
    require(!task->isRunning() && model->features().empty(), "assigning a template waits for explicit CAD generation");
    rebuild->trigger();
    waitForCad(window, true);
    const auto* region = document->selection().region(1);
    require(region && region->templateLocked && region->source == "manual" && !region->fitStale
            && std::abs(std::abs(region->parameters["offset"].toDouble()) - 3) < 1e-6
            && document->selection().regionPoints(1) == selected,
            "guided fit preserves manual provenance, source units and original point membership");
    require(model->features().size() == 1 && model->features()[0].reconstructed
            && std::abs(volume(model->bodyShape()) - 216) < 1e-5
            && document->selection().regions().size() > 1,
            "partial plane guides complete CAD and remaining points are analyzed");
    modeling::FeatureId authored = modeling::kInvalidFeatureId;
    require(model->addSketch({}, authored), "add independent authored history");
    rebuild->trigger();
    waitForCad(window, true);
    require(model->features().size() == 2 && model->features()[0].id == authored
            && !model->features()[0].reconstructed && model->features()[1].reconstructed
            && std::abs(volume(model->bodyShape()) - 216) < 1e-5,
            "rebuilding replaces generated features and preserves independent authored history");
    const auto revision = model->revision();
    relations->editRegionRequested(1, "wrong sphere", "sphere");
    require(!task->isRunning() && model->revision() == revision, "editing a template does not start CAD generation");
    rebuild->trigger();
    waitForCad(window);
    require(model->revision() == revision && status->text().contains("模板")
            && status->text().contains("失败"), "wrong template reports conflict without changing CAD");
    // The next manual run uses the latest template after rapid edits.
    relations->editRegionRequested(1, "obsolete sphere", "sphere");
    relations->editRegionRequested(1, "corrected plane", "plane");
    require(!task->isRunning() && model->revision() == revision, "rapid edits wait for a manual run");
    rebuild->trigger();
    waitForCad(window, true);
    require(model->revision() > revision && model->features().size() == 2
            && document->selection().region(1)->geometry == "plane"
            && document->selection().regionPoints(1) == selected,
            "explicit CAD generation uses latest template snapshot without duplicating generated features");
    // A complete cuboid can also be specified using a local observed face.
    relations->editRegionRequested(1, "cuboid patch", "cuboid");
    rebuild->trigger();
    waitForCad(window, true);
    require(document->selection().region(1)->parameters.contains("size_x")
            && model->features().size() == 2, "cuboid template completes from whole-cloud observations");
    window.findChild<QAction*>("undoCloudEditAction")->trigger();
    waitForCad(window, true);
    require(document->selection().region(1)->geometry == "plane"
            && document->selection().region(1)->parameters.contains("offset")
            && model->features().size() == 2,
            "one undo restores the prior template and fit without rebuilding CAD");
    relations->editRegionRequested(1, "cuboid patch", "cuboid");
    rebuild->trigger();
    waitForCad(window, true);

    document->selectRegion(1);
    relations->unassignRequested();
    waitForCad(window, true);
    require(document->selection().regionPointCount(1) == 0 && model->features().size() == 2
            && std::abs(volume(model->bodyShape()) - 216) < 1e-5,
            "empty manual groups stop constraining global reconstruction after unassignment");
    window.findChild<QAction*>("undoCloudEditAction")->trigger();
    waitForCad(window, true);
    require(document->selection().regionPoints(1) == selected,
            "undo unassignment restores original membership and guided reconstruction");

    ProjectSnapshot snapshot;
    snapshot.features = model->features(); snapshot.cloud = document;
    snapshot.currentBody = model->bodyShape();
    const auto projectPath = QFileInfo(cloudPath).dir().filePath("guided.pcad");
    require(ProjectStore::save(projectPath, snapshot, error), "save guided model and templates together");
    auto restored = ProjectStore::load(projectPath, error);
    if (!restored) throw std::runtime_error(error.toStdString());
    require(restored->cloud->selection().region(1)->templateLocked
            && restored->cloud->selection().regionPoints(1) == selected
            && restored->cloud->selection().region(1)->parameters.contains("size_x")
            && restored->model.features()[1].reconstructed,
            "project round-trip preserves fitted cuboid, IDs, lock and generated feature provenance");
    model->adoptProject(std::move(restored->model));
    document->adoptProject(std::move(*restored->cloud));
    rebuild->trigger(); waitForCad(window, true);
    require(model->features().size() == 2 && std::abs(volume(model->bodyShape()) - 216) < 1e-5,
            "rebuilding a restored guided project replaces generated features without growth");

    // Unknown-scale edits store the template without opening an automatic modal.
    QFile metadata(QFileInfo(document->sourcePath()).dir().filePath(
        QFileInfo(document->sourcePath()).completeBaseName() + ".json"));
    require(metadata.open(QIODevice::WriteOnly | QIODevice::Truncate), "set unknown scale for template test");
    metadata.write("{\"unit\":\"arbitrary\"}"); metadata.close();
    const auto beforeScale = model->revision();
    relations->editRegionRequested(1, "unknown-scale cuboid", "cuboid");
    require(!task->isRunning() && model->revision() == beforeScale,
            "unknown-scale template edits wait for explicit generation and confirmation");
    bool declined = false;
    QTimer::singleShot(0, &window, [&] {
        if (auto* box = window.findChild<QMessageBox*>()) {
            declined = true; box->button(QMessageBox::No)->click();
        }
    });
    rebuild->trigger();
    require(declined && !task->isRunning() && model->revision() == beforeScale,
            "declining guided scale assumption preserves CAD and template");
    bool accepted = false;
    QTimer::singleShot(0, &window, [&] {
        if (auto* box = window.findChild<QMessageBox*>()) {
            accepted = true; box->button(QMessageBox::Yes)->click();
        }
    });
    rebuild->trigger(); waitForCad(window, true);
    require(accepted && model->revision() > beforeScale && model->features().size() == 2,
            "explicit guided scale confirmation completes whole reconstruction");
}
}

namespace {
void failedCadRetainsDetectedPlanes()
{
    QTemporaryDir directory;
    require(directory.isValid(),"create planar CAD failure fixture");
    const auto path=directory.filePath("open-plane.ply");
    QFile cloud(path);
    require(cloud.open(QIODevice::WriteOnly),"write planar CAD failure fixture");
    cloud.write("ply\nformat ascii 1.0\nelement vertex 100\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
    for(int x=0;x<10;++x) for(int y=0;y<10;++y) cloud.write(QStringLiteral("%1 %2 0\n").arg(x).arg(y).toUtf8());
    cloud.close();
    QFile metadata(directory.filePath("open-plane.json"));
    require(metadata.open(QIODevice::WriteOnly),"write planar metric metadata");
    metadata.write("{\"unit\":\"mm\"}");metadata.close();
    MainWindow window;window.setAttribute(Qt::WA_DontShowOnScreen);
    auto* document=window.findChild<PointCloudDocument*>();QString error;
    require(document->load(path,error),error.toStdString().c_str());
    action(window,"Generate Parametric CAD")->trigger();waitForCad(window);
    require(window.findChild<ModelingController*>()->features().empty(),"an open unsigned plane must not fabricate a solid");
    const auto& regions=document->selection().regions();
    require(std::any_of(regions.begin(),regions.end(),[](const auto& r) {
        return r.geometry=="plane" && r.source=="detected" && !r.templateLocked;
    }),"CAD failure exposes detected planes without creating manual constraints");
    require(document->pointCount()==100,"displaying failed-CAD surface evidence retains all source observations");
    auto* viewer=window.findChild<VTKViewer*>();
    require(!viewer->displayedPointCloudSurfaces().empty(),"failed CAD still renders the detected open planar surface");
}
}

void verifyExternalTriggerPage(MainWindow& window)
{
    auto* menu = window.findChild<QMenu*>("testsAndValidationMenu");
    require(menu && menu->menuAction()->text() == QStringLiteral("Tests and Validation"),
            "Tools exposes the validation submenu");
    auto* action = window.findChild<QAction*>("sampleStepCloudsAction");
    require(action && action->text() == QStringLiteral("Sample Point Clouds from STEP Models"),
            "validation submenu exposes the external sampling trigger");
    action->trigger();
    QCoreApplication::processEvents();
    auto* page = window.findChild<QWidget*>("externalTriggerPanel");
    auto* script = window.findChild<QLineEdit*>("externalTriggerScript");
    auto* directory = window.findChild<QLineEdit*>("externalTriggerParameterDirectory");
    require(page && page->isVisible() && script && directory,
            "external trigger page opens in the properties dock");

    auto* buildDataset = window.findChild<QAction*>("buildBoundaryFittingDatasetAction");
    require(buildDataset && menu->actions().contains(buildDataset)
                && buildDataset->text() == QStringLiteral("Build Boundary Fitting Dataset"),
            "validation submenu exposes the boundary dataset trigger");
    buildDataset->trigger();
    QCoreApplication::processEvents();
    auto* boundaryPage = window.findChild<QWidget*>("boundaryFittingDatasetTriggerPanel");
    require(boundaryPage && boundaryPage->isVisible() && !page->isVisible(),
            "boundary dataset opens its own external trigger page");
    action->trigger();
    require(page->isVisible() && !boundaryPage->isVisible(),
            "STEP sampling remains accessible after opening the boundary dataset page");
}

int main(int argc, char** argv)
{
    QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
    QApplication application(argc, argv);
    // Action text assertions use the English catalog, independently of the
    // developer's persisted UI language. Production startup installs this too.
    i18n::installTranslators(application, QStringLiteral("en"));
    try {
        if ((argc == 3 || argc == 4) && QString::fromLocal8Bit(argv[1]) == "--replay-cloud") {
            replayDenseCloud(QString::fromLocal8Bit(argv[2]), argc == 4 ? QString::fromLocal8Bit(argv[3]) : QString());
            return 0;
        }
        QTemporaryDir temp;
        require(temp.isValid(), "temporary workspace");
        MainWindow window;
        window.setAttribute(Qt::WA_DontShowOnScreen);
        window.show();
        application.processEvents();
        verifyMainMenu(window);
        verifyExternalTriggerPage(window);

        auto* viewer = window.findChild<VTKViewer*>();
        auto* model = window.findChild<ModelingController*>();
        auto* sketch = window.findChild<SketchPanel*>();
        auto* palette = window.findChild<SketchToolPalette*>();
        auto* properties = window.findChild<PropertyPanel*>();
        auto* console = window.findChild<QPlainTextEdit*>("console");
        require(viewer && model && sketch && palette && properties && console, "workspace views and command controller");
        auto* exportStep = action(window, "Export CAD...");
        require(!exportStep->isEnabled(), "empty model disables STEP export");

        auto* newSketch = action(window, "New Sketch");
        require(!newSketch->isEnabled() && model->features().empty(), "empty scene requires a plane before sketching");
        const auto cameraBefore = viewer->cameraParameters();
        viewer->datumPlanePicked(modeling::DatumPlane::XY);
        require(newSketch->isEnabled(), "plane pick enables sketch action");
        newSketch->trigger();
        require(sketch->hasSketch() && !palette->isHidden() && !newSketch->isEnabled()
                && viewer->cameraParameters().parallelProjection && !exportStep->isEnabled(),
                "sketch entry shows workspace and keeps export disabled before a body exists");
        const auto sketchId = model->features().back().id;
        palette->toolChanged(ViewportTool::Rectangle);
        viewer->sketchPointRequested({-5, -5});
        require(model->sketchParams(sketchId)->entities.empty(), "first rectangle click remains a draft");
        viewer->sketchPointRequested({5, 5});
        require(model->sketchParams(sketchId)->entities.size() == 1, "second click commits one rectangle to core");
        const auto rectangleId = model->sketchParams(sketchId)->entities.front().id;
        viewer->sketchEntityPicked(rectangleId);
        properties->findChild<QDoubleSpinBox*>("sketchRectWidth")->setValue(11);
        require(std::get<modeling::Rectangle2D>(model->sketchParams(sketchId)->entities.front().geometry).width == 11,
                "property edit updates selected entity through core");
        sketch->extrudeRequested(4, false, modeling::ExtrudeOperation::NewBody);
        require(model->features().size() == 2 && viewer->hasBody(), "panel extrude rebuilds displayed body");
        palette->exitSketchRequested();
        const auto cameraAfter = viewer->cameraParameters();
        require(palette->isHidden() && sameVector(cameraBefore.position, cameraAfter.position)
                && sameVector(cameraBefore.target, cameraAfter.target)
                && cameraBefore.parallelProjection == cameraAfter.parallelProjection,
                "sketch exit restores camera and hides tools");
        require(exportStep->isEnabled(), "extrude enables STEP export");
        verifyExport(window, temp.filePath("extruded"), temp.filePath("extruded.step"), model->bodyShape());

        viewer->datumPlanePicked(modeling::DatumPlane::XY);
        newSketch->trigger();
        palette->toolChanged(ViewportTool::Circle);
        viewer->sketchPointRequested({0, 0});
        viewer->sketchPointRequested({1, 0});
        sketch->cutRequested(4, true, true);
        require(model->features().size() == 4 && model->lastError().isEmpty(), "circle sketch can cut through extruded body");
        palette->exitSketchRequested();

        verifyExport(window, temp.filePath("cut.step"), temp.filePath("cut.step"), model->bodyShape());

        // Deleting the currently edited sketch must close its UI synchronously.
        viewer->datumPlanePicked(modeling::DatumPlane::YZ);
        newSketch->trigger();
        const auto deletedId = model->features().back().id;
        palette->toolChanged(ViewportTool::Point);
        viewer->sketchPointRequested({0, 0});
        viewer->sketchEntityPicked(model->sketchParams(deletedId)->entities.front().id);
        viewer->sketchDeleteRequested();
        require(model->sketchParams(deletedId)->entities.empty(), "viewport delete removes selected entity");
        require(model->removeFeature(deletedId, true), "remove active sketch through core");
        require(!sketch->hasSketch() && palette->isHidden(), "rebuild removes deleted sketch session");

        // Import replaces the displayed body without modifying the feature graph.
        const QString modelPath = temp.filePath("box.step");
        STEPControl_Writer writer;
        require(writer.Transfer(BRepPrimAPI_MakeBox(10, 8, 6).Shape(), STEPControl_AsIs) == IFSelect_RetDone,
                "prepare STEP fixture");
        require(writer.Write(modelPath.toLocal8Bit().constData()) == IFSelect_RetDone, "write STEP fixture");
        chooseFile(window, action(window, "Open Model"), modelPath);
        require(viewer->hasBody() && model->features().size() == 4
                && console->toPlainText().contains("STEP model loaded from box.step"), "model import action retains document behavior");
        viewer->setObjectTransform(100, 0, 0, 0, 0, 0, 2, 2, 2);
        verifyExport(window, temp.filePath("imported.STP"), temp.filePath("imported.STP"),
                     BRepPrimAPI_MakeBox(10, 8, 6).Shape());
        viewer->setObjectTransform(0, 0, 0, 0, 0, 0, 1, 1, 1);

        // Cancellation has no file or success log; the existing body stays active.
        const QString beforeCancel = console->toPlainText();
        bool cancelled = false;
        QTimer::singleShot(0, &window, [&] {
            auto* dialog = window.findChild<QFileDialog*>();
            if (!dialog) return;
            cancelled = true;
            dialog->reject();
        });
        exportStep->trigger();
        require(cancelled && console->toPlainText() == beforeCancel && exportStep->isEnabled(),
                "cancelled export preserves body and feedback");

        // A replacement while the modal chooser is open must not export a different body.
        const QString stalePath = temp.filePath("stale.step");
        bool replaced = false;
        QTimer::singleShot(0, &window, [&] {
            auto* dialog = window.findChild<QFileDialog*>();
            if (!dialog) return;
            replaced = true;
            viewer->setBodyShape(BRepPrimAPI_MakeBox(2, 3, 4).Shape());
            dialog->selectFile(stalePath);
            QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
        });
        exportStep->trigger();
        require(replaced && !QFile::exists(stalePath)
                && console->toPlainText().contains(workspaceTr("选择文件期间模型已更改，请重新导出 CAD。")),
                "modal model replacement prevents stale export");
        verifyExport(window, temp.filePath("replaced.step"), temp.filePath("replaced.step"),
                     BRepPrimAPI_MakeBox(2, 3, 4).Shape());
        action(window, "Close Model")->trigger();
        require(!exportStep->isEnabled(), "closing a model disables export despite retained render cache");
        QString closedError;
        require(!window.findChild<ModelViewController*>()->exportStepTo(temp.filePath("closed.step"), closedError)
                && !QFile::exists(temp.filePath("closed.step")), "closed body cannot be exported through controller");
        chooseFile(window, action(window, "Open Model"), modelPath);
        require(exportStep->isEnabled(), "new import reenables STEP export");

        QImage texture(32, 32, QImage::Format_RGB32);
        texture.fill(Qt::cyan);
        const QString texturePath = temp.filePath("texture.png");
        require(texture.save(texturePath), "texture fixture");
        chooseFile(window, action(window, "Apply Texture..."), texturePath);
        require(console->toPlainText().contains("Texture projected from texture.png"), "texture action reaches model view controller");
        properties->renderPanel()->textureCleared();
        require(console->toPlainText().contains("Texture removed"), "texture clear intent reaches controller");

        auto* capture = window.findChild<CaptureController*>();
        auto* capturePanel = properties->capturePanel();
        const QString captureRoot = temp.filePath("captures");
        capturePanel->setBaseDirectory(captureRoot);
        capturePanel->baseDirectoryChanged(captureRoot);
        capturePanel->capturePhotoRequested();
        require(capture->shots().size() == 1, "photo intent produces exactly one shot");
        const auto& shot = capture->shots().back();
        const QString groupPath = QDir(captureRoot).filePath(shot.groupName);
        require(!QImage(QDir(groupPath).filePath(shot.imageName)).isNull(), "photo output is a readable image");
        require(QFile::exists(QDir(groupPath).filePath("manifest.json")), "photo has aggregate camera metadata");
        require(capturePanel->findChild<QTreeWidget*>("captureShotList")->topLevelItemCount() == 1,
                "capture results refresh shot list");
        auto* orbitDistance = capturePanel->findChild<QDoubleSpinBox*>("captureDistance");
        orbitDistance->setValue(1);
        action(window, "Reset Camera")->trigger();
        require(std::abs(orbitDistance->value() - capture->currentDistance()) < 0.01,
                "camera framing synchronizes capture distance");

        // Verify the existing command-line validation entry and report schema.
        QString error;
        const QString validationRoot = temp.filePath("validation");
        require(window.runPerformanceCapture(modelPath, validationRoot, QString(), error), "validation capture delegates successfully");
        QFile report(QDir(validationRoot).filePath("capture_report.json"));
        require(report.open(QIODevice::ReadOnly), "validation report exists");
        const auto data = QJsonDocument::fromJson(report.readAll()).object();
        require(data.value("imageCount").toInt() == 62 && data.value("posedImageCount").toInt() == 62
                && QFile::exists(QDir(validationRoot).filePath("camera_info.json")), "validation keeps 62 poses and camera metadata");
        require(capturePanel->findChild<QPushButton*>("capturePhotoButton")->isEnabled(),
                "orbit completion restores capture controls");
        require(!window.runPerformanceCapture(modelPath, validationRoot, QString(), error)
                && error == workspaceTr("验证图像目录已存在：%1").arg(QDir(validationRoot).filePath("images")),
                "validation refuses to overwrite images");

        // A finished photo reconstruction feeds the same cloud workflow as import.
        const QString cloudPath = temp.filePath("plane.ply");
        QFile cloud(cloudPath);
        require(cloud.open(QIODevice::WriteOnly), "cloud fixture");
        cloud.write("ply\nformat ascii 1.0\nelement vertex 100\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
        for (int x = 0; x < 10; ++x) for (int y = 0; y < 10; ++y) {
            cloud.write(QStringLiteral("%1 %2 0\n").arg(x).arg(y).toUtf8());
        }
        cloud.close();
        auto* reconstruction = window.findChild<ReconstructionController*>();
        reconstruction->finished(cloudPath, 100, "estimated", false);
        require(viewer->hasPointCloud()
                && console->toPlainText().contains("Point Cloud loaded: 100 points"), "reconstruction completion loads cloud and preserves automation log");
        waitForCad(window, true);
        verifyCoverageOcclusion();
        verifyStepCapture(window, viewer, temp);

        const QString cadCloudPath = temp.filePath("cad-box.ply");
        QFile cadCloud(cadCloudPath);
        require(cadCloud.open(QIODevice::WriteOnly), "create closed CAD cloud");
        cadCloud.write("ply\nformat ascii 1.0\nelement vertex 600\nproperty float x\nproperty float y\nproperty float z\n"
                       "property float nx\nproperty float ny\nproperty float nz\nend_header\n");
        for (int axis = 0; axis < 3; ++axis) for (float sign : {-1.0F, 1.0F})
            for (int i = 0; i < 10; ++i) for (int j = 0; j < 10; ++j) {
                float p[3]{}, n[3]{};
                p[axis] = 3 * sign; n[axis] = sign;
                p[(axis + 1) % 3] = -3 + (i + 0.5F) * 0.6F;
                p[(axis + 2) % 3] = -3 + (j + 0.5F) * 0.6F;
                cadCloud.write(QStringLiteral("%1 %2 %3 %4 %5 %6\n")
                    .arg(p[0]).arg(p[1]).arg(p[2]).arg(n[0]).arg(n[1]).arg(n[2]).toUtf8());
            }
        cadCloud.close();
        QFile units(temp.filePath("cad-box.json"));
        require(units.open(QIODevice::WriteOnly), "create metric unit sidecar");
        units.write("{\"unit\":\"mm\"}"); units.close();
        testCadReconstruction(window, cadCloudPath);
        testGuidedReconstruction(cadCloudPath);
        failedCadRetainsDetectedPlanes();

        // Start analysis and destroy the window immediately, before queued results
        // are delivered. This verifies the workspace's worker/view lifetime boundary.
        auto shutdownWindow = std::make_unique<MainWindow>();
        auto* shutdownViewer = shutdownWindow->findChild<VTKViewer*>();
        require(shutdownViewer->pointCloudDocument()->load(cloudPath, error), "load shutdown fixture");
        shutdownWindow->findChild<QAction*>("analyzeCadSurfacesAction")->trigger();
        shutdownWindow.reset();
        std::cout << "Workspace interaction tests passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
