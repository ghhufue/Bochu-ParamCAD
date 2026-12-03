#include "app/MainWindow.h"
#include "app/BrepInspectionTab.h"
#include "app/BrepStepSession.h"
#include "app/CadReconstructionTask.h"
#include "app/ModelingController.h"
#include "app/PointCloudWorkspaceController.h"
#include "app/ProjectController.h"
#include "ui/panels/PointCloudPanel.h"
#include "ui/panels/PointCloudRelationsPanel.h"
#include "ui/panels/SketchPanel.h"
#include "ui/viewport/VTKViewer.h"
#include "SurfaceMeshMetrics.h"

#include <BRepBndLib.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <QApplication>
#include <QAction>
#include <QDialog>
#include <QDialogButtonBox>
#include <QMenu>
#include <QMessageBox>
#include <QTimer>
#include <QDockWidget>
#include <QToolButton>
#include "ui/panels/PropertyPanel.h"
#include <QComboBox>
#include <QCheckBox>
#include <QDir>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSlider>
#include <QSurfaceFormat>
#include <QScopeGuard>
#include <QSpinBox>
#include <reconstruction/settings/ModuleConfig.h>
#include <modeling/SketchValidation.h>
#include <QTemporaryDir>
#include <QThread>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QTabWidget>
#include <vtkActor.h>
#include <vtkActorCollection.h>
#include <vtkCamera.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkRendererCollection.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

void verifyCacheCleanup(MainWindow& window, const QTemporaryDir& temp)
{
    const auto cacheRoot = temp.filePath("cache");
    const auto previousRoot = qgetenv("PCAD_CACHE_DIR");
    qputenv("PCAD_CACHE_DIR", cacheRoot.toUtf8());
    const auto restoreRoot = qScopeGuard([&] {
        if (previousRoot.isNull()) qunsetenv("PCAD_CACHE_DIR");
        else qputenv("PCAD_CACHE_DIR", previousRoot);
    });

    const QDir root(cacheRoot);
    const auto entry = QString(64, QLatin1Char('a')) + ".bin";
    const auto current = root.filePath("reconstruction/v1/recognition/" + entry);
    const auto otherVersion = root.filePath("reconstruction/v2/recognition/" + entry);
    const auto unrelated = root.filePath("reconstruction/v1/recognition/notes.bin");
    const auto outside = root.filePath(entry);
    require(root.mkpath("reconstruction/v1/recognition") && root.mkpath("reconstruction/v2/recognition"),
            "create versioned cache fixture directories");
    for (const auto& path : {current, otherVersion, unrelated, outside}) {
        QFile file(path);
        require(file.open(QIODevice::WriteOnly), "create cache fixture file");
    }

    auto* settings = window.findChild<QMenu*>("settingsMenu");
    auto* action = settings ? settings->findChild<QAction*>("clearReconstructionCacheAction") : nullptr;
    require(action, "settings menu exposes cache cleanup");
    const auto respond = [&](QMessageBox::StandardButton answer) {
        QTimer::singleShot(0, &window, [&window, answer] {
            if (auto* dialog = window.findChild<QMessageBox*>()) dialog->button(answer)->click();
        });
        action->trigger();
    };
    respond(QMessageBox::Cancel);
    require(QFile::exists(current) && QFile::exists(otherVersion), "cancelling preserves cached entries");
    respond(QMessageBox::Yes);
    require(!QFile::exists(current) && !QFile::exists(otherVersion), "confirming deletes entries across cache versions");
    require(QFile::exists(unrelated) && QFile::exists(outside), "cleanup preserves unrelated files");
}

bool changed(const double a[3], const double b[3])
{
    return std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]) > 1.0e-8;
}
void pick(VTKViewer* viewer, double x, double y, double z, bool control = false)
{
    auto* renderer = viewer->renderWindow()->GetRenderers()->GetFirstRenderer();
    renderer->SetWorldPoint(x, y, z, 1);
    renderer->WorldToDisplay();
    const double* position = renderer->GetDisplayPoint();
    auto* interactor = viewer->renderWindow()->GetInteractor();
    interactor->SetEventInformation(static_cast<int>(std::round(position[0])),
        static_cast<int>(std::round(position[1])), control ? 1 : 0, 0);
    interactor->LeftButtonPressEvent();
    interactor->LeftButtonReleaseEvent();
}
QTreeWidgetItem* findNode(QTreeWidget* tree, int kind, qint64 id)
{
    QTreeWidgetItemIterator items(tree);
    while (*items) {
        if ((*items)->data(0,Qt::UserRole).toInt() == kind && (*items)->data(0,Qt::UserRole+1).toLongLong() == id) return *items;
        ++items;
    }
    return nullptr;
}
vtkRenderer* boundaryInspectionRenderer(VTKViewer* viewer)
{
    auto* renderers = viewer->renderWindow()->GetRenderers();
    vtkRenderer* inspection = nullptr;
    renderers->InitTraversal();
    while (auto* renderer = renderers->GetNextItem()) {
        if (!renderer->GetDraw()) continue;
        require(!inspection, "only the selected plane renderer draws in inspection");
        inspection = renderer;
    }
    return inspection;
}
void createCollection(PointCloudRelationsPanel* panel, const QString& geometry)
{
    bool accepted = false;
    QTimer::singleShot(0, panel, [&] {
        auto* dialog = panel->findChild<QDialog*>("createCloudCollectionDialog");
        if (!dialog) return;
        dialog->setAttribute(Qt::WA_DontShowOnScreen);
        auto* type = dialog->findChild<QComboBox*>("pointCloudTemplateGeometry");
        type->setCurrentIndex(type->findData(geometry));
        accepted = true; dialog->accept();
    });
    panel->findChild<QAction*>("createPointCollectionAction")->trigger();
    require(accepted, "collection dialog accepted through menu action");
}
void contextAction(QTreeWidget* tree, QTreeWidgetItem* item, const char* name, const QString& newName = {})
{
    require(item, "context menu target exists");
    auto* pages = tree->window()->findChild<QTabWidget*>("pointCloudPages");
    pages->setCurrentWidget(tree->parentWidget());
    tree->scrollToItem(item);
    QCoreApplication::processEvents();
    bool invoked = false;
    QTimer::singleShot(0, tree, [&] {
        auto* menu = qobject_cast<QMenu*>(QApplication::activePopupWidget());
        if (!menu) return;
        menu->setAttribute(Qt::WA_DontShowOnScreen);
        for (auto* command : menu->actions()) if (command->objectName() == name && command->isEnabled()) {
            invoked = true; menu->close();
            if (!newName.isEmpty()) QTimer::singleShot(0, tree, [&] {
                auto* dialog = tree->window()->findChild<QDialog*>("editCloudCollectionDialog");
                if (!dialog) return;
                dialog->setAttribute(Qt::WA_DontShowOnScreen);
                dialog->findChild<QLineEdit*>("pointCloudCollectionName")->setText(newName);
                dialog->accept();
            });
            command->trigger(); return;
        }
        menu->close();
    });
    tree->customContextMenuRequested(tree->visualItemRect(item).center());
    require(invoked, "right-click menu exposes enabled command for its target");
}
void chooseCloudFile(MainWindow& window, const char* name, const QString& path)
{
    bool accepted = false;
    QTimer::singleShot(0, &window, [&] {
        auto* dialog = window.findChild<QFileDialog*>();
        if (!dialog) return;
        dialog->setAttribute(Qt::WA_DontShowOnScreen);
        dialog->selectFile(path); accepted = true;
        QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
    });
    window.findChild<QAction*>(name)->trigger();
    require(accepted, "cloud file menu opens and accepts its native operation");
}
void waitForAnalysis(QLabel* status, int timeout = 30000)
{
    QElapsedTimer elapsed; elapsed.start();
    while (status->text().startsWith(QStringLiteral("正在后台")) && elapsed.elapsed() < timeout) {
        QCoreApplication::processEvents(QEventLoop::AllEvents,50); QThread::msleep(5);
    }
    require(!status->text().startsWith(QStringLiteral("正在后台")), "background analysis completed within deadline");
}

QDialog* openFacePhotoPreview(QWidget* boundaryPage, const QString& calibration, int timeout)
{
    auto* photoButton = boundaryPage->findChild<QPushButton*>("inspectFacePhotosButton");
    require(photoButton && photoButton->isEnabled(), "selected fitted plane offers photo inspection");
    bool selected = false;
    QTimer::singleShot(0, boundaryPage, [&] {
        const auto* window = boundaryPage->window();
        auto* picker = window->findChild<QFileDialog*>();
        if (!picker) return;
        picker->setAttribute(Qt::WA_DontShowOnScreen);
        picker->selectFile(calibration);
        selected = true;
        QMetaObject::invokeMethod(picker, "accept", Qt::QueuedConnection);
    });
    photoButton->click();
    require(selected, "the photo inspection accepts the selected calibration file");
    QElapsedTimer elapsed;
    elapsed.start();
    QDialog* preview = nullptr;
    while (!(preview = boundaryPage->findChild<QDialog*>("facePhotoVisibilityDialog")) &&
           !photoButton->isEnabled() && elapsed.elapsed() < timeout) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(5);
    }
    require(preview, "selected fitted patch loads a calibrated photo overlay");
    return preview;
}

void verifyFacePhotoWorkflow(QWidget* boundaryPage, PointCloudDocument* document, const QTemporaryDir& temp)
{
    QImage image(320, 240, QImage::Format_RGB32);
    image.fill(Qt::darkGray);
    require(image.save(temp.filePath("face-photo.png")), "write photo fixture");
    const QJsonObject intrinsics{{"model", "PINHOLE"}, {"width", 320}, {"height", 240},
        {"params", QJsonArray{40, 40, 160, 120}}};
    const QJsonObject pose{{"qvec", QJsonArray{1, 0, 0, 0}}, {"position", QJsonArray{.032, .021, 0}}};
    const QJsonObject photo{{"name", "face-photo.png"}, {"camera", "base"}, {"camera_to_world", pose}};
    QFile manifest(temp.filePath("camera_info.json"));
    require(manifest.open(QIODevice::WriteOnly), "write camera fixture");
    manifest.write(QJsonDocument(QJsonObject{{"unit", "m"},
        {"cameras", QJsonObject{{"base", intrinsics}}}, {"images", QJsonArray{photo}}}).toJson());
    manifest.close();

    const auto revision = document->revision();
    auto* preview = openFacePhotoPreview(boundaryPage, manifest.fileName(), 10000);
    const auto* views = preview->findChild<QComboBox*>("facePhotoViewSelector");
    const auto* status = preview->findChild<QLabel*>("facePhotoViewStatus");
    require(views && views->count() == 1 && views->currentText().contains("100%") &&
            status && status->text().contains(QStringLiteral("原图像素")),
            "photo workflow shows the visible fitted patch and its original pixel bounds");
    require(document->revision() == revision, "photo inspection leaves point-cloud annotations unchanged");
    preview->close();
}

void verifyPreparedFacePhotos(MainWindow& window, PointCloudDocument* document, const QTemporaryDir& temp)
{
    const auto directory = temp.filePath("calibrated photos");
    const QDir folder(directory);
    require(folder.mkpath("images"), "create the calibrated photo folder");
    QImage image(320, 240, QImage::Format_RGB32);
    image.fill(QColor(28, 32, 41));
    {
        QPainter painter(&image);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(187, 190, 195));
        painter.drawPolygon(QPolygon{{53, 50}, {220, 50}, {266, 97}, {266, 190}, {172, 190},
                                     {172, 144}, {156, 144}, {156, 190}, {53, 190}});
        painter.setBrush(QColor(28, 32, 41));
        painter.drawEllipse(QPoint(113, 117), 30, 30);
    }
    const QStringList names{"front.png", "behind.png"};
    for (const auto& name : names) require(image.save(folder.filePath("images/" + name)), "write original photo");
    const QJsonObject calibration{{"model", "PINHOLE"}, {"width", 320}, {"height", 240},
        {"params", QJsonArray{40, 40, 160, 120}}};
    QJsonArray frames;
    for (int i = 0; i < names.size(); ++i) {
        const QJsonObject pose{{"qvec", i ? QJsonArray{0, 0, 1, 0} : QJsonArray{1, 0, 0, 0}},
            {"position", QJsonArray{.032, .021, 0}}};
        frames.push_back(QJsonObject{{"name", names.at(i)}, {"camera", "rig"}, {"camera_to_world", pose}});
    }
    QFile manifest(folder.filePath("rig.json"));
    require(manifest.open(QIODevice::WriteOnly), "create camera fixture");
    manifest.write(QJsonDocument(QJsonObject{{"unit", "m"}, {"cameras", QJsonObject{{"rig", calibration}}},
        {"images", frames}}).toJson());
    manifest.close();

    auto* pages = window.findChild<QTabWidget*>("pointCloudPages");
    auto* photos = window.findChild<QWidget*>("cloudPhotosPage");
    auto* tree = window.findChild<QTreeWidget*>("pointCloudRelationshipTree");
    auto* relations = window.findChild<QTreeWidget*>("cloudRelationsTree");
    require(pages && photos && tree && relations &&
            pages->indexOf(photos) == pages->indexOf(relations->parentWidget()) + 1 &&
            pages->indexOf(tree->parentWidget()) >= 0 && photos != tree->parentWidget(),
            "Photos is a peer of Sets and Relations");
    window.findChild<PropertyPanel*>()->showPointCloudProperties();
    pages->setCurrentWidget(photos);
    auto* button = photos->findChild<QPushButton*>("detectCloudPhotoEdgesButton");
    auto* state = photos->findChild<QLabel*>("cloudPhotoEvidenceStatus");
    require(button && state && button->isVisible() && button->isEnabled(),
            "fitted surfaces make photo detection available on the Photos page");
    QTimer::singleShot(0, &window, [&] {
        auto* picker = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        if (!picker) return;
        picker->setAttribute(Qt::WA_DontShowOnScreen);
        picker->setDirectory(directory);
        picker->selectFile(directory);
        QMetaObject::invokeMethod(picker, "accept", Qt::QueuedConnection);
    });
    const auto revision = document->revision();
    button->click();
    auto wait = [&](const QString& message) {
        QElapsedTimer elapsed; elapsed.start();
        while (state->text().startsWith(message) && elapsed.elapsed() < 20000) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
            QThread::msleep(5);
        }
    };
    wait(QStringLiteral("正在检测"));
    require(state->text().contains(QStringLiteral("已检测 2 张")), qPrintable(state->text()));
    contextAction(tree, findNode(tree, 1, document->selection().regions().front().id),
                  "inspectCloudRegionPhotosAction");
    wait(QStringLiteral("正在匹配"));
    auto* dialog = window.findChild<QDialog*>("facePhotoVisibilityDialog");
    require(dialog && dialog->isVisible(), qPrintable(state->text()));
    const auto* views = dialog->findChild<QComboBox*>("facePhotoViewSelector");
    const auto* status = dialog->findChild<QLabel*>("facePhotoViewStatus");
    auto* detected = dialog->findChild<QCheckBox*>("showDetectedPhotoContour");
    require(views && views->count() == 1 && views->currentText().contains("front.png"),
            "only photographs with a visible part of the selected face appear");
    require(status && status->text().contains(QStringLiteral("个图像边缘像素")) && detected && detected->isChecked(),
            "detected image edges are ready and displayed by default");
    auto* canvas = dialog->findChild<QWidget*>("facePhotoCanvas");
    const auto overlay = canvas->grab().toImage();
    detected->setChecked(false);
    require(overlay != canvas->grab().toImage(), "toggling detected contours changes the photo pixels");
    detected->setChecked(true);
    const auto screenshot = qEnvironmentVariable("PARAMCAD_PHOTO_EVIDENCE_SCREENSHOT");
    if (!screenshot.isEmpty()) require(dialog->grab().save(screenshot), "save photo contour workflow screenshot");
    require(document->revision() == revision, "photo matching is read-only for the point cloud");
    dialog->close();
    document->clear();
    require(state->text().isEmpty() && !button->isEnabled(), "clearing the cloud drops prepared photo evidence");
}

int previewFacePhotos(const QString& cloud, const QString& calibration, const QString& output)
{
    require(QDir().mkpath(output), "create photo preview directory");
    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    window.show();
    QCoreApplication::processEvents();
    auto* viewer = window.findChild<VTKViewer*>();
    auto* document = viewer->pointCloudDocument();
    QString error;
    require(document->load(cloud, error), qPrintable(error));
    window.findChild<QAction*>("analyzeCadSurfacesAction")->trigger();
    waitForAnalysis(window.findChild<QLabel*>("pointCloudRelationStatus"), 180000);
    auto* page = window.findChild<QWidget*>("cloudBoundaryPage");
    window.findChild<QTabWidget*>("pointCloudPages")->setCurrentWidget(page);
    auto* planes = page->findChild<QListWidget*>("planarJunctionFaces");
    int largest = 0;
    for (int row = 0; row < planes->count(); ++row) {
        const int id = planes->item(row)->data(Qt::UserRole).toInt();
        const int count = document->selection().regionPointCount(id);
        if (!viewer->pointCloudSurfaceMesh(id) || count <= largest) continue;
        largest = count;
        planes->setCurrentRow(row);
    }
    require(largest > 0, "detected an observed planar patch");
    auto* preview = openFacePhotoPreview(page, calibration, 180000);
    auto* views = preview->findChild<QComboBox*>("facePhotoViewSelector");
    require(views && views->count() > 1, "loaded multiple calibrated photos");
    const auto save = [&](const QString& name) {
        std::cout << qPrintable(views->currentText()) << std::endl;
        require(preview->grab().save(QDir(output).filePath(name)), "save calibrated photo overlay");
    };
    std::cout << qPrintable(planes->currentItem()->text()) << ", " << views->count() << " views\n";
    save("visible.png");
    for (int i = 1; i < views->count(); ++i) {
        const auto label = views->itemText(i);
        const int percent = label.mid(label.lastIndexOf(" (") + 2).section('%', 0, 0).toInt();
        if (percent <= 0 || percent >= 95) continue;
        views->setCurrentIndex(i);
        save("partial.png");
        break;
    }
    return 0;
}

template<class Predicate>
void waitForBrepStep(QLabel* details, Predicate ready, int timeoutMs = 5000)
{
    QElapsedTimer elapsed;
    elapsed.start();
    while (!ready() && elapsed.elapsed() < timeoutMs) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(5);
    }
    require(ready(), qPrintable(details->text()));
}

QJsonObject inspectConfirmedContourSteps(MainWindow& window, bool smoke)
{
    auto* openSteps = window.findChild<QAction*>("brepStepInspectionAction");
    require(openSteps && openSteps->isEnabled(), "step inspection is available before B-Rep reconstruction");
    openSteps->trigger();
    auto* stepTab = window.findChild<QWidget*>("brepStepInspectionTab");
    require(stepTab, "the step inspection tab opens with confirmed contours");
    auto* index = stepTab->findChild<QSpinBox*>("brepStepIndex");
    auto* compare = stepTab->findChild<QCheckBox*>("brepStepCompare");
    auto* layer = stepTab->findChild<QComboBox*>("brepInspectionLayer");
    auto* feature = stepTab->findChild<QComboBox*>("brepStepFeature");
    auto* details = stepTab->findChild<QLabel*>("brepInspectionDetails");
    auto* evidence = stepTab->findChild<QPlainTextEdit*>("brepInspectionEvidence");
    require(index && compare && layer && feature && details && evidence, "step controls are connected");
    if (!smoke) {
        auto* list = stepTab->findChild<QListWidget*>("brepStepBoundaryList");
        waitForBrepStep(details, [&] { return list && list->count() > 0; });
        stepTab->findChild<QPushButton*>("brepStepAutomatic")->setChecked(false);
        for (int i = 0; i < list->count(); ++i)
            if (!list->item(i)->data(Qt::UserRole + 1).toBool())
                list->item(i)->setCheckState(Qt::Unchecked);
        index->setValue(1);
    }
    waitForBrepStep(details, [&] {
        return index->value() == 1 && index->maximum() == 1 && feature->count() > 1 &&
            details->text().contains(QStringLiteral("开放壳"));
    });
    QJsonObject report{{"edges", details->text()}};
    require(details->text().contains(QStringLiteral("开放壳")) &&
        (!smoke || details->text().contains(QStringLiteral("开放壳 1"))),
        "a step without a closed solid exposes selectable free edges");
    compare->setChecked(true);
    waitForBrepStep(details, [&] { return evidence->toPlainText().contains(QStringLiteral("自由边 0 →")); });
    layer->setCurrentIndex(1);
    report.insert("partition", details->text());
    report.insert("possible_inspections", feature->count() - 1);
    if (smoke) {
        require(details->text().contains(QStringLiteral("Cell 1")) && feature->count() > 2,
            "the unsplit envelope retains the finite cutting face");
        auto* mode = stepTab->findChild<QComboBox*>("brepStepMode");
        require(mode && mode->findText(QStringLiteral("局部扩展切分")) >= 0,
            "the step inspector exposes the local extension comparison");
        mode->setCurrentIndex(mode->findText(QStringLiteral("局部扩展切分")));
        waitForBrepStep(details, [&] {
            return details->text().contains(QStringLiteral("Cell 1")) && feature->count() > 2;
        });
        index->setValue(0);
        waitForBrepStep(details, [&] { return feature->count() == 2; });
    }
    return report;
}

void verifyAutomaticBrepSteps(MainWindow& window, const QTemporaryDir& temp)
{
    QByteArray points;
    std::vector<DetectedPointCloudSurface> planes;
    vtkIdType row = 0;
    const auto addPlane = [&](const QString& name, double confidence, int axis, int radius, int offset) {
        auto& plane = planes.emplace_back();
        plane.surface.geometry = "plane";
        plane.surface.name = name;
        plane.surface.confidence = confidence;
        plane.surface.parameters = {{"offset", -offset},
            {"normal", QJsonArray{int(axis == 0), int(axis == 1), int(axis == 2)}}};
        for (int a = -radius; a <= radius; ++a) for (int b = -radius; b <= radius; ++b) {
            std::array<int, 3> p{};
            p[axis] = offset;
            p[(axis + 1) % 3] = a;
            p[(axis + 2) % 3] = b;
            plane.points.push_back(row++);
            points += QStringLiteral("%1 %2 %3\n").arg(p[0]).arg(p[1]).arg(p[2]).toUtf8();
        }
    };
    addPlane("Small trusted", .91, 1, 9, 0);
    addPlane("Large lower confidence", .49, 0, 22, 3);
    addPlane("Large trusted", .91, 2, 14, 0);
    QFile ply(temp.filePath("auto-brep.ply"));
    require(ply.open(QIODevice::WriteOnly), "write intersecting planes");
    ply.write("ply\nformat ascii 1.0\nelement vertex " + QByteArray::number(row)
        + "\nproperty float x\nproperty float y\nproperty float z\nend_header\n" + points);
    ply.close();
    QFile sidecar(temp.filePath("auto-brep.json"));
    require(sidecar.open(QIODevice::WriteOnly), "write step fixture units");
    sidecar.write(R"({"unit":"mm"})");
    sidecar.close();
    auto* document = window.findChild<VTKViewer*>()->pointCloudDocument();
    QString error;
    require(document->load(ply.fileName(), error), qPrintable(error));
    document->addSurfaces(planes);

    auto* action = window.findChild<QAction*>("brepStepInspectionAction");
    action->trigger();
    auto* tab = window.findChild<QWidget*>("brepStepInspectionTab");
    require(tab, "recognized planes open the diagnostic without any confirmations");
    auto* list = tab->findChild<QListWidget*>("brepStepBoundaryList");
    auto* index = tab->findChild<QSpinBox*>("brepStepIndex");
    auto* layer = tab->findChild<QComboBox*>("brepInspectionLayer");
    auto* feature = tab->findChild<QComboBox*>("brepStepFeature");
    auto* details = tab->findChild<QLabel*>("brepInspectionDetails");
    auto* evidence = tab->findChild<QPlainTextEdit*>("brepInspectionEvidence");
    auto* automatic = tab->findChild<QPushButton*>("brepStepAutomatic");
    auto* rollback = tab->findChild<QPushButton*>("brepStepRollback");
    auto* reset = tab->findChild<QPushButton*>("brepStepReset");
    require(list && index && layer && feature && details && evidence && automatic && rollback && reset,
        "automatic and rollback controls are available");
    waitForBrepStep(details, [&] {
        return index->value() == 3 && !automatic->isChecked() &&
            evidence->toPlainText().contains("Small trusted");
    });
    require(list->item(0)->text().contains("Large lower confidence") &&
        list->item(1)->text().contains("Large trusted") && list->item(2)->text().contains("Small trusted") &&
        list->item(0)->text().contains(QStringLiteral("排序分")),
        "area can advance a large usable plane across confidence levels and the score is visible");
    require(feature->findText(QStringLiteral("相交线"), Qt::MatchStartsWith) >= 0,
        "finite analytic intersections are available after automatic insertion");
    rollback->click();
    waitForBrepStep(details, [&] { return index->value() == 2 && evidence->toPlainText().contains("Large trusted"); });
    reset->click();
    layer->setCurrentIndex(1);
    waitForBrepStep(details, [&] { return index->value() == 0 && feature->count() == 2; });
    automatic->click();
    waitForBrepStep(details, [&] {
        return index->value() == 3 && !automatic->isChecked() && feature->count() > 2;
    });
    action->trigger();
    require(index->value() == 3, "reopening the tab preserves the inserted prefix");
}

void verifyBrepEdgeFusionView()
{
    auto session = std::make_shared<BrepStepSession>();
    session->sourceName = QStringLiteral("Plane gap fixture");
    session->inspection.boundsMm = {0, 10, -5, 5, -5, 5};
    session->toleranceMm = .08;
    const auto addPlane = [&](const modeling::Plane3d& plane, const QString& name) {
        modeling::SketchFeatureParams sketch;
        sketch.plane = plane;
        sketch.entities = {{1, modeling::Line2D{0, .06, 10, .06}},
            {2, modeling::Line2D{10, .06, 10, 5}}, {3, modeling::Line2D{10, 5, 0, 5}},
            {4, modeling::Line2D{0, 5, 0, .06}}};
        session->inputs.push_back({session->inputs.size() + 1, name, true, .9, 0,
            reconstruction::BrepPlanarBoundary{{sketch}, {}}});
    };
    addPlane({{0, 0, 0}}, "Floor");
    addPlane({{0, 0, 0}, {0, -1, 0}, {1, 0, 0}}, "Wall");

    BrepInspectionTab tab;
    tab.setAttribute(Qt::WA_DontShowOnScreen);
    tab.show();
    tab.setStepSession(session);
    auto* index = tab.findChild<QSpinBox*>("brepStepIndex");
    auto* fuse = tab.findChild<QCheckBox*>("brepStepFuseEdges");
    auto* onlyFused = tab.findChild<QCheckBox*>("brepStepOnlyFused");
    auto* locate = tab.findChild<QPushButton*>("brepStepLocateFusion");
    auto* layer = tab.findChild<QComboBox*>("brepInspectionLayer");
    auto* feature = tab.findChild<QComboBox*>("brepStepFeature");
    auto* details = tab.findChild<QLabel*>("brepInspectionDetails");
    auto* evidence = tab.findChild<QPlainTextEdit*>("brepInspectionEvidence");
    require(index && fuse && onlyFused && locate && layer && feature && details && evidence && fuse->isChecked(),
        "edge fusion is enabled in the inspection page");
    waitForBrepStep(details, [&] { return index->maximum() == 2; });
    index->setValue(2);
    waitForBrepStep(details, [&] { return details->text().contains(QStringLiteral("金黄色融合边 1")); });
    require(feature->count() > 2 && locate->isEnabled(), "the unfiltered view contains free edges and can focus the fusion");
    onlyFused->setChecked(true);
    require(feature->count() == 2 && feature->itemText(1).startsWith(QStringLiteral("融合边")),
        "the filter keeps only fused edges in the selector");
    feature->setCurrentIndex(feature->findText(QStringLiteral("融合边"), Qt::MatchStartsWith));
    require(evidence->toPlainText().contains(QStringLiteral("#1, #2")) &&
        evidence->toPlainText().contains(QStringLiteral("端点最大移动")), "selectable gold seam reports its sources");
    locate->click();
    const auto camera = tab.findChild<VTKViewer*>()->cameraParameters();
    require(std::abs(camera.target[0] - 5.) < 1e-6 && std::abs(camera.target[1]) < 1e-6 &&
        std::abs(camera.target[2]) < 1e-6, "locating a fused edge frames its bounds");
    onlyFused->setChecked(false);
    require(feature->count() > 2, "clearing the filter restores the other edges");
    layer->setCurrentIndex(1);
    require(details->text().startsWith(QStringLiteral("Cell 2")), "the fused faces drive the cell view");
    fuse->setChecked(false);
    waitForBrepStep(details, [&] { return details->text().startsWith(QStringLiteral("Cell 1")); });
    fuse->setChecked(true);
    waitForBrepStep(details, [&] { return details->text().startsWith(QStringLiteral("Cell 2")); });
    index->setValue(1);
    waitForBrepStep(details, [&] {
        return details->text().startsWith(QStringLiteral("Cell 1")) &&
            details->text().contains(QStringLiteral("金黄色融合边 0"));
    });
    auto* mode = tab.findChild<QComboBox*>("brepStepMode");
    require(mode, "the step inspector exposes expansion modes");
    layer->setCurrentIndex(0);
    fuse->setChecked(false);
    onlyFused->setChecked(true);
    mode->setCurrentIndex(mode->findText(QStringLiteral("矩形扩展切分")));
    index->setValue(2);
    const auto showsCuttingIntersections = [&] {
        const auto summary = details->text();
        return summary.contains(QStringLiteral("亮青色切分交线 ")) &&
            !summary.contains(QStringLiteral("亮青色切分交线 0"));
    };
    waitForBrepStep(details, [&] {
        return !onlyFused->isChecked() && showsCuttingIntersections() &&
            feature->findText(QStringLiteral("扩展切分交线"), Qt::MatchStartsWith) > 0;
    });
    feature->setCurrentIndex(feature->findText(QStringLiteral("扩展切分交线"), Qt::MatchStartsWith));
    require(evidence->toPlainText().contains(QStringLiteral("#1, #2")), "the cyan intersection reports both expanded cutters");
    layer->setCurrentIndex(1);
    require(showsCuttingIntersections(), "the cell view includes the expanded intersection");
}

int probeAutomaticBrepSteps(const QString& cloud, const QString& annotations)
{
    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    window.show();
    QCoreApplication::processEvents();
    auto* document = window.findChild<VTKViewer*>()->pointCloudDocument();
    QString error;
    require(document->load(cloud, error), qPrintable(error));
    QFile snapshot(annotations);
    require(snapshot.open(QIODevice::ReadOnly) &&
        document->restoreAutomaticAnnotations(QJsonDocument::fromJson(snapshot.readAll()).object(), error),
        qPrintable(error));
    QElapsedTimer elapsed;
    elapsed.start();
    window.findChild<QAction*>("brepStepInspectionAction")->trigger();
    auto* tab = window.findChild<QWidget*>("brepStepInspectionTab");
    require(tab, "open automatic inspection with existing plane fits");
    auto* index = tab->findChild<QSpinBox*>("brepStepIndex");
    auto* details = tab->findChild<QLabel*>("brepInspectionDetails");
    auto* automatic = tab->findChild<QPushButton*>("brepStepAutomatic");
    auto* list = tab->findChild<QListWidget*>("brepStepBoundaryList");
    auto* rollback = tab->findChild<QPushButton*>("brepStepRollback");
    waitForBrepStep(details, [&] { return index->value() >= 3; }, 120000);
    automatic->setChecked(false);
    waitForBrepStep(details, [&] { return details->text().startsWith(QStringLiteral("开放壳")); }, 120000);
    const auto step = index->value();
    const auto duration = elapsed.elapsed();
    rollback->click();
    waitForBrepStep(details, [&] {
        return index->value() == step - 1 && details->text().startsWith(QStringLiteral("开放壳"));
    }, 120000);
    std::cout << "candidates=" << list->count() << " enabled=" << index->maximum() << " reached=" << step
        << " rollback=" << index->value() << " elapsed_ms=" << duration << std::endl;
    return 0;
}

enum class ContourWorkflow { Full, PhotoEvidence, BrepMeters, BrepMillimeters };

void verifyContourWorkflow(MainWindow& window, VTKViewer* viewer,
                           const QTemporaryDir& temp, ContourWorkflow workflow = ContourWorkflow::Full)
{
    const bool brepOnly = workflow == ContourWorkflow::BrepMeters || workflow == ContourWorkflow::BrepMillimeters;
    const bool meters = workflow != ContourWorkflow::BrepMillimeters;
    const double unit = meters ? .001 : 1.;
    QByteArray points;
    DetectedPointCloudSurface plane;
    plane.surface.geometry = "plane";
    plane.surface.name = "Slotted plate";
    plane.surface.parameters = {{"normal", QJsonArray{0,0,1}}, {"offset", -12 * unit}};
    for (int y = 0; y <= 42; ++y) for (int x = 0; x <= 64; ++x) {
        if ((x-18)*(x-18) + (y-20)*(y-20) < 81 || (x > 30 && x < 36 && y > 27)) continue;
        if (x > 50 && y < 14 && (x-50)*(x-50)+(y-14)*(y-14) > 196) continue;
        plane.points.push_back(static_cast<vtkIdType>(plane.points.size()));
        points += QStringLiteral("%1 %2 %3\n").arg(x * unit).arg(y * unit).arg(12 * unit).toUtf8();
    }
    QFile ply(temp.filePath("slotted-plate.ply"));
    require(ply.open(QIODevice::WriteOnly), "write slotted plate source");
    ply.write("ply\nformat ascii 1.0\nelement vertex " + QByteArray::number(plane.points.size())
        + "\nproperty float x\nproperty float y\nproperty float z\nend_header\n" + points);
    ply.close();
    QFile sidecar(temp.filePath("slotted-plate.json"));
    require(sidecar.open(QIODevice::WriteOnly), "write metre units");
    sidecar.write(meters ? R"({"unit":"m"})" : R"({"unit":"mm"})");
    sidecar.close();
    auto* document = viewer->pointCloudDocument();
    QString error;
    require(document->load(ply.fileName(), error), qPrintable(error));
    document->addSurfaces({plane});
    require(document->selection().regions().size() == 1 && document->sourceUnit() == (meters ? "m" : "mm"),
            "fitted metric plane is available to boundary inspection");
    if (workflow == ContourWorkflow::PhotoEvidence) {
        verifyPreparedFacePhotos(window, document, temp);
        return;
    }
    auto* pages = window.findChild<QTabWidget*>("pointCloudPages");
    auto* boundaryPage = window.findChild<QWidget*>("cloudBoundaryPage");
    auto* planes = boundaryPage->findChild<QListWidget*>("planarJunctionFaces");
    auto* inspect = boundaryPage->findChild<QPushButton*>("inspectPlanarJunctionBoundaryButton");
    pages->setCurrentWidget(boundaryPage);
    require(planes && planes->count() == 1 && inspect, "the shared page lists the fitted plane");
    planes->setCurrentRow(0);
    require(inspect->isEnabled(), "a fitted plane can be inspected from the shared list");
    if (!brepOnly) verifyFacePhotoWorkflow(boundaryPage, document, temp);
    inspect->click();
    require(!planes->isVisible() && boundaryInspectionRenderer(viewer),
            "the inspection controls replace the shared list in the same page");
    auto* fit = window.findChild<QPushButton*>("fitCloudContour");
    auto* create = window.findChild<QPushButton*>("createCloudContourSketch");
    auto* confirm = window.findChild<QPushButton*>("confirmCloudContourForBrep");
    auto* fitStatus = window.findChild<QLabel*>("cloudContourStatus");
    auto* tolerance = window.findChild<QDoubleSpinBox*>("cloudContourTolerance");
    auto* precision = window.findChild<QComboBox*>("cloudContourPrecision");
    auto* budget = window.findChild<QSpinBox*>("cloudContourEdgeBudget");
    require(fit && create && confirm && fitStatus && tolerance && precision && budget && fit->isEnabled() &&
            !create->isEnabled() && !confirm->isEnabled(),
            "only explicit fitting is available before preview");
    require(tolerance->suffix().contains("mm") && tolerance->value() >= .9,
            "metre observations expose a millimetre fit tolerance");
    const double standard = tolerance->value();
    precision->setCurrentIndex(0);
    require(std::abs(tolerance->value()-2*standard) < .000002, "coarse preset expands the fitting tolerance");
    tolerance->setValue(1.1);
    budget->setValue(1);
    fit->click();
    require(!fit->isEnabled(), "contour fitting leaves the event loop before publishing");
    waitForAnalysis(fitStatus);
    require(!create->isEnabled() && fitStatus->text().contains(QStringLiteral("边数上限")),
            "edge budget is enforced before sketch submission");
    budget->setValue(256);
    fit->click();
    waitForAnalysis(fitStatus);
    require(create->isEnabled(), qPrintable(fitStatus->text()));
    require(boundaryInspectionRenderer(viewer)->GetActors()->GetNumberOfItems() == 5 && fitStatus->text().contains("P95"),
            "fit overlays the original boundary and publishes diagnostics");
    if (brepOnly) {
        require(confirm->isEnabled(), "validated preview can be confirmed for step inspection");
        auto* openSteps = window.findChild<QAction*>("brepStepInspectionAction");
        require(openSteps, "the step inspection command is available");
        openSteps->trigger();
        auto* emptyStepTab = window.findChild<QWidget*>("brepStepInspectionTab");
        require(emptyStepTab, "the step inspection tab opens before any contour is confirmed");
        auto* autoDetail = emptyStepTab->findChild<QLabel*>("brepInspectionDetails");
        auto* autoList = emptyStepTab->findChild<QListWidget*>("brepStepBoundaryList");
        require(autoDetail && autoList, "automatic contour preparation reports geometry and source");
        waitForBrepStep(autoDetail, [&] { return autoList->count() != 0; });
        require(autoList->item(0)->text().contains(QStringLiteral("自动工程轮廓")) &&
            autoList->item(0)->checkState() == Qt::Checked, "the fitted plate with a hole can be inserted automatically");
        confirm->click();
        require(confirm->isChecked(), "confirmed preview is selected for step inspection");
        confirm->click();
        require(!confirm->isChecked(), "confirmation can be removed");
        confirm->click();
        auto* workspace = window.findChild<PointCloudWorkspaceController*>();
        inspectConfirmedContourSteps(window, true);
        auto* step = window.findChild<QSpinBox*>("brepStepIndex");
        confirm->click();
        require(!step->isEnabled(), "changing confirmed contours invalidates the inspection snapshot");
        auto* reconstruct = window.findChild<QAction*>("reconstructCadAction");
        require(workspace && reconstruct && reconstruct->isEnabled(), "the normal Studio command can start without confirmation");
        std::optional<reconstruction::ClosedBrepResult> result;
        QEventLoop loop;
        const auto connection = QObject::connect(workspace, &PointCloudWorkspaceController::brepInspectionReady,
            &loop, [&](const CadReconstructionResult& completed, const QString&, bool) {
                result = completed.closedBrep;
                loop.quit();
            });
        QTimer::singleShot(30000, &loop, &QEventLoop::quit);
        reconstruct->trigger();
        if (!result) loop.exec();
        QObject::disconnect(connection);
        require(result && !result->attempts.empty() && result->solid.IsNull(),
            "the automatic planar sheet reaches the reconstruction worker and reports an open shell");
        const auto& attempt = *result->attempts.front();
        require(attempt.contourSewing && attempt.contourFaceCount == 0 && attempt.automaticPlanarFaceCount == 1 &&
                attempt.cuttingFaces.size() == 1 && !attempt.openContourEdges.empty(),
            "the worker automatically fits and checks one finite face");
        Bnd_Box bounds;
        BRepBndLib::AddOptimal(attempt.cuttingFaces.front(), bounds, false, false);
        double x0, y0, z0, x1, y1, z1;
        bounds.Get(x0, y0, z0, x1, y1, z1);
        require(x1 - x0 > 60 && x1 - x0 < 65 && y1 - y0 > 40 && y1 - y0 < 44 &&
                std::abs(z0 - 12) < 1e-5 && std::abs(z1 - 12) < 1e-5,
            "B-Rep receives the same millimetre dimensions from either source unit");
        return;
    }
    auto* circles = window.findChild<QCheckBox*>("cloudContourRecognizeCircles");
    require(circles, "circle recognition control exists");
    circles->setChecked(false);
    fit->click();
    waitForAnalysis(fitStatus);
    require(create->isEnabled(), "sketch construction accepts a clockwise polygonal hole");
    circles->setChecked(true);
    tolerance->setValue(1.2);
    require(!create->isEnabled() && boundaryInspectionRenderer(viewer)->GetActors()->GetNumberOfItems() == 4,
            "adjusted settings invalidate the previous candidate");
    fit->click();
    waitForAnalysis(fitStatus);
    require(create->isEnabled(), qPrintable(fitStatus->text()));

    auto* engineering = window.findChild<QCheckBox*>("cloudEngineeringContour");
    auto* lineCap = window.findChild<QDoubleSpinBox*>("cloudContourLineTolerance");
    auto* circleTolerance = window.findChild<QDoubleSpinBox*>("cloudContourCircleTolerance");
    require(engineering && lineCap && circleTolerance && lineCap->suffix().contains("mm") &&
            std::abs(lineCap->value()-3*standard) < .000004 &&
            std::abs(circleTolerance->value()-1.25*standard) < .000004,
            "engineering tolerances are initialized from the metric boundary spacing");
    engineering->setChecked(true);
    fit->click();
    waitForAnalysis(fitStatus);
    require(create->isEnabled() && fitStatus->text().contains(QStringLiteral("圆弧 1 段")),
            qPrintable(fitStatus->text()));

    auto* model = window.findChild<ModelingController*>();
    const auto before = model->features().size();
    create->click();
    require(model->features().size() == before + 1, "the connected contour generates one editable sketch");
    const auto sketchId = model->features().back().id;
    const auto* sketch = model->sketchParams(sketchId);
    auto* panel = window.findChild<SketchPanel*>();
    require(sketch && sketch->keepCoincidentEndpoints && panel->hasSketch()
            && std::abs(std::get<modeling::Plane3d>(sketch->plane).origin.z-12) < 1e-6,
            "the new sketch opens for editing on the measured, millimetre plane");
    const auto circle = std::find_if(sketch->entities.begin(), sketch->entities.end(),
        [](const auto& item) { return std::holds_alternative<modeling::Circle2D>(item.geometry); });
    require(circle != sketch->entities.end(), "a circular cutout is represented by its radius");
    const auto circleId = circle->id;
    const double radius = std::get<modeling::Circle2D>(circle->geometry).radius;
    panel->selectEntity(circleId);
    window.findChild<QDoubleSpinBox*>("sketchCircleRadius")->setValue(radius-1);
    require(std::abs(std::get<modeling::Circle2D>(panel->findEntity(circleId)->geometry).radius-radius+1) < .001,
            "radius edits flow through the ordinary sketch editor");
    sketch = model->sketchParams(sketchId);
    const auto arc = std::find_if(sketch->entities.begin(), sketch->entities.end(),
        [](const auto& item) { return std::holds_alternative<modeling::Arc2D>(item.geometry); });
    require(arc != sketch->entities.end(), "the fitted fillet is an analytic sketch arc");
    const auto arcId = arc->id;
    const double arcRadius = modeling::arcParameters(std::get<modeling::Arc2D>(arc->geometry))->radius;
    panel->selectEntity(arcId);
    auto* radiusField = window.findChild<QDoubleSpinBox*>("sketchArcRadius");
    require(radiusField && radiusField->isEnabled(), "the fillet radius can be edited");
    radiusField->setValue(arcRadius*.95);
    const auto adjusted = modeling::arcParameters(std::get<modeling::Arc2D>(panel->findEntity(arcId)->geometry));
    require(adjusted && std::abs(adjusted->radius-arcRadius*.95) < .001,
            "editing the radius moves the connected tangent endpoints");
    sketch = model->sketchParams(sketchId);
    const auto& first = *std::find_if(sketch->entities.begin(), sketch->entities.end(),
        [](const auto& item) { return std::holds_alternative<modeling::Line2D>(item.geometry); });
    auto line = std::get<modeling::Line2D>(first.geometry);
    line.x1 += .1; line.y1 += .1;
    require(model->editSketchEntity(sketchId, first.id, line), "move a shared contour vertex");
    std::string validation;
    require(modeling::validateSketch(*model->sketchParams(sketchId), validation), "shared endpoint edit keeps the loop closed");
    window.findChild<QLineEdit*>("extrudeDepth")->setText("5");
    window.findChild<QPushButton*>("extrudeButton")->click();
    require(model->features().size() == before + 2 && !model->bodyShape().IsNull(), "the contour extrudes through the ordinary CAD path");
    require(model->undo() && model->features().size() == before + 1 && model->redo(), "extrusion can be undone and redone");
    const auto projectPath = temp.filePath("contour-project.pcad");
    auto* project = window.findChild<ProjectController*>();
    require(project->saveTo(projectPath, error) && project->loadFrom(projectPath, error), qPrintable(error));
    const auto* reloaded = model->sketchParams(sketchId);
    require(reloaded && reloaded->keepCoincidentEndpoints && !model->bodyShape().IsNull() &&
            std::any_of(reloaded->entities.begin(), reloaded->entities.end(), [&](const auto& entity) {
                return entity.id == arcId && std::holds_alternative<modeling::Arc2D>(entity.geometry);
            }), "project round trip preserves the contour sketch, arc and extrusion");
    auto* features = window.findChild<QTreeWidget*>("featureList");
    for (int i = 0; i < features->topLevelItemCount(); ++i)
        if (features->topLevelItem(i)->text(0).toULongLong() == sketchId)
            features->setCurrentItem(features->topLevelItem(i));
    auto* edit = window.findChild<QPushButton*>("editExistingSketchButton");
    require(edit && edit->isEnabled(), "the restored sketch has a visible editing entry point");
    edit->click();
    require(panel->hasSketch() && panel->findEntity(circleId), "restored sketch reopens with its editable hole");
    window.findChild<QToolButton*>("exitSketch")->click();
}

void exportBundle(MainWindow& window,const QString& path)
{
    auto* action=window.findChild<QAction*>("exportCloudAnalysisAction");
    require(action && action->isEnabled(),"analysis export action available");
    chooseCloudFile(window,"exportCloudAnalysisAction",path);
    QElapsedTimer elapsed;elapsed.start();
    while(!action->isEnabled() && elapsed.elapsed()<60000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents,50);QThread::msleep(5);
    }
    require(action->isEnabled() && QFile::exists(QDir(path).filePath("manifest.json")),"background export published a complete bundle");
}

void verifySurfaceSettings(MainWindow& window,const QString& path)
{
    const auto original=reconstruction::loadAnalysisSettings();
    const auto oldEnvironment=qgetenv("PARAMCAD_ANALYSIS_CONFIG");
    const auto restoreEnvironment=qScopeGuard([&]{
        if(oldEnvironment.isNull())qunsetenv("PARAMCAD_ANALYSIS_CONFIG");
        else qputenv("PARAMCAD_ANALYSIS_CONFIG",oldEnvironment);
    });
    qputenv("PARAMCAD_ANALYSIS_CONFIG",path.toUtf8());
    const auto write=[&] {
        QFile file(path);require(file.open(QIODevice::WriteOnly),"create isolated analysis settings");
        file.write(QByteArray::fromStdString(reconstruction::serializeAnalysisSettings(original)));
    };
    write();auto* viewer=window.findChild<VTKViewer*>();const auto revision=viewer->pointCloudDocument()->revision();
    window.findChild<QAction*>("hyperparametersAction")->trigger();
    auto* dialog=window.findChild<QDialog*>("hyperparameterSettingsDialog");require(dialog,"hyperparameter dialog opened");
    dialog->setAttribute(Qt::WA_DontShowOnScreen);
    auto* minimum=dialog->findChild<QSpinBox*>("minimum_surface_points");
    require(minimum && dialog->findChild<QLineEdit*>("hole_density_ratio")
        && dialog->findChild<QLineEdit*>("boundary_dominance_ratio"),"new surface parameters are editable in the existing panel");
    minimum->setValue(101);
    dialog->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Save)->click();
    require(reconstruction::loadAnalysisSettings().meshing.minimumSurfacePoints==101,"panel saves the surface support minimum");
    require(viewer->availablePointCloudSurfaces().empty(),"saving parameters refreshes current surface meshes");
    require(viewer->pointCloudDocument()->revision()==revision,"parameter refresh preserves annotations and observations");
    write();viewer->refreshPointCloudSurfaceSettings();
    require(viewer->availablePointCloudSurfaces().size()==6,"restored parameters recover six supported box faces");
}

int exportCloud(const QString& path,const QString& annotations,const QString& output)
{
    MainWindow window;window.setAttribute(Qt::WA_DontShowOnScreen);window.show();QCoreApplication::processEvents();
    auto* document=window.findChild<VTKViewer*>()->pointCloudDocument();QString error;
    require(document->load(path,error),qPrintable(error));
    require(document->loadAnnotations(annotations,error),qPrintable(error));
    exportBundle(window,output);window.close();return 0;
}

// Optional real-cloud visual check; normal CTest runs use only small fixtures.
int previewCloud(const QString& path, const QString& output)
{
    require(QDir().mkpath(output),"create surface preview output directory");
    MainWindow window;window.setAttribute(Qt::WA_DontShowOnScreen);window.resize(1500,1000);window.show();
    QCoreApplication::processEvents();
    auto* viewer=window.findChild<VTKViewer*>();auto* document=viewer->pointCloudDocument();
    QString error;require(document->load(path,error),qPrintable(error));
    viewer->resetCameraToPointCloud();
    auto* status=window.findChild<QLabel*>("pointCloudRelationStatus");
    auto* autoSurfaces=window.findChild<QCheckBox*>("automaticCloudSurfaceDisplay");
    QElapsedTimer timer;timer.start();
    const auto annotations=QDir(output).filePath("annotations.json");
    const bool cached=QFile::exists(annotations);
    if(cached)require(document->loadAnnotations(annotations,error),qPrintable(error));
    else {
        window.findChild<QAction*>("analyzeCadSurfacesAction")->trigger();
        waitForAnalysis(status,180000);
    }
    require(!viewer->displayedPointCloudSurfaces().empty(),qPrintable(status->text()));
    const auto elapsed=timer.elapsed();
    const auto revision=document->revision();
    auto* pages=window.findChild<QTabWidget*>("pointCloudPages");pages->setCurrentIndex(0);
    document->clearSelection();QCoreApplication::processEvents();
    require(viewer->captureViewport(QDir(output).filePath("surfaces.png")),"capture real-cloud surfaces");
    require(window.grab().save(QDir(output).filePath("collections.png")),"capture real-cloud collection UI");
    const int surfaces=int(viewer->displayedPointCloudSurfaces().size());
    QElapsedTimer meshing;meshing.start();
    const auto display=meshPointCloudSurfaces(document->selection());
    qint64 triangles=0,coveredPoints=0,components=0,checkedDomains=0,rejectedDomains=0;
    for(const auto& family:display.planeSupportChecks)for(const auto& check:family.second) {
        ++checkedDomains;rejectedDomains+=check.rejected;
    }
    std::set<QByteArray> equations;
    int smallCollections=0;
    for(const auto& region:document->selection().regions()) {
        equations.insert(region.geometry.toUtf8()+QJsonDocument(region.parameters).toJson(QJsonDocument::Compact));
        smallCollections+=document->selection().regionPointCount(region.id)<20;
    }
    std::vector<unsigned char> covered(document->sourceCloud().positions.size(),0);
    for(const auto& entry:display.meshes) {
        triangles+=qint64(entry.second.triangles.size());
        components+=qint64(surfaceMeshComponentCount(entry.second));
        for(auto id:entry.second.coveredPointIds)if(id>=0 && size_t(id)<covered.size())covered[size_t(id)]=1;
    }
    for(auto value:covered)coveredPoints+=value!=0;
    const auto meshingElapsed=meshing.elapsed();
    if(!display.meshes.empty()) {
        const auto& first=*std::max_element(display.meshes.begin(),display.meshes.end(),[](const auto& a,const auto& b) {
            return a.second.triangles.size()<b.second.triangles.size();
        });
        document->selectRegion(first.first);QCoreApplication::processEvents();
        require(viewer->captureViewport(QDir(output).filePath("highlight.png")),"capture full-face highlight on real observations");
        document->clearSelection();
    }
    require(document->saveAnnotations(annotations,error),"save real-cloud fitted collection evidence");
    autoSurfaces->setChecked(false);QCoreApplication::processEvents();
    require(viewer->captureViewport(QDir(output).filePath("points.png")),"capture matching source-point view");
    require(document->revision()==revision,"real-cloud display toggle preserves observations");
    QFile report(QDir(output).filePath("report.json"));require(report.open(QIODevice::WriteOnly),"write preview report");
    const QJsonObject summary{{"source",path},{"points",document->pointCount()},
        {"collections",int(document->selection().regions().size())},{"distinct_surface_parameters",int(equations.size())},
        {"collections_below_20_points",smallCollections},{"rendered_surfaces",surfaces},
        {"rendered_triangles",triangles},{"rendered_components",components},{"surface_covered_points",coveredPoints},
        {"checked_plane_domains",checkedDomains},{"rejected_plane_domains",rejectedDomains},
        {"points_kept_visible",document->pointCount()-coveredPoints},{"meshing_verification_ms",meshingElapsed},
        {"analysis_and_display_ms",elapsed},{"reused_annotations",cached},{"status",status->text()}};
    report.write(QJsonDocument(summary).toJson());
    std::cout<<QJsonDocument(summary).toJson(QJsonDocument::Compact).constData()<<std::endl;
    window.close();return 0;
}

int previewBoundaries(const QString& path, const QString& annotations, const QString& output)
{
    require(QDir().mkpath(output), "create boundary preview output directory");
    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    window.resize(1500, 1000);
    window.show();
    QCoreApplication::processEvents();
    auto* viewer = window.findChild<VTKViewer*>();
    auto* document = viewer->pointCloudDocument();
    QString error;
    require(document->load(path, error), qPrintable(error));
    QFile snapshot(annotations);
    require(snapshot.open(QIODevice::ReadOnly), "open previously fitted face annotations");
    require(document->restoreAutomaticAnnotations(QJsonDocument::fromJson(snapshot.readAll()).object(), error),
            qPrintable(error));
    auto* tree = window.findChild<QTreeWidget*>("pointCloudRelationshipTree");
    for (const auto& name : {QStringLiteral("Plane 1"), QStringLiteral("Plane 4")}) {
        const auto& regions = document->selection().regions();
        const auto region = std::find_if(regions.begin(), regions.end(), [&](const auto& item) { return item.name == name; });
        require(region != regions.end(), "requested fitted plane is in Sets");
        contextAction(tree, findNode(tree, 1, region->id), "inspectCloudRegionBoundaryAction");
        auto* summary = window.findChild<QLabel*>("cloudBoundarySummary");
        auto* renderer = boundaryInspectionRenderer(viewer);
        require(summary->text().startsWith(name) && renderer && renderer->GetActiveCamera()->GetParallelProjection(),
                "requested plane opens in the isolated orthographic view");
        require(window.findChild<QCheckBox*>("cloudBoundaryOuterRings")->isEnabled(), "requested plane has an outer ring");
        window.findChild<QCheckBox*>("cloudBoundaryPoints")->setChecked(false);
        QCoreApplication::processEvents();
        require(viewer->captureViewport(QDir(output).filePath(name + ".png")), "capture fitted surface and its rings");
        std::cout << qPrintable(summary->text()) << std::endl;
        window.findChild<QPushButton*>("closeCloudBoundaryInspection")->click();
    }
    return 0;
}

int compareContourClosure(const QString& path, const QString& annotations, int regionId, const QString& output)
{
    QJsonObject stepInspection;
    const auto trial = [&](bool confirmed) {
        MainWindow window;
        window.setAttribute(Qt::WA_DontShowOnScreen);
        window.show();
        QCoreApplication::processEvents();
        auto* workspace = window.findChild<PointCloudWorkspaceController*>();
        auto* panel = window.findChild<PointCloudRelationsPanel*>();
        auto* document = window.findChild<VTKViewer*>()->pointCloudDocument();
        QString error;
        require(document->load(path, error), qPrintable(error));
        QFile snapshot(annotations);
        require(snapshot.open(QIODevice::ReadOnly) &&
            document->restoreAutomaticAnnotations(QJsonDocument::fromJson(snapshot.readAll()).object(), error), qPrintable(error));
        if (confirmed) {
            emit panel->boundaryInspectionRequested(regionId);
            auto* fit = window.findChild<QPushButton*>("fitCloudContour");
            auto* confirm = window.findChild<QPushButton*>("confirmCloudContourForBrep");
            auto* status = window.findChild<QLabel*>("cloudContourStatus");
            require(fit->isEnabled() && boundaryInspectionRenderer(window.findChild<VTKViewer*>()), "open comparison contour");
            fit->click();
            waitForAnalysis(status);
            require(confirm->isEnabled(), qPrintable(status->text()));
            confirm->click();
            require(confirm->isChecked(), "confirm fitted boundary for the comparison trial");
            stepInspection = inspectConfirmedContourSteps(window, false);
        }
        std::optional<CadReconstructionResult> result;
        QEventLoop loop;
        QObject::connect(workspace, &PointCloudWorkspaceController::brepInspectionReady, &loop,
            [&](const CadReconstructionResult& completed, const QString&, bool) { result = completed; loop.quit(); });
        QTimer::singleShot(120000, &loop, &QEventLoop::quit);
        window.findChild<QAction*>("reconstructCadAction")->trigger();
        if (!result) loop.exec();
        require(result && result->closedBrep, "receive B-Rep comparison diagnostics");
        return *result;
    };
    const auto baseline = trial(false);
    const auto previewConfirmed = trial(true);
    require(!baseline.closedBrep->attempts.empty() && !previewConfirmed.closedBrep->attempts.empty(),
        "the comparison has reconstruction attempts");
    const auto& attempted = previewConfirmed.closedBrep->attempts.front();
    const auto& original = baseline.closedBrep->attempts.front();
    const auto contourCount = attempted->automaticPlanarFaceCount;
    require(attempted->contourSewing && contourCount > 0 && original->automaticPlanarFaceCount == contourCount &&
        attempted->contourFaceCount == 0 && original->contourFaceCount == 0 &&
        original->sewnContourEdgeCount == attempted->sewnContourEdgeCount,
        "the same automatic contours are used with or without confirmation in the preview");
    std::size_t inputWires = 0;
    for (std::size_t i = 0; i < contourCount; ++i) {
        for (TopExp_Explorer loops(attempted->cuttingFaces.at(i), TopAbs_WIRE); loops.More(); loops.Next()) ++inputWires;
    }
    const auto maximumBoundaryDeviation = [&](const TopoDS_Solid& solid) -> QJsonValue {
        if (solid.IsNull()) return QJsonValue::Null;
        BRep_Builder builder;
        TopoDS_Compound edges;
        builder.MakeCompound(edges);
        for (TopExp_Explorer it(solid, TopAbs_EDGE); it.More(); it.Next()) builder.Add(edges, it.Current());
        BRepExtrema_DistShapeShape distance;
        distance.LoadS2(edges);
        double maximum = 0;
        for (std::size_t i = 0; i < contourCount; ++i) {
            for (TopExp_Explorer it(attempted->cuttingFaces.at(i), TopAbs_EDGE); it.More(); it.Next()) {
                const BRepAdaptor_Curve edge(TopoDS::Edge(it.Current()));
                for (int j = 0; j <= 16; ++j) {
                    const auto t = edge.FirstParameter() + (edge.LastParameter() - edge.FirstParameter()) * j / 16.;
                    distance.LoadS1(BRepBuilderAPI_MakeVertex(edge.Value(t)).Vertex());
                    if (!distance.Perform()) return QJsonValue::Null;
                    maximum = std::max(maximum, distance.Value());
                }
            }
        }
        return maximum;
    };
    const auto report = [&](const CadReconstructionResult& result) {
        return QJsonObject{{"closed", !result.closedBrep->solid.IsNull()}, {"error", result.error},
            {"maximum_sampled_contour_edge_deviation_mm", maximumBoundaryDeviation(result.closedBrep->solid)},
            {"brep", closedBrepReport(*result.closedBrep, true)}};
    };
    QFile file(output);
    require(file.open(QIODevice::WriteOnly), "write contour comparison report");
    const auto json = QJsonDocument(QJsonObject{{"cloud", path}, {"annotations", annotations}, {"patch_id", regionId},
        {"contour_source", "automatic engineering contours"},
        {"input_points", qint64(previewConfirmed.preprocessing.inputPointCount)},
        {"contour_outer_ring_count", qint64(contourCount)},
        {"contour_inner_ring_count", qint64(inputWires - contourCount)},
        {"baseline", report(baseline)}, {"confirmed_contour", report(previewConfirmed)},
        {"step_inspection", stepInspection}}).toJson();
    require(file.write(json) == json.size(), "save contour comparison report");
    return 0;
}
}

int main(int argc, char** argv)
{
    QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
    QApplication application(argc, argv);
    try {
        if(argc==5 && QString::fromLocal8Bit(argv[1])=="--analysis-export")
            return exportCloud(QString::fromLocal8Bit(argv[2]),QString::fromLocal8Bit(argv[3]),QString::fromLocal8Bit(argv[4]));
        if(argc==4 && QString::fromLocal8Bit(argv[1])=="--surface-preview")
            return previewCloud(QString::fromLocal8Bit(argv[2]),QString::fromLocal8Bit(argv[3]));
        if(argc==5 && QString::fromLocal8Bit(argv[1])=="--boundary-preview")
            return previewBoundaries(QString::fromLocal8Bit(argv[2]),QString::fromLocal8Bit(argv[3]),QString::fromLocal8Bit(argv[4]));
        if (argc == 4 && QString::fromLocal8Bit(argv[1]) == "--probe-automatic-brep-steps")
            return probeAutomaticBrepSteps(QString::fromLocal8Bit(argv[2]), QString::fromLocal8Bit(argv[3]));
        if (argc == 6 && QString::fromLocal8Bit(argv[1]) == "--compare-contour-brep")
            return compareContourClosure(QString::fromLocal8Bit(argv[2]), QString::fromLocal8Bit(argv[3]),
                QString::fromLocal8Bit(argv[4]).toInt(), QString::fromLocal8Bit(argv[5]));
        if(argc==5 && QString::fromLocal8Bit(argv[1])=="--face-photo-preview")
            return previewFacePhotos(QString::fromLocal8Bit(argv[2]),QString::fromLocal8Bit(argv[3]),QString::fromLocal8Bit(argv[4]));
        QTemporaryDir temp;
        require(temp.isValid(), "temporary directory");
        if (argc == 2 && QString::fromLocal8Bit(argv[1]) == "--prepared-face-photo-smoke") {
            MainWindow window;
            window.setAttribute(Qt::WA_DontShowOnScreen);
            window.show();
            application.processEvents();
            verifyContourWorkflow(window, window.findChild<VTKViewer*>(), temp, ContourWorkflow::PhotoEvidence);
            return 0;
        }
        if (argc == 2 && QString::fromLocal8Bit(argv[1]) == "--confirmed-contour-smoke") {
            for (const auto workflow : {ContourWorkflow::BrepMeters, ContourWorkflow::BrepMillimeters}) {
                MainWindow window;
                window.setAttribute(Qt::WA_DontShowOnScreen);
                window.show();
                application.processEvents();
                verifyContourWorkflow(window, window.findChild<VTKViewer*>(), temp, workflow);
            }
            MainWindow window;
            window.setAttribute(Qt::WA_DontShowOnScreen);
            window.show();
            application.processEvents();
            verifyAutomaticBrepSteps(window, temp);
            verifyBrepEdgeFusionView();
            return 0;
        }
        QFile ply(temp.filePath("cloud.ply"));
        require(ply.open(QIODevice::WriteOnly), "create cloud fixture");
        ply.write("ply\nformat ascii 1.0\nelement vertex 7\nproperty float x\n"
                  "property float y\nproperty float z\nend_header\n"
                  "0 0 0\n1 0 0\n2 0 0\n3 0 0\n-3 -3 -3\n3 3 3\n0 0 2\n");
        ply.close();
        MainWindow window;
        // Initialize a real Qt/VTK rendering surface without covering the user's
        // desktop or taking keyboard focus during automated verification.
        window.setAttribute(Qt::WA_DontShowOnScreen);
        window.show();
        application.processEvents();
        verifyCacheCleanup(window, temp);
        auto* viewer = window.findChild<VTKViewer*>();
        auto* panel = window.findChild<PointCloudPanel*>();
        auto* junctions = panel ? panel->findChild<QWidget*>("planarJunctionPanel") : nullptr;
        require(viewer && junctions && junctions->isEnabled() && !panel->findChild<QComboBox*>("pointCloudSelectionMode"),
                "bundle inspection is available with no cloud and no point-selection controls");
        auto* document = window.findChild<PointCloudDocument*>();
        require(document && document == viewer->pointCloudDocument(),
                "composition root supplies one document to the viewport and workspace");
        QString error;
        require(viewer->pointCloudDocument()->load(ply.fileName(), error), "load cloud into viewport");
        viewer->resetCameraToPointCloud();
        viewer->setStandardView(CameraController::StandardView::Top);
        application.processEvents();
        auto* relationships = panel->relationsPanel();
        auto* pages = panel->findChild<QTabWidget*>("pointCloudPages");
        auto* tree = panel->findChild<QTreeWidget*>("pointCloudRelationshipTree");
        auto* relationTree = panel->findChild<QTreeWidget*>("cloudRelationsTree");
        auto* property = window.findChild<PropertyPanel*>();
        auto* cadDock = window.findChild<QDockWidget*>("modelingDock");
        require(relationships && pages && tree && relationTree, "collection and relationship controls available");
        require(property->isAncestorOf(relationships) && pages->count() == 5
                && pages->tabText(0) == "集合" && pages->tabText(1) == "关系"
                && pages->tabText(2) == "照片" && pages->tabText(3) == "设置"
                && pages->tabText(4) == "交线与边界" && pages->widget(4)->isAncestorOf(junctions),
                "all point-cloud pages belong to Properties");
        require(!window.findChild<QTabWidget*>("structureTabs") && !cadDock->isAncestorOf(relationships),
                "left CAD dock contains no duplicate point-cloud panel");
        pages->setCurrentIndex(0);
        pick(viewer, 1, 0, 0);
        pick(viewer, 3, 0, 0, true);
        require(document->selection().selected().empty(), "raw observations are no longer picked by viewport clicks");
        document->select({0, 1, 2, 3});
        createCollection(relationships, "cuboid");
        require(viewer->pointCloudDocument()->selection().regions().size() == 1
                && viewer->pointCloudDocument()->selection().regionPointCount(1) == 4, "panel assigns cuboid group");
        const auto cameraBefore = viewer->cameraParameters();
        auto* interactor = viewer->renderWindow()->GetInteractor();
        const int* size = viewer->renderWindow()->GetSize();
        interactor->SetEventInformation(size[0] / 2, size[1] / 2);
        interactor->MiddleButtonPressEvent();
        interactor->SetEventInformation(size[0] / 2 + 40, size[1] / 2 + 20);
        interactor->MouseMoveEvent();
        interactor->MiddleButtonReleaseEvent();
        const auto cameraRotated = viewer->cameraParameters();
        require(changed(cameraRotated.position, cameraBefore.position), "middle drag rotates the cloud camera");
        interactor->SetEventInformation(size[0] / 2, size[1] / 2);
        interactor->RightButtonPressEvent();
        interactor->SetEventInformation(size[0] / 2 + 40, size[1] / 2 + 20);
        interactor->MouseMoveEvent();
        interactor->RightButtonReleaseEvent();
        require(changed(viewer->cameraParameters().target, cameraRotated.target), "right drag pans the cloud camera");
        if (argc > 1) {
            require(window.grab().save(QString::fromLocal8Bit(argv[1])), "save UI preview");
        }

        const auto photo = temp.filePath("capture.png");
        require(viewer->captureImage(photo, 640, 480) && !QImage(photo).isNull(), "capture the cloud viewport");
        require(viewer->pointCloudDocument()->saveAnnotations(temp.filePath("regions.json"), error), "save viewer annotations");
        require(viewer->pointCloudDocument()->loadAnnotations(temp.filePath("regions.json"), error), "reload viewer annotations");
        require(findNode(tree, 1, 1), "loaded groups refresh the single collection tree");
        require(viewer->pointCloudDocument()->load(ply.fileName(), error), "replace cloud");
        require(viewer->pointCloudDocument()->selection().regions().empty()
            && viewer->pointCloudDocument()->selection().selected().empty() && !findNode(tree,1,1),
            "replacing cloud resets annotations, selection and region controls");

        viewer->pointCloudDocument()->selectPoint(0); viewer->pointCloudDocument()->assignRegion("plane","顶面",0);
        viewer->pointCloudDocument()->selectPoint(1); viewer->pointCloudDocument()->assignRegion("plane","顶面",1);
        viewer->pointCloudDocument()->selectPoint(2); viewer->pointCloudDocument()->assignRegion("plane","侧面",0);
        viewer->pointCloudDocument()->selectPoint(3); viewer->pointCloudDocument()->assignRegion("plane","侧面",2);
        const int relation = viewer->pointCloudDocument()->setRelation(0,1,2,"perpendicular");
        require(relation && findNode(relationTree,2,relation), "relation is visible in Properties relationship tree");
        auto* collectionFilter = panel->findChild<QLineEdit*>("cloudCollectionFilter");
        auto* relationFilter = panel->findChild<QLineEdit*>("cloudRelationFilter");
        require(collectionFilter && relationFilter, "each list exposes its own search");
        collectionFilter->setText("不存在的集合");
        require(findNode(tree,1,1)->isHidden() && !findNode(relationTree,2,relation)->isHidden(),
            "collection search does not hide relationships on another page");
        collectionFilter->clear();
        relationFilter->setText("不存在的关系");
        require(findNode(relationTree,2,relation)->isHidden() && !findNode(tree,1,1)->isHidden(),
            "relationship search does not hide collections on another page");
        relationFilter->clear();
        relationTree->setCurrentItem(findNode(relationTree,2,relation));
        require(viewer->pointCloudDocument()->selection().selected() == std::vector<vtkIdType>({0,1,2,3}), "clicking relationship highlights both point collections");
        auto* undo = window.findChild<QAction*>("undoCloudEditAction");
        contextAction(relationTree, findNode(relationTree,2,relation), "removeCloudRelationAction");
        require(viewer->pointCloudDocument()->selection().relations().empty() && viewer->pointCloudDocument()->pointCount() == 7,
            "delete relationship preserves collections and observations");
        undo->trigger();
        require(viewer->pointCloudDocument()->selection().relation(relation), "left undo restores relationship");
        tree->setCurrentItem(findNode(tree,1,1));
        require(viewer->pointCloudDocument()->selection().selected() == std::vector<vtkIdType>({0,1}), "collection click highlights source points");
        auto* points = findNode(tree,3,1); require(points,"point list exists"); points->setExpanded(true);
        require(points->childCount() == 2 && findNode(tree,4,0), "source point list loads lazily with stable IDs");
        contextAction(tree, findNode(tree,1,1), "deleteRegionPointsAction");
        require(viewer->pointCloudDocument()->pointCount() == 5 && viewer->pointCloudDocument()->workingCloud().positions.size() == 5,
            "left collection point deletion reaches rendering and CAD working input");
        undo->trigger(); require(viewer->pointCloudDocument()->pointCount() == 7, "left undo restores removed points");
        tree->setCurrentItem(findNode(tree,1,1));
        contextAction(tree, findNode(tree,1,1), "removePointCollectionAction");
        require(!viewer->pointCloudDocument()->selection().region(1) && viewer->pointCloudDocument()->pointCount() == 7,
            "remove collection unassigns instead of deleting source points");
        undo->trigger();
        document->selectPoint(4);
        contextAction(tree, findNode(tree,1,1), "appendCloudSelectionAction");
        require(document->selection().regionPointCount(1) == 3
                && document->selection().memberships()[4] == 1
                && document->selection().selected() == std::vector<vtkIdType>{4},
                "right-click append preserves the picked 3D point instead of selecting the whole target");
        undo->trigger();
        document->selectPoint(4);
        contextAction(tree, findNode(tree,1,1), "replaceCloudCollectionAction");
        require(document->selection().regionPoints(1) == std::vector<vtkIdType>{4}
                && document->selection().memberships()[0] == 0,
                "right-click replacement uses the current picked point and releases old members");
        undo->trigger();
        contextAction(tree, findNode(tree,1,1), "editPointCollectionAction", "重命名的顶面");
        require(document->selection().region(1)->name == "重命名的顶面"
                && tree->currentItem()->data(0,Qt::UserRole+1).toInt() == 1,
                "collection rename keeps the editing target by original collection ID");
        undo->trigger();
        document->selectPoint(1);
        window.findChild<QAction*>("deleteSelectedCloudPointsAction")->trigger();
        viewer->resetCameraToPointCloud(); viewer->setStandardView(CameraController::StandardView::Top);
        pick(viewer,1,0,0);
        require(viewer->pointCloudDocument()->selection().selected().empty(), "VTK picking excludes deleted vertices even when original IDs are retained");
        undo->trigger(); require(viewer->pointCloudDocument()->pointCount() == 7,"undo selected point deletion");

        // Run the real asynchronous controller on a closed six-face fixture.
        QFile box(temp.filePath("box.ply")); require(box.open(QIODevice::WriteOnly),"create face fixture");
        box.write("ply\nformat ascii 1.0\nelement vertex 600\nproperty float x\nproperty float y\nproperty float z\n"
                  "property float nx\nproperty float ny\nproperty float nz\nend_header\n");
        for (int axis=0;axis<3;++axis) for (float sign : {-1.0F,1.0F}) for(int i=0;i<10;++i) for(int j=0;j<10;++j) {
            float p[3]{},n[3]{}; p[axis]=3*sign; n[axis]=sign;
            p[(axis+1)%3]=-3+(i+0.5F)*0.6F; p[(axis+2)%3]=-3+(j+0.5F)*0.6F;
            const auto line = QStringLiteral("%1 %2 %3 %4 %5 %6\n").arg(p[0]).arg(p[1]).arg(p[2]).arg(n[0]).arg(n[1]).arg(n[2]);
            box.write(line.toUtf8());
        }
        box.close(); require(viewer->pointCloudDocument()->load(box.fileName(),error),"load analysis fixture");
        auto* detect = window.findChild<QAction*>("analyzeCadSurfacesAction");
        auto* status = window.findChild<QLabel*>("pointCloudRelationStatus");
        detect->trigger();
        viewer->pointCloudDocument()->selectPoint(0); viewer->pointCloudDocument()->assignRegion("plane","用户编辑",0);
        waitForAnalysis(status);
        require(status->text().contains("未应用") && viewer->pointCloudDocument()->selection().regions().size()==1,
            "concurrent user edits prevent stale background evidence from overwriting work");
        undo->trigger(); detect->trigger(); waitForAnalysis(status);
        require(viewer->pointCloudDocument()->selection().regions().size()==6 && !viewer->pointCloudDocument()->selection().relations().empty(),
            "background detection publishes fitted faces, original memberships and relationships to window");
        auto* relationList = relationTree->topLevelItem(0);
        int parallelGroups = 0, perpendicularGroups = 0;
        QTreeWidgetItem* perpendicular = nullptr;
        for (int i = 0; i < relationList->childCount(); ++i) {
            auto* item = relationList->child(i);
            if (item->text(1) == QStringLiteral("平行集合")) {
                ++parallelGroups;
                require(item->text(2) == "1" && item->childCount() == 0, "parallel evidence is collapsed");
            } else if (item->text(1) == QStringLiteral("垂直方向组")) {
                ++perpendicularGroups;
                perpendicular = item;
                require(item->text(2) == "4" && item->childCount() == 0, "four orthogonal pairs share one lazy row");
            }
        }
        require(parallelGroups == 3 && perpendicularGroups == 3, "six box faces yield three directions and three perpendicular links");
        relationTree->setCurrentItem(perpendicular);
        require(document->selection().selected().size() == 400, "clicking a perpendicular group highlights its recorded endpoints");
        perpendicular->setExpanded(true);
        require(perpendicular->childCount() == 4, "expanding a group exposes the original evidence pairs");
        auto* originalPair = perpendicular->child(0);
        const int originalId = originalPair->data(0, Qt::UserRole + 1).toInt();
        require(document->selection().relation(originalId), "expanded pairs retain their editable identities");
        relationTree->setCurrentItem(originalPair);
        require(document->selection().selected().size() == 200, "clicking a pair highlights only its own endpoints");
        document->clearSelection();
        auto* autoSurfaces = window.findChild<QCheckBox*>("automaticCloudSurfaceDisplay");
        require(autoSurfaces && autoSurfaces->isChecked() && viewer->displayedPointCloudSurfaces().size()==6,
                "point-cloud settings default to rendering detected faces");
        const auto displayRevision = document->revision();
        const auto displayRegion = document->selection().regions().front().id;
        autoSurfaces->setChecked(false);
        require(viewer->displayedPointCloudSurfaces().empty(),"automatic surface toggle restores point display");
        contextAction(tree, findNode(tree,1,displayRegion), "showCloudRegionSurfaceAction");
        require(viewer->displayedPointCloudSurfaces()==std::set<int>{displayRegion},"right-click can display one surface with automatic mode off");
        autoSurfaces->setChecked(true);
        require(viewer->displayedPointCloudSurfaces().size()==6,"automatic mode displays other fitted collections");
        contextAction(tree, findNode(tree,1,displayRegion), "showCloudRegionPointsAction");
        require(viewer->displayedPointCloudSurfaces().size()==5 && !viewer->displayedPointCloudSurfaces().count(displayRegion),
                "right-click restores just the targeted collection to points");
        contextAction(tree, findNode(tree,1,displayRegion), "showCloudRegionSurfaceAction");
        require(document->revision()==displayRevision,"display settings do not alter cloud annotations or trigger reconstruction");
        auto* cutoff = window.findChild<QSlider*>("cloudConfidenceCutoff");
        require(cutoff, "advanced options expose the confidence cutoff slider");
        const auto surfacesBeforeCutoff = viewer->displayedPointCloudSurfaces();
        cutoff->setValue(100);
        cutoff->sliderReleased();
        std::set<int> expectedSurfaces;
        for (int id : viewer->availablePointCloudSurfaces()) {
            const auto* region = document->selection().region(id);
            if (region && region->confidence >= 1.0) expectedSurfaces.insert(id);
        }
        require(viewer->displayedPointCloudSurfaces() == expectedSurfaces,
                "releasing the cutoff hides surfaces whose confidence is below the threshold");
        cutoff->setValue(0);
        cutoff->sliderReleased();
        require(viewer->displayedPointCloudSurfaces() == surfacesBeforeCutoff,
                "clearing the cutoff restores the displayed surfaces");
        const auto cameraBeforeBoundary = viewer->cameraParameters();
        contextAction(tree, findNode(tree, 1, displayRegion), "inspectCloudRegionBoundaryAction");
        auto* boundaryPage = window.findChild<QWidget*>("cloudBoundaryPage");
        auto* inspection = boundaryInspectionRenderer(viewer);
        require(pages->currentWidget() == boundaryPage && inspection && inspection->GetActiveCamera()->GetParallelProjection(),
                "Sets boundary action opens orthographic inspection in the combined page");
        require(inspection->GetActors()->GetNumberOfItems() == 4,
                "the isolated view contains only the selected plane's display layers");
        auto* boundaryPoints = window.findChild<QCheckBox*>("cloudBoundaryPoints");
        auto* actors = inspection->GetActors();
        actors->InitTraversal();
        auto* observedPoints = actors->GetNextActor();
        require(boundaryPoints->isChecked() && observedPoints->GetVisibility(),
                "the selected plane's observations are visible by default");
        boundaryPoints->setChecked(false);
        require(!observedPoints->GetVisibility(), "Boundary tab controls point visibility");
        boundaryPoints->setChecked(true);
        window.findChild<QPushButton*>("closeCloudBoundaryInspection")->click();
        require(pages->currentWidget() == boundaryPage && junctions->isVisible() &&
                viewer->cameraParameters().parallelProjection == cameraBeforeBoundary.parallelProjection &&
                !changed(viewer->cameraParameters().position, cameraBeforeBoundary.position) &&
                document->revision() == displayRevision, "leaving inspection restores the original scene and camera");
        viewer->resetCameraToPointCloud();viewer->setStandardView(CameraController::StandardView::Top);
        const int frontRegion=document->selection().memberships()[500];
        const int backRegion=document->selection().memberships()[400];
        require(frontRegion!=backRegion,"opposing faces have independent collection IDs");
        auto* selectionSummary=window.findChild<QLabel*>("pointCloudSelectionSummary");
        require(selectionSummary,"selection summary is available in the point-cloud panel");
        // The ray lies between samples and intersects two surfaces. Its first
        // triangle selects the full face, even without a nearby rendered point.
        pick(viewer,0,0,3);
        require(document->selection().selected()==document->selection().regionPoints(frontRegion),
                "ray picking selects the nearest whole face between source points");
        require(selectionSummary->text().contains(document->selection().region(frontRegion)->name),
                "surface click displays the picked face name alongside the selected point count");
        pick(viewer,0,0,3,true);
        require(document->selection().selected().empty(),"Ctrl clicking a selected face toggles it off");
        require(!selectionSummary->text().contains(document->selection().region(frontRegion)->name),
                "deselecting the face clears its name from the selection summary");
        viewer->setPointCloudRegionSurface(frontRegion,false);
        pick(viewer,0,0,-3);
        require(document->selection().selected()==document->selection().regionPoints(backRegion),
                "hidden surface cannot intercept the next visible face along the ray");
        require(selectionSummary->text().contains(document->selection().region(backRegion)->name)
                && !selectionSummary->text().contains(document->selection().region(frontRegion)->name),
                "picking another face updates the displayed name");
        viewer->setPointCloudRegionSurface(frontRegion,true);
        pick(viewer,0,0,3,true);
        require(document->selection().selected().size()==200,"Ctrl clicking adds the nearest face to the current selection");
        require(selectionSummary->text().contains(document->selection().region(frontRegion)->name),
                "the last clicked face is named even when another face is also selected");
        pick(viewer,30,30,3);
        require(document->selection().selected().empty(),"clicking empty space clears face selection");
        require(document->revision()==displayRevision,"face picking does not edit fitted evidence");
        const auto annotationPath = temp.filePath("workspace-annotations.json");
        chooseCloudFile(window, "saveCloudAnnotationsAction", annotationPath);
        require(QFile::exists(annotationPath), "More menu saves cloud annotation JSON");
        document->removeRegion(document->selection().regions().front().id);
        chooseCloudFile(window, "loadCloudAnnotationsAction", annotationPath);
        require(document->selection().regions().size() == 6,
                "More menu restores fitted collections from matching original cloud");
        verifySurfaceSettings(window,temp.filePath("analysis-settings.conf"));
        const auto analysisRevision=document->revision();
        const auto bundlePath=temp.filePath("snapshot.pcad-analysis");exportBundle(window,bundlePath);
        QFile manifest(QDir(bundlePath).filePath("manifest.json"));require(manifest.open(QIODevice::ReadOnly),"read exported manifest");
        const auto bundle=QJsonDocument::fromJson(manifest.readAll()).object();
        require(bundle["surface_count"].toInt()==6 && bundle["source"].toObject()["point_count"].toInt()==600,
                "UI exports recognized faces and original observations together");
        require(document->revision()==analysisRevision,"export preserves document state");
        const auto exportedPath = temp.filePath("working-cloud.ply");
        chooseCloudFile(window, "exportWorkingCloudAction", exportedPath);
        PlyCloud exported;
        require(PlyReader::read(exportedPath, exported, error)
                && exported.positions.size() == 600
                && QFile::exists(temp.filePath("working-cloud.json")),
                "More menu exports working observations with unit sidecar");
        viewer->resetCameraToPointCloud(); application.processEvents();
        auto* firstFace = findNode(tree,1,viewer->pointCloudDocument()->selection().regions().front().id);
        firstFace->setExpanded(true); tree->setCurrentItem(firstFace);
        pages->setCurrentWidget(tree->parentWidget());
        if(argc>1) require(window.grab().save(QString::fromLocal8Bit(argv[1])),"save relationship UI preview");
        // Voxel downsampling has its own spacing and trigger, caches each scale
        // beside the source, and switches the active cloud when it finishes.
        auto* spacing = window.findChild<QComboBox*>("downsampleSpacing");
        auto* downsample = window.findChild<QPushButton*>("downsampleRunButton");
        require(spacing && downsample && downsample->isEnabled(),
                "downsample controls are usable with a loaded cloud");
        const QString originalPath = document->sourcePath();
        const int originalCount = document->pointCount();
        spacing->setCurrentText(QStringLiteral("1"));
        downsample->click();
        require(document->sourcePath() == originalPath && !downsample->isEnabled(),
                "fusion runs in the background before a revision-checked commit");
        QElapsedTimer fusion;fusion.start();
        while (!downsample->isEnabled() && fusion.elapsed()<30000) {
            QCoreApplication::processEvents(QEventLoop::AllEvents,50);QThread::msleep(5);
        }
        require(downsample->isEnabled(),"background fusion finished within deadline");
        require(document->sourcePath() != originalPath && document->pointCount() > 0
                    && document->pointCount() < originalCount,
                "downsampling reduces the cloud and switches the active file");
        const QString cached = QFileInfo(originalPath).absolutePath()
            + QStringLiteral("/downsampled/box_1mm.ply");
        require(QFile::exists(cached), "downsampled cloud is cached beside its source");
        require(QFile::exists(QFileInfo(cached).absolutePath() + QStringLiteral("/box_1mm.json")),
                "downsampled cloud keeps a unit sidecar");
        const QDateTime written = QFileInfo(cached).lastModified();
        QThread::msleep(1100);
        spacing->setCurrentText(QStringLiteral("1"));
        downsample->click();
        require(QFileInfo(cached).lastModified() == written,
                "an existing spacing is reused instead of recomputed");
        spacing->setCurrentIndex(0);
        downsample->click();
        require(document->sourcePath() == originalPath
                    && document->pointCount() == originalCount,
                "the original entry restores the source cloud");
        verifyContourWorkflow(window, viewer, temp);
        viewer->pointCloudDocument()->clear();
        auto* detectAfterClear = window.findChild<QAction*>("analyzeCadSurfacesAction");
        require(detectAfterClear && !detectAfterClear->isEnabled() && junctions->isEnabled(),
                "clearing the cloud disables cloud-specific controls and keeps bundle inspection available");
        require(document->sourcePath().isEmpty(), "clear resets the shared source identity");
        window.close();

        // A document can be edited before any view exists and survives a view.
        PointCloudDocument detached;
        require(detached.load(ply.fileName(), error), "load detached document");
        detached.selectPoint(1);
        detached.deleteSelectedPoints();
        {
            VTKViewer attached(nullptr, &detached);
            attached.setAttribute(Qt::WA_DontShowOnScreen);
            attached.show();
            application.processEvents();
            attached.resetCameraToPointCloud();
            attached.setStandardView(CameraController::StandardView::Top);
            pick(&attached, 1, 0, 0);
            require(detached.selection().selected().empty(), "new view respects preexisting deletion mask");
            require(detached.undo() && detached.pointCount() == 7, "document undo reaches attached view");
            pick(&attached, 1, 0, 0);
            require(detached.selection().selected() == std::vector<vtkIdType>{1},
                    "attached view picks restored original observation");
        }
        require(detached.hasCloud() && detached.pointCount() == 7,
                "destroying a borrowed view preserves document data");
        std::cout << "Point cloud interaction tests passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
