#include "ui/panels/ExternalTriggerPanel.h"

#include <QApplication>
#include <QJsonArray>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QTemporaryDir>
#include <QThread>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

void writeFile(const QString& path, const QByteArray& contents)
{
    QFile file(path);
    require(file.open(QIODevice::WriteOnly | QIODevice::Truncate), "Cannot write fixture");
    require(file.write(contents) == contents.size(), "Cannot finish fixture");
}

QString readFile(const QString& path)
{
    QFile file(path);
    require(file.open(QIODevice::ReadOnly), "Cannot read fixture");
    return QString::fromLocal8Bit(file.readAll());
}

void waitForProcess(ExternalTriggerPanel& panel, const QString& output)
{
    QElapsedTimer timer;
    timer.start();
    while (!QFile::exists(output) && timer.elapsed() < 10000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(10);
    }
    require(QFile::exists(output), "external script did not run");
    // Let the finished handler restore the controls before checking state.
    while (!panel.findChild<QPushButton*>("externalTriggerRun")->isEnabled()
           && timer.elapsed() < 10000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(10);
    }
    require(panel.findChild<QPushButton*>("externalTriggerRun")->isEnabled(),
            "trigger controls were not restored");
}

} // namespace

int main(int argc, char** argv)
{
    QApplication application(argc, argv);
    QCoreApplication::setOrganizationName(QStringLiteral("ParamCAD Studio Tests"));
    QCoreApplication::setApplicationName(QStringLiteral("ExternalTriggerPanelTest"));
    QSettings::setDefaultFormat(QSettings::IniFormat);

    try {
        QTemporaryDir temporary;
        require(temporary.isValid(), "Cannot create temporary directory");
        QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temporary.path());

        const QString parameters = temporary.filePath(QStringLiteral("parameters"));
        require(QDir().mkpath(parameters), "Cannot create parameter directory");
        writeFile(QDir(parameters).filePath(QStringLiteral("sampling.json")), R"({
  "parameters": [
    {"key": "spacing", "label": "Spacing", "type": "double", "default": 0.5,
     "minimum": 0.001, "maximum": 100.0, "decimals": 3},
    {"key": "preserve_edges", "label": "Preserve edges", "type": "bool", "default": false},
    {"key": "mode", "label": "Mode", "type": "enum", "default": "phase",
     "options": [{"value": "gray", "label": "Gray"}, {"value": "phase", "label": "Phase"}]},
    {"key": "name", "label": "Name", "type": "string", "default": "box"},
    {"key": "output", "label": "Output", "type": "path", "mode": "directory"},
    {"key": "case", "label": "Cases", "type": "multi_enum", "default": "all",
     "options": ["rectangle", {"value": "concave_slot", "label": "Concave slot"}, "ellipse"]},
    {"key": "model", "type": "path", "pass": "positional", "default": "example.step"},
    {"key": "density", "type": "double", "default": 0, "minimum": 0, "omitValue": 0},
    {"key": "native-engine", "type": "path", "omitValue": ""}
  ]
})");

        const QString arguments = temporary.filePath(QStringLiteral("arguments.txt"));
        const QString script = temporary.filePath(QStringLiteral("trigger.cmd"));
        writeFile(script, QStringLiteral("@echo off\r\n>\"%1\" echo %*\r\n")
                              .arg(arguments).toUtf8());

        const QString mapping = temporary.filePath(QStringLiteral("external_triggers.json"));
        writeFile(mapping, QJsonDocument(QJsonObject{
            {"triggers", QJsonObject{
                {"testConfiguredTrigger", QJsonObject{
                    {"script", script}, {"parameterDirectory", parameters},
                    {"arguments", QJsonArray{"--replace-generated"}}}}}}})
            .toJson());
        qputenv("PARAMCAD_EXTERNAL_TRIGGERS_CONFIG", mapping.toUtf8());
        {
            ExternalTriggerPanel configured(nullptr, QStringLiteral("testConfiguredTrigger"));
            auto* summary = configured.findChild<QLabel*>("externalTriggerConfiguredSummary");
            auto* fields = configured.findChild<QWidget*>("externalTriggerLocationFields");
            require(configured.parameterCount() == 9,
                    "configured parameter directory must generate its fields");
            require(summary && !summary->isHidden() && fields && fields->isHidden(),
                    "a complete trigger mapping must collapse the manual location fields");
            require(configured.triggerScript() == script
                        && configured.parameterDirectory() == parameters,
                    "a complete trigger mapping must supply both locations");
            configured.findChild<QPushButton*>("externalTriggerRun")->click();
            waitForProcess(configured, arguments);
            require(readFile(arguments).trimmed().startsWith(QStringLiteral("--replace-generated --spacing")),
                    "configured arguments must precede parameters from the form");
            require(readFile(arguments).contains(QStringLiteral("--case rectangle --case concave_slot --case ellipse")),
                    "a multi-choice default of all must send every option");
            require(QFile::remove(arguments), "cannot clear recorded arguments");
        }
        qunsetenv("PARAMCAD_EXTERNAL_TRIGGERS_CONFIG");

        QString persistedScript, persistedDirectory;
        {
            ExternalTriggerPanel panel(nullptr, QStringLiteral("testExternalTrigger"));
            panel.setTriggerScript(script);
            panel.setParameterDirectory(parameters);
            require(panel.reloadParameters() == 9, "all parameter definitions must load");
            require(panel.parameterCount() == 9, "dynamic field count must match the definitions");

            auto* spacing = panel.findChild<QDoubleSpinBox*>("externalTriggerParam_spacing");
            auto* preserve = panel.findChild<QCheckBox*>("externalTriggerParam_preserve_edges");
            auto* mode = panel.findChild<QComboBox*>("externalTriggerParam_mode");
            auto* name = panel.findChild<QLineEdit*>("externalTriggerParam_name");
            auto* output = panel.findChild<QLineEdit*>("externalTriggerParam_output");
            auto* cases = panel.findChild<QListWidget*>("externalTriggerParam_case");
            require(spacing && preserve && mode && name && output && cases,
                    "every definition must generate its editor");
            require(std::abs(spacing->value() - 0.5) < 1e-9, "double default must be applied");
            require(mode->currentData().toString() == "phase", "enum default must be applied");

            spacing->setValue(2.5);
            preserve->setChecked(true);
            mode->setCurrentIndex(mode->findData(QStringLiteral("gray")));
            name->setText(QStringLiteral("fixture"));
            output->setText(QStringLiteral("out dir"));
            require(cases->count() == 3, "case list must show every option");
            cases->item(1)->setCheckState(Qt::Unchecked);
            panel.findChild<QPushButton*>("externalTriggerRun")->click();
            waitForProcess(panel, arguments);

            const auto received = readFile(arguments);
            require(received.contains(QStringLiteral("--spacing 2.5")),
                    "double parameters must be passed by value");
            require(received.contains(QStringLiteral("--preserve_edges"))
                        && !received.contains(QStringLiteral("--preserve_edges false")),
                    "boolean flag parameters must only appear when enabled");
            require(received.contains(QStringLiteral("--mode gray")),
                    "enum parameters must pass the selected value");
            require(received.contains(QStringLiteral("--name fixture")),
                    "string parameters must be passed by value");
            require(received.contains(QStringLiteral("--output")) && received.contains(QStringLiteral("out dir")),
                    "path parameters must be passed by value");
            require(received.contains(QStringLiteral("--case rectangle --case ellipse"))
                        && !received.contains(QStringLiteral("--case concave_slot")),
                    "multi-choice parameters must only pass checked options");
            require(received.trimmed().endsWith(QStringLiteral("example.step")) &&
                        !received.contains(QStringLiteral("--model")),
                    "positional fields must pass an argument without a flag");
            require(!received.contains(QStringLiteral("--density")) &&
                        !received.contains(QStringLiteral("--native-engine")),
                    "matching numeric and empty omit values must suppress their arguments");
            persistedScript = panel.triggerScript();
            persistedDirectory = panel.parameterDirectory();
        }

        // Only the script and parameter directory are persisted; a new panel
        // must restore both and rebuild the same fields.
        ExternalTriggerPanel restored(nullptr, QStringLiteral("testExternalTrigger"));
        require(restored.triggerScript() == persistedScript,
                "trigger script location must survive a restart");
        require(restored.parameterDirectory() == persistedDirectory,
                "parameter directory must survive a restart");
        require(restored.parameterCount() == 9, "restored panel must rebuild its fields");

        // The parameter viewport grows with the definitions but stops at a cap.
        const QString growth = temporary.filePath(QStringLiteral("growth"));
        require(QDir().mkpath(growth), "Cannot create growth parameter directory");
        writeFile(QDir(growth).filePath(QStringLiteral("base.json")), R"({
  "parameters": [
    {"key": "a", "label": "A", "type": "double", "default": 0},
    {"key": "b", "label": "B", "type": "double", "default": 0}
  ]
})");
        ExternalTriggerPanel growing(nullptr, QStringLiteral("testGrowthTrigger"));
        growing.setParameterDirectory(growth);
        require(growing.reloadParameters() == 2, "growth fixture must load");
        auto* parameterView = growing.findChild<QScrollArea*>("externalTriggerParameterScroll");
        require(parameterView && parameterView->height() > 0,
                "parameter viewport must be sized");
        const int smallHeight = parameterView->height();
        QJsonArray extraDefinitions;
        for (int index = 0; index < 12; ++index)
            extraDefinitions.append(QJsonObject{
                {"key", QStringLiteral("extra%1").arg(index)},
                {"label", QStringLiteral("Extra %1").arg(index)},
                {"type", QStringLiteral("double")}, {"default", 0}});
        writeFile(QDir(growth).filePath(QStringLiteral("more.json")),
                  QJsonDocument(QJsonObject{{"parameters", extraDefinitions}}).toJson());
        require(growing.reloadParameters() == 14, "additional definitions must load");
        require(parameterView->height() > smallHeight,
                "parameter viewport must grow with the number of definitions");
        require(parameterView->height() <= 320,
                "parameter viewport must respect its height cap");

        if (application.arguments().size() > 1) {
            ExternalTriggerPanel sampler;
            require(sampler.parameterCount() == 9, "the production STEP sampler must load its parameters");
            const auto output = temporary.filePath(QStringLiteral("STEP sample"));
            auto* model = sampler.findChild<QLineEdit*>("externalTriggerParam_model");
            auto* directory = sampler.findChild<QLineEdit*>("externalTriggerParam_output");
            auto* density = sampler.findChild<QDoubleSpinBox*>("externalTriggerParam_density");
            auto* seed = sampler.findChild<QDoubleSpinBox*>("externalTriggerParam_sampling-seed");
            auto* noise = sampler.findChild<QDoubleSpinBox*>("externalTriggerParam_noise");
            auto* edges = sampler.findChild<QCheckBox*>("externalTriggerParam_preserve-edges");
            require(model && directory && density && seed && noise && edges, "STEP parameter editors are missing");
            model->setText(application.arguments().at(1));
            directory->setText(output);
            density->setValue(0.01);
            seed->setValue(4294967295.0);
            noise->setValue(0.02);
            edges->setChecked(true);
            sampler.findChild<QPushButton*>("externalTriggerRun")->click();
            waitForProcess(sampler, QDir(output).filePath("cloud-noisy.ply"));
            const auto reference = QJsonDocument::fromJson(
                readFile(QDir(output).filePath("reference.json")).toUtf8()).object();
            require(reference["status"] == QStringLiteral("sampled") &&
                        reference["spacing_mm"].toDouble() == 10.0 &&
                        reference["sampling_seed"].toDouble() == 4294967295.0 &&
                        reference["edge_point_count"].toInt() > 0,
                    "STEP sampling must honor the selected density, seed and edge option");
        }

        std::cout << "External trigger panel test passed.\n";
        return 0;
    } catch (const std::exception& exception) {
        std::cerr << "External trigger panel test failed: " << exception.what() << '\n';
        return 1;
    }
}
