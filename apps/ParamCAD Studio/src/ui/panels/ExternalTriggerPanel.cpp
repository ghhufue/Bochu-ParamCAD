#include "ui/panels/ExternalTriggerPanel.h"

#include "app/ProjectPaths.h"

#include <reconstruction/settings/ModuleSettings.h>

#include <QCheckBox>
#include <QCoreApplication>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QProcess>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSet>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QTextCursor>
#include <QVBoxLayout>
#include <QVector>

#include <algorithm>
#include <limits>

namespace {
QString quoted(const QString& value)
{
    return value.contains(QLatin1Char(' ')) ? QLatin1Char('"') + value + QLatin1Char('"')
                                            : value;
}

QString commandText(const QString& program, const QStringList& arguments)
{
    QStringList parts{quoted(program)};
    for (const auto& argument : arguments) parts << quoted(argument);
    return parts.join(QLatin1Char(' '));
}

bool boolValue(const QJsonValue& value)
{
    if (value.isBool()) return value.toBool();
    if (value.isDouble()) return value.toDouble() != 0.0;
    return value.toString().compare(QStringLiteral("true"), Qt::CaseInsensitive) == 0;
}

QString resolveConfiguredPath(const QString& value, const QString& configDirectory)
{
    if (value.isEmpty()) return {};
    const QFileInfo configured(value);
    if (configured.isAbsolute()) return configured.absoluteFilePath();
    // Repository-relative values are the normal development layout. Installed
    // copies fall back to the config or executable directory.
    const QStringList roots{ProjectPaths::projectRoot(), configDirectory,
                            QCoreApplication::applicationDirPath()};
    QString fallback;
    for (const auto& root : roots) {
        if (root.isEmpty()) continue;
        const auto candidate = QDir(root).filePath(value);
        if (fallback.isEmpty()) fallback = candidate;
        if (QFileInfo::exists(candidate)) return QDir::cleanPath(candidate);
    }
    return fallback.isEmpty() ? value : QDir::cleanPath(fallback);
}
} // namespace

struct ExternalTriggerPanel::ParameterDefinition
{
    QString key;
    QString label;
    QString type = QStringLiteral("string");
    QString argument;
    QString pass;
    QString mode = QStringLiteral("file");
    QString filters;
    QString suffix;
    QString specialValueText;
    QString placeholder;
    QString description;
    QJsonValue defaultValue;
    QJsonValue omitValue;
    bool hasMinimum = false;
    bool hasMaximum = false;
    double minimum = 0.0;
    double maximum = 0.0;
    double step = 0.0;
    int decimals = 3;
    QVector<QPair<QString, QString>> options;
};

struct ExternalTriggerPanel::Field
{
    QString key;
    QString type;
    QString argument;
    QString pass;
    QJsonValue omitValue;
    QWidget* editor = nullptr;
    QCheckBox* boolean = nullptr;
    QSpinBox* integer = nullptr;
    QDoubleSpinBox* real = nullptr;
    QComboBox* choice = nullptr;
    QListWidget* choices = nullptr;
    QLineEdit* text = nullptr;
};

ExternalTriggerPanel::ExternalTriggerPanel(QWidget* parent, const QString& triggerId,
                                           const QString& settingsPrefix)
    : QWidget(parent)
    , m_settingsPrefix(settingsPrefix)
    , m_triggerId(triggerId)
{
    setObjectName(QStringLiteral("externalTriggerPanel"));

    m_script = new QLineEdit(this);
    m_script->setObjectName(QStringLiteral("externalTriggerScript"));
    m_script->setPlaceholderText(tr("外部触发脚本（.exe / .py / .ps1 / .bat / .cmd）"));
    m_browseScript = new QPushButton(tr("浏览…"), this);
    m_browseScript->setObjectName(QStringLiteral("externalTriggerBrowseScript"));
    auto* scriptRow = new QWidget(this);
    auto* scriptLayout = new QHBoxLayout(scriptRow);
    scriptLayout->setContentsMargins(0, 0, 0, 0);
    scriptLayout->setSpacing(4);
    scriptLayout->addWidget(m_script, 1);
    scriptLayout->addWidget(m_browseScript);

    m_parameterDirectory = new QLineEdit(this);
    m_parameterDirectory->setObjectName(QStringLiteral("externalTriggerParameterDirectory"));
    m_parameterDirectory->setPlaceholderText(tr("包含参数定义 JSON 的目录"));
    m_browseParameterDirectory = new QPushButton(tr("浏览…"), this);
    m_browseParameterDirectory->setObjectName(QStringLiteral("externalTriggerBrowseParameterDirectory"));
    m_reload = new QPushButton(tr("重新加载"), this);
    m_reload->setObjectName(QStringLiteral("externalTriggerReload"));
    auto* directoryRow = new QWidget(this);
    auto* directoryLayout = new QHBoxLayout(directoryRow);
    directoryLayout->setContentsMargins(0, 0, 0, 0);
    directoryLayout->setSpacing(4);
    directoryLayout->addWidget(m_parameterDirectory, 1);
    directoryLayout->addWidget(m_browseParameterDirectory);

    m_locationFields = new QWidget(this);
    m_locationFields->setObjectName(QStringLiteral("externalTriggerLocationFields"));
    auto* locationForm = new QFormLayout(m_locationFields);
    locationForm->setContentsMargins(0, 0, 0, 0);
    locationForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
    locationForm->addRow(tr("触发脚本"), scriptRow);
    locationForm->addRow(tr("参数目录"), directoryRow);
    m_configSummary = new QLabel(this);
    m_configSummary->setObjectName(QStringLiteral("externalTriggerConfiguredSummary"));
    m_configSummary->setWordWrap(true);
    m_configSummary->hide();
    auto* triggerGroup = new QGroupBox(tr("外部触发"), this);
    auto* triggerForm = new QFormLayout(triggerGroup);
    triggerForm->addWidget(m_configSummary);
    triggerForm->addRow(m_locationFields);

    m_parameterHint = new QLabel(tr("请选择参数目录；面板会按其中的 JSON 定义自动生成参数。"), this);
    m_parameterHint->setObjectName(QStringLiteral("externalTriggerParameterHint"));
    m_parameterHint->setWordWrap(true);
    m_parameterContent = new QWidget(this);
    m_parameterForm = new QFormLayout(m_parameterContent);
    m_parameterForm->setContentsMargins(0, 0, 0, 0);
    m_parameterForm->setRowWrapPolicy(QFormLayout::WrapLongRows);
    m_parameterScroll = new QScrollArea(this);
    m_parameterScroll->setObjectName(QStringLiteral("externalTriggerParameterScroll"));
    m_parameterScroll->setWidgetResizable(true);
    m_parameterScroll->setFrameShape(QFrame::NoFrame);
    m_parameterScroll->setWidget(m_parameterContent);
    m_parameterScroll->hide();
    auto* parameterGroup = new QGroupBox(tr("参数"), this);
    auto* parameterLayout = new QVBoxLayout(parameterGroup);
    auto* parameterHeader = new QHBoxLayout;
    parameterHeader->addWidget(m_parameterHint, 1);
    parameterHeader->addWidget(m_reload);
    parameterLayout->addLayout(parameterHeader);
    parameterLayout->addWidget(m_parameterScroll);

    m_run = new QPushButton(tr("运行"), this);
    m_run->setObjectName(QStringLiteral("externalTriggerRun"));
    m_run->setProperty("primary", true);
    m_stop = new QPushButton(tr("停止"), this);
    m_stop->setObjectName(QStringLiteral("externalTriggerStop"));
    m_stop->setEnabled(false);
    auto* buttonRow = new QHBoxLayout;
    buttonRow->addWidget(m_run);
    buttonRow->addWidget(m_stop);
    buttonRow->addStretch(1);

    m_progress = new QProgressBar(this);
    m_progress->setObjectName(QStringLiteral("externalTriggerProgress"));
    m_progress->setRange(0, 0);
    m_progress->hide();
    m_status = new QLabel(tr("就绪。选择触发脚本和参数目录后运行。"), this);
    m_status->setObjectName(QStringLiteral("externalTriggerStatus"));
    m_status->setWordWrap(true);
    m_log = new QPlainTextEdit(this);
    m_log->setObjectName(QStringLiteral("externalTriggerLog"));
    m_log->setReadOnly(true);
    m_log->setMinimumHeight(120);

    auto* content = new QWidget(this);
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);
    layout->addWidget(triggerGroup);
    layout->addWidget(parameterGroup);
    layout->addLayout(buttonRow);
    layout->addWidget(m_progress);
    layout->addWidget(m_status);
    layout->addWidget(m_log, 1);

    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidget(content);
    auto* panelLayout = new QVBoxLayout(this);
    panelLayout->setContentsMargins(0, 0, 0, 0);
    panelLayout->addWidget(scroll);

    m_process = new QProcess(this);
    m_process->setProcessChannelMode(QProcess::MergedChannels);
    connect(m_process, &QProcess::readyReadStandardOutput, this, [this] {
        const auto text = QString::fromLocal8Bit(m_process->readAllStandardOutput());
        if (!text.isEmpty()) {
            m_log->moveCursor(QTextCursor::End);
            m_log->insertPlainText(text);
        }
    });
    connect(m_process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
        [this](int exitCode, QProcess::ExitStatus status) {
            setRunning(false);
            m_progress->hide();
            if (m_stopping) {
                m_status->setText(tr("已停止。"));
                m_stopping = false;
            } else if (status == QProcess::NormalExit) {
                m_status->setText(tr("运行结束（退出码 %1）。").arg(exitCode));
            } else {
                m_status->setText(tr("运行失败（退出码 %1）。").arg(exitCode));
            }
        });
    connect(m_process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart) {
            appendLog(tr("无法启动外部进程：%1").arg(m_process->errorString()));
            m_status->setText(tr("无法启动外部进程。"));
            setRunning(false);
            m_progress->hide();
        }
    });

    connect(m_browseScript, &QPushButton::clicked, this, &ExternalTriggerPanel::chooseScript);
    connect(m_browseParameterDirectory, &QPushButton::clicked, this,
        &ExternalTriggerPanel::chooseParameterDirectory);
    connect(m_reload, &QPushButton::clicked, this, [this] { reloadParameters(); });
    connect(m_script, &QLineEdit::editingFinished, this, &ExternalTriggerPanel::saveLocations);
    connect(m_parameterDirectory, &QLineEdit::editingFinished, this, [this] {
        saveLocations();
        reloadParameters();
    });
    connect(m_run, &QPushButton::clicked, this, &ExternalTriggerPanel::runTrigger);
    connect(m_stop, &QPushButton::clicked, this, &ExternalTriggerPanel::stopTrigger);

    const QSettings settings;
    m_script->setText(settings.value(m_settingsPrefix + QStringLiteral("/script")).toString());
    m_parameterDirectory->setText(
        settings.value(m_settingsPrefix + QStringLiteral("/parameterDirectory")).toString());
    reloadConfiguration();
    if (!m_configProvided) reloadParameters();
}

ExternalTriggerPanel::~ExternalTriggerPanel()
{
    if (m_process->state() != QProcess::NotRunning) {
        m_process->kill();
        m_process->waitForFinished(3000);
    }
}

void ExternalTriggerPanel::setTriggerScript(const QString& path) { m_script->setText(path); }
QString ExternalTriggerPanel::triggerScript() const { return m_script->text().trimmed(); }
void ExternalTriggerPanel::setParameterDirectory(const QString& path) { m_parameterDirectory->setText(path); }
QString ExternalTriggerPanel::parameterDirectory() const
{
    return m_parameterDirectory->text().trimmed();
}
int ExternalTriggerPanel::parameterCount() const { return static_cast<int>(m_fields.size()); }

void ExternalTriggerPanel::chooseScript()
{
    const QString path = QFileDialog::getOpenFileName(
        this, tr("选择触发脚本"), QString(),
        tr("可执行或脚本 (*.exe *.py *.ps1 *.bat *.cmd);;所有文件 (*)"));
    if (path.isEmpty()) return;
    m_script->setText(path);
    saveLocations();
}

void ExternalTriggerPanel::chooseParameterDirectory()
{
    const QString path = QFileDialog::getExistingDirectory(this, tr("选择参数目录"));
    if (path.isEmpty()) return;
    m_parameterDirectory->setText(path);
    saveLocations();
    reloadParameters();
}

void ExternalTriggerPanel::saveLocations() const
{
    if (m_configProvided) return;
    QSettings settings;
    settings.setValue(m_settingsPrefix + QStringLiteral("/script"), triggerScript());
    settings.setValue(m_settingsPrefix + QStringLiteral("/parameterDirectory"),
                      parameterDirectory());
}

void ExternalTriggerPanel::reloadConfiguration()
{
    m_configProvided = false;
    m_configuredArguments.clear();
    const auto configFile = reconstruction::settings::configPath(
        "external_triggers", "external_triggers.json");
    const QString configPath = QString::fromStdWString(configFile.wstring());
    QFile stream(configPath);
    if (!stream.exists() || !stream.open(QIODevice::ReadOnly)) {
        m_locationFields->show();
        m_configSummary->hide();
        return;
    }
    const auto document = QJsonDocument::fromJson(stream.readAll());
    const auto triggers = document.object().value(QStringLiteral("triggers")).toObject();
    const auto entry = triggers.value(m_triggerId).toObject();
    const auto configuredArguments = entry.value(QStringLiteral("arguments")).toArray();
    const QString configuredScript = entry.value(QStringLiteral("script")).toString().trimmed();
    const QString configuredDirectory =
        entry.value(QStringLiteral("parameterDirectory")).toString().trimmed();
    if (configuredScript.isEmpty() || configuredDirectory.isEmpty()) {
        m_locationFields->show();
        m_configSummary->hide();
        return;
    }
    for (const auto& argument : configuredArguments) {
        if (argument.isString()) m_configuredArguments << argument.toString();
    }
    const auto base = QFileInfo(configPath).absolutePath();
    const QString script = resolveConfiguredPath(configuredScript, base);
    const QString directory = resolveConfiguredPath(configuredDirectory, base);
    const bool available = QFileInfo(script).isFile() && QDir(directory).exists();
    const bool changed = triggerScript() != script || parameterDirectory() != directory;
    m_script->setText(script);
    m_parameterDirectory->setText(directory);
    if (!available) {
        m_locationFields->show();
        m_configSummary->hide();
        if (changed || m_fields.empty()) reloadParameters();
        m_status->setText(tr("配置的触发脚本或参数目录不存在，请手动指定。"));
        return;
    }
    m_configProvided = true;
    m_locationFields->hide();
    m_configSummary->setText(tr("使用配置文件中的触发脚本和参数目录。"));
    m_configSummary->setToolTip(script + QLatin1Char('\n') + directory);
    m_configSummary->show();
    if (changed || m_fields.empty()) reloadParameters();
}

void ExternalTriggerPanel::clearParameters()
{
    m_fields.clear();
    while (QLayoutItem* item = m_parameterForm->takeAt(0)) {
        delete item->widget();
        delete item;
    }
}

int ExternalTriggerPanel::reloadParameters()
{
    clearParameters();
    const QString directory = parameterDirectory();
    m_parameterHint->show();
    m_parameterScroll->hide();
    if (directory.isEmpty()) {
        m_parameterHint->setText(tr("请选择参数目录；面板会按其中的 JSON 定义自动生成参数。"));
        m_status->setText(tr("就绪。选择触发脚本和参数目录后运行。"));
        return 0;
    }
    QDir dir(directory);
    if (!dir.exists()) {
        m_parameterHint->setText(tr("参数目录不存在：%1").arg(directory));
        m_status->setText(tr("参数目录不存在。"));
        return 0;
    }

    QStringList errors;
    QSet<QString> keys;
    const auto files = dir.entryInfoList({QStringLiteral("*.json")}, QDir::Files, QDir::Name);
    for (const auto& file : files) {
        QFile stream(file.absoluteFilePath());
        if (!stream.open(QIODevice::ReadOnly)) {
            errors << tr("%1：无法读取。").arg(file.fileName());
            continue;
        }
        const auto document = QJsonDocument::fromJson(stream.readAll());
        QJsonArray array;
        if (document.isArray()) {
            array = document.array();
        } else if (document.isObject()) {
            const auto root = document.object();
            if (root.value(QStringLiteral("parameters")).isArray()) {
                array = root.value(QStringLiteral("parameters")).toArray();
            } else if (root.value(QStringLiteral("key")).isString()) {
                array.append(root);
            } else {
                errors << tr("%1：缺少 parameters 数组。").arg(file.fileName());
                continue;
            }
        } else {
            errors << tr("%1：不是 JSON 对象或数组。").arg(file.fileName());
            continue;
        }
        for (const auto& value : array) {
            if (!value.isObject()) {
                errors << tr("%1：参数项不是对象。").arg(file.fileName());
                continue;
            }
            const auto object = value.toObject();
            ParameterDefinition definition;
            definition.key = object.value(QStringLiteral("key")).toString().trimmed();
            if (definition.key.isEmpty()) {
                errors << tr("%1：参数缺少 key。").arg(file.fileName());
                continue;
            }
            if (keys.contains(definition.key)) {
                errors << tr("%1：参数 %2 重复。").arg(file.fileName(), definition.key);
                continue;
            }
            keys.insert(definition.key);
            definition.label = object.value(QStringLiteral("label")).toString(definition.key);
            definition.type = object.value(QStringLiteral("type")).toString(QStringLiteral("string"))
                                  .trimmed().toLower();
            definition.argument = object.value(QStringLiteral("argument"))
                                      .toString(QStringLiteral("--") + definition.key);
            definition.pass = object.value(QStringLiteral("pass"))
                                  .toString(definition.type == QStringLiteral("bool")
                                                ? QStringLiteral("flag") : QStringLiteral("value"));
            definition.mode = object.value(QStringLiteral("mode"))
                                  .toString(QStringLiteral("file")).toLower();
            definition.filters = object.value(QStringLiteral("filters")).toString();
            definition.suffix = object.value(QStringLiteral("suffix")).toString();
            definition.specialValueText = object.value(QStringLiteral("specialValueText")).toString();
            definition.placeholder = object.value(QStringLiteral("placeholder")).toString();
            definition.description = object.value(QStringLiteral("description")).toString();
            definition.defaultValue = object.value(QStringLiteral("default"));
            definition.omitValue = object.value(QStringLiteral("omitValue"));
            definition.minimum = object.value(QStringLiteral("minimum")).toDouble(0.0);
            definition.maximum = object.value(QStringLiteral("maximum")).toDouble(0.0);
            definition.step = object.value(QStringLiteral("step")).toDouble(1.0);
            definition.decimals = object.value(QStringLiteral("decimals")).toInt(3);
            if (object.contains(QStringLiteral("minimum"))) {
                definition.hasMinimum = true;
                definition.minimum = object.value(QStringLiteral("minimum")).toDouble();
            }
            if (object.contains(QStringLiteral("maximum"))) {
                definition.hasMaximum = true;
                definition.maximum = object.value(QStringLiteral("maximum")).toDouble();
            }
            definition.step = object.value(QStringLiteral("step")).toDouble(0.0);
            if (definition.type == QStringLiteral("choice")) definition.type = QStringLiteral("enum");
            if (definition.type == QStringLiteral("enum") || definition.type == QStringLiteral("multi_enum")) {
                for (const auto& option : object.value(QStringLiteral("options")).toArray()) {
                    if (option.isObject()) {
                        const auto entry = option.toObject();
                        definition.options.append({entry.value(QStringLiteral("value")).toString(),
                                                   entry.value(QStringLiteral("label")).toString(
                                                       entry.value(QStringLiteral("value")).toString())});
                    } else {
                        definition.options.append({option.toString(), option.toString()});
                    }
                }
                if (definition.options.isEmpty()) {
                    errors << tr("%1：枚举参数 %2 没有 options。").arg(file.fileName(), definition.key);
                    continue;
                }
            }
            addParameter(definition);
        }
    }

    if (m_fields.empty()) {
        m_parameterHint->setText(tr("参数目录中没有可用的参数定义。"));
        m_status->setText(errors.isEmpty() ? tr("没有可用的参数定义。") : errors.join(QLatin1Char('\n')));
        return 0;
    }
    m_parameterHint->hide();
    m_parameterScroll->show();
    updateParameterHeight();
    m_status->setText(errors.isEmpty()
                          ? tr("已加载 %1 个参数。").arg(m_fields.size())
                          : tr("已加载 %1 个参数，部分定义被跳过：%2")
                                .arg(m_fields.size()).arg(errors.join(QStringLiteral("；"))));
    return static_cast<int>(m_fields.size());
}

void ExternalTriggerPanel::updateParameterHeight()
{
    // Grow with the number of definitions, but keep the page compact: beyond
    // the cap the parameter list scrolls inside its own viewport.
    constexpr int maximumHeight = 320;
    const int height = m_parameterContent->sizeHint().height()
        + 2 * m_parameterScroll->frameWidth();
    m_parameterScroll->setFixedHeight(std::clamp(height, 0, maximumHeight));
}

void ExternalTriggerPanel::addParameter(const ParameterDefinition& definition)
{
    auto field = std::make_unique<Field>();
    field->key = definition.key;
    field->type = definition.type;
    field->argument = definition.argument;
    field->pass = definition.pass;
    field->omitValue = definition.omitValue;
    const auto objectName = QStringLiteral("externalTriggerParam_") + definition.key;

    if (definition.type == QStringLiteral("bool")) {
        auto* check = new QCheckBox(definition.label, m_parameterContent);
        check->setObjectName(objectName);
        check->setChecked(boolValue(definition.defaultValue));
        if (!definition.description.isEmpty()) check->setToolTip(definition.description);
        m_parameterForm->addRow(QString(), check);
        field->boolean = check;
        field->editor = check;
    } else if (definition.type == QStringLiteral("int")) {
        auto* spin = new QSpinBox(m_parameterContent);
        spin->setObjectName(objectName);
        spin->setRange(definition.hasMinimum ? int(definition.minimum)
                                             : std::numeric_limits<int>::min(),
                       definition.hasMaximum ? int(definition.maximum)
                                             : std::numeric_limits<int>::max());
        if (definition.step > 0) spin->setSingleStep(std::max(1, int(definition.step)));
        spin->setValue(definition.defaultValue.toInt());
        if (!definition.suffix.isEmpty()) spin->setSuffix(definition.suffix);
        spin->setSpecialValueText(definition.specialValueText);
        if (!definition.description.isEmpty()) spin->setToolTip(definition.description);
        m_parameterForm->addRow(definition.label, spin);
        field->integer = spin;
        field->editor = spin;
    } else if (definition.type == QStringLiteral("double")) {
        auto* spin = new QDoubleSpinBox(m_parameterContent);
        spin->setObjectName(objectName);
        spin->setDecimals(std::clamp(definition.decimals, 0, 12));
        spin->setRange(definition.hasMinimum ? definition.minimum : -1.0e12,
                       definition.hasMaximum ? definition.maximum : 1.0e12);
        if (definition.step > 0) spin->setSingleStep(definition.step);
        spin->setValue(definition.defaultValue.toDouble());
        if (!definition.suffix.isEmpty()) spin->setSuffix(definition.suffix);
        spin->setSpecialValueText(definition.specialValueText);
        if (!definition.description.isEmpty()) spin->setToolTip(definition.description);
        m_parameterForm->addRow(definition.label, spin);
        field->real = spin;
        field->editor = spin;
    } else if (definition.type == QStringLiteral("enum")) {
        auto* combo = new QComboBox(m_parameterContent);
        combo->setObjectName(objectName);
        for (const auto& [value, label] : definition.options) combo->addItem(label, value);
        const auto defaultText = definition.defaultValue.toString();
        const int index = combo->findData(defaultText);
        if (index >= 0) combo->setCurrentIndex(index);
        if (!definition.description.isEmpty()) combo->setToolTip(definition.description);
        m_parameterForm->addRow(definition.label, combo);
        field->choice = combo;
        field->editor = combo;
    } else if (definition.type == QStringLiteral("multi_enum")) {
        auto* list = new QListWidget(m_parameterContent);
        list->setObjectName(objectName);
        list->setSelectionMode(QAbstractItemView::NoSelection);
        list->setUniformItemSizes(true);
        list->setToolTip(definition.description);
        const auto defaults = definition.defaultValue.toArray();
        const bool selectAll = definition.defaultValue.toString() == QStringLiteral("all");
        for (const auto& [value, label] : definition.options) {
            auto* item = new QListWidgetItem(label, list);
            item->setData(Qt::UserRole, value);
            item->setCheckState(selectAll || defaults.contains(QJsonValue(value))
                                    ? Qt::Checked : Qt::Unchecked);
        }
        list->setFixedHeight(std::min(list->count(), 8) * list->sizeHintForRow(0)
                             + 2 * list->frameWidth());
        m_parameterForm->addRow(definition.label, list);
        field->choices = list;
        field->editor = list;
    } else {
        auto* line = new QLineEdit(m_parameterContent);
        line->setObjectName(objectName);
        line->setText(definition.defaultValue.toString());
        line->setPlaceholderText(definition.placeholder);
        if (!definition.description.isEmpty()) line->setToolTip(definition.description);
        field->text = line;
        if (definition.type == QStringLiteral("path")) {
            auto* row = new QWidget(m_parameterContent);
            auto* layout = new QHBoxLayout(row);
            layout->setContentsMargins(0, 0, 0, 0);
            layout->setSpacing(4);
            auto* browse = new QPushButton(tr("浏览…"), row);
            browse->setObjectName(QStringLiteral("externalTriggerBrowse_") + definition.key);
            layout->addWidget(line, 1);
            layout->addWidget(browse);
            const bool directoryMode = definition.mode == QStringLiteral("directory");
            const QString filters = definition.filters.isEmpty()
                                        ? tr("所有文件 (*)") : definition.filters;
            connect(browse, &QPushButton::clicked, this, [this, line, directoryMode, filters] {
                const QString path = directoryMode
                    ? QFileDialog::getExistingDirectory(this, tr("选择目录"), line->text())
                    : QFileDialog::getOpenFileName(this, tr("选择文件"), line->text(), filters);
                if (!path.isEmpty()) line->setText(path);
            });
            m_parameterForm->addRow(definition.label, row);
            field->editor = row;
        } else {
            m_parameterForm->addRow(definition.label, line);
            field->editor = line;
        }
    }
    m_fields.push_back(std::move(field));
}

QStringList ExternalTriggerPanel::parameterArguments() const
{
    QStringList arguments;
    for (const auto& field : m_fields) {
        const bool positional = field->pass == QStringLiteral("positional");
        if (field->argument.isEmpty() && !positional) continue;
        if (field->type == QStringLiteral("bool")) {
            const bool enabled = field->boolean && field->boolean->isChecked();
            if (field->pass == QStringLiteral("flag")) {
                if (enabled) arguments << field->argument;
            } else {
                arguments << field->argument << (enabled ? QStringLiteral("true")
                                                         : QStringLiteral("false"));
            }
            continue;
        }
        if (field->choices) {
            for (int row = 0; row < field->choices->count(); ++row) {
                const auto* item = field->choices->item(row);
                if (item->checkState() == Qt::Checked) {
                    arguments << field->argument << item->data(Qt::UserRole).toString();
                }
            }
            continue;
        }
        QString value;
        if (field->integer) value = QString::number(field->integer->value());
        else if (field->real) value = QString::number(field->real->value(), 'g', 15);
        else if (field->choice) value = field->choice->currentData().toString();
        else if (field->text) value = field->text->text();
        if (!field->omitValue.isUndefined() && value == field->omitValue.toVariant().toString())
            continue;
        if (!positional) arguments << field->argument;
        arguments << value;
    }
    return arguments;
}

QString ExternalTriggerPanel::scriptProgram(QStringList& prefix, QString& error) const
{
    const QFileInfo script(triggerScript());
    if (triggerScript().isEmpty() || !script.isFile()) {
        error = tr("触发脚本不存在：%1").arg(triggerScript());
        return {};
    }
    const auto executable = script.absoluteFilePath();
    const auto suffix = script.suffix().toLower();
    if (suffix == QStringLiteral("py")) {
        // Launcher arguments (for example `py -3`) must stay between the
        // interpreter and the script path.
        QStringList launcher;
        const auto python = ProjectPaths::pythonInterpreter(launcher);
        if (python.isEmpty()) {
            error = tr("找不到 Python 解释器，无法运行触发脚本。");
            return {};
        }
        prefix = launcher;
        prefix << executable;
        return python;
    }
    if (suffix == QStringLiteral("ps1")) {
        const auto powershell = QStandardPaths::findExecutable(QStringLiteral("powershell"));
        if (powershell.isEmpty()) {
            error = tr("找不到 PowerShell，无法运行触发脚本。");
            return {};
        }
        prefix << QStringLiteral("-NoProfile") << QStringLiteral("-ExecutionPolicy")
               << QStringLiteral("Bypass") << QStringLiteral("-File") << executable;
        return powershell;
    }
    if (suffix == QStringLiteral("bat") || suffix == QStringLiteral("cmd")) {
        const auto cmd = QStandardPaths::findExecutable(QStringLiteral("cmd"));
        if (cmd.isEmpty()) {
            error = tr("找不到命令解释器，无法运行触发脚本。");
            return {};
        }
        prefix << QStringLiteral("/C") << executable;
        return cmd;
    }
    return executable;
}

void ExternalTriggerPanel::runTrigger()
{
    if (m_process->state() != QProcess::NotRunning) return;
    saveLocations();
    QString error;
    QStringList prefix;
    const QString program = scriptProgram(prefix, error);
    if (program.isEmpty()) {
        m_status->setText(error);
        return;
    }
    const QString directory = parameterDirectory();
    if (!directory.isEmpty() && !QDir(directory).exists()) {
        m_status->setText(tr("参数目录不存在：%1").arg(directory));
        return;
    }
    const auto arguments = prefix + m_configuredArguments + parameterArguments();
    m_log->clear();
    m_stopping = false;
    appendLog(tr("> %1").arg(commandText(program, arguments)));
    m_process->setWorkingDirectory(QFileInfo(triggerScript()).absolutePath());
    m_process->start(program, arguments);
    setRunning(true);
    m_progress->show();
    m_status->setText(tr("正在运行…"));
}

void ExternalTriggerPanel::stopTrigger()
{
    if (m_process->state() == QProcess::NotRunning) return;
    m_stopping = true;
    m_process->kill();
    setRunning(false);
    m_progress->hide();
}

void ExternalTriggerPanel::setRunning(bool running)
{
    m_run->setEnabled(!running);
    m_stop->setEnabled(running);
    m_script->setEnabled(!running);
    m_browseScript->setEnabled(!running);
    m_parameterDirectory->setEnabled(!running);
    m_browseParameterDirectory->setEnabled(!running);
    m_reload->setEnabled(!running);
    m_parameterScroll->setEnabled(!running);
}

void ExternalTriggerPanel::appendLog(const QString& text)
{
    m_log->moveCursor(QTextCursor::End);
    m_log->insertPlainText(text + QLatin1Char('\n'));
}
