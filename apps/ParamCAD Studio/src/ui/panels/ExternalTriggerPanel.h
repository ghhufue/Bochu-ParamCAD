#pragma once
#include <QStringList>
#include <QWidget>

#include <memory>
#include <vector>

class QComboBox;
class QDoubleSpinBox;
class QFormLayout;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProcess;
class QProgressBar;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QCheckBox;

// Generic front end for an external validation/trigger script. The client keeps
// only the script location and the parameter-definition directory; every field
// is generated from JSON files in that directory, so new triggers do not need
// client changes.
class ExternalTriggerPanel final : public QWidget
{
    Q_OBJECT
public:
    explicit ExternalTriggerPanel(QWidget* parent = nullptr,
        const QString& triggerId = QStringLiteral("sampleStepClouds"),
        const QString& settingsPrefix = QStringLiteral("validation/externalTrigger"));
    ~ExternalTriggerPanel() override;

    void setTriggerScript(const QString& path);
    QString triggerScript() const;
    void setParameterDirectory(const QString& path);
    QString parameterDirectory() const;
    // Applies triggerId's mapping from config/external_triggers.json. A complete
    // mapping collapses the manual location fields and uses the configured paths.
    void reloadConfiguration();
    int reloadParameters();
    int parameterCount() const;

private:
    struct Field;
    struct ParameterDefinition;

    void chooseScript();
    void chooseParameterDirectory();
    void saveLocations() const;
    void clearParameters();
    void addParameter(const ParameterDefinition& definition);
    void updateParameterHeight();
    void runTrigger();
    void stopTrigger();
    void setRunning(bool running);
    void appendLog(const QString& text);
    QStringList parameterArguments() const;
    QString scriptProgram(QStringList& prefix, QString& error) const;

    QString m_settingsPrefix;
    QString m_triggerId;
    QStringList m_configuredArguments;
    QLineEdit* m_script;
    QLineEdit* m_parameterDirectory;
    QWidget* m_locationFields;
    QLabel* m_configSummary;
    bool m_configProvided = false;
    QPushButton* m_browseScript;
    QPushButton* m_browseParameterDirectory;
    QPushButton* m_reload;
    QWidget* m_parameterContent;
    QFormLayout* m_parameterForm;
    QScrollArea* m_parameterScroll;
    QLabel* m_parameterHint;
    QPushButton* m_run;
    QPushButton* m_stop;
    QProgressBar* m_progress;
    QLabel* m_status;
    QPlainTextEdit* m_log;
    QProcess* m_process;
    bool m_stopping = false;
    std::vector<std::unique_ptr<Field>> m_fields;
};
