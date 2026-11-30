#pragma once

#include "app/CaptureController.h"
#include "capture/ScanPlanner.h"

#include <QGroupBox>
#include <QWidget>

#include <vector>

class QDoubleSpinBox;
class QComboBox;
class QSpinBox;
class QCheckBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QToolButton;
class QTreeWidget;
class QVBoxLayout;

// A framed capture section whose title row toggles the body; every section
// starts expanded so the page keeps its previous overview.
class CollapsibleGroupBox final : public QGroupBox
{
    Q_OBJECT

public:
    explicit CollapsibleGroupBox(const QString& title, QWidget* parent = nullptr);

    // Layout that hosts the section body below the toggle row.
    QVBoxLayout* contentLayout() const { return m_contentLayout; }

private:
    QToolButton* m_toggle = nullptr;
    QWidget* m_body = nullptr;
    QVBoxLayout* m_contentLayout = nullptr;
};

// Shared capture controls and the settings for the selected capture mode.
class CapturePanel final : public QWidget
{
    Q_OBJECT

public:
    enum class Mode { Spherical, StructuredLight };
    explicit CapturePanel(QWidget* parent = nullptr);

    QString baseDirectory() const;
    Mode mode() const;
    double distance() const;
    void setBaseDirectory(const QString& directory);

    // Orbit distance is seeded from the live camera once at start-up; the user
    // can still change it afterwards.
    void setDefaultDistance(double distance);

    void setShots(const std::vector<CaptureShot>& shots);
    void setStatusText(const QString& text);
    void setBusy(bool busy);
    void setStructuredBusy(bool busy);
    void setCaptureSource(const QString& path);
    void setOutputSize(QSize size);
    void setCoveragePending();
    void setCoverageResult(double uncoveredFraction, int stationCount);
    void resetCoverage(const QString& message = {});
    double photoAmbient() const;
    capture::ScanOptions structuredOptions() const;
    void setStructuredOptions(const capture::ScanOptions& options);

signals:
    void baseDirectoryChanged(const QString& directory);
    void stepSourceRequested();
    void mainSourceRequested();
    void outputSizeChanged(QSize size);
    void capturePhotoRequested();
    // Fixed 30-degree longitude/latitude grid: five 12-shot rings plus the two
    // poles, always looking at the centred model origin (62 images total).
    void captureOrbitRequested(double distance);
    void structuredScanRequested(bool multipleStations);
    void structuredCancelRequested();
    void coverageRequested();
    void coverageCleared();
    void coverageInputsChanged();

private:
    void browseForDirectory();
    void updateDirectoryLabel();

    QString m_baseDirectory;
    QLineEdit* m_directoryLabel = nullptr;
    QPushButton* m_browseButton = nullptr;
    QDoubleSpinBox* m_distance = nullptr;
    QComboBox* m_mode = nullptr;
    CollapsibleGroupBox* m_coverageGroup = nullptr;
    QPushButton* m_coverageButton = nullptr;
    QPushButton* m_clearCoverageButton = nullptr;
    QLabel* m_coverageStatus = nullptr;
    QLabel* m_coverageLegend = nullptr;
    QWidget* m_coverageRamp = nullptr;
    QPushButton* m_photoButton = nullptr;
    QPushButton* m_orbitButton = nullptr;
    QTreeWidget* m_shots = nullptr;
    QLabel* m_status = nullptr;
    QLineEdit* m_stepSource = nullptr;
    QPushButton* m_stepBrowse = nullptr;
    QPushButton* m_useMain = nullptr;
    CollapsibleGroupBox* m_renderGroup = nullptr;
    std::array<QSpinBox*,2> m_photoSize{};
    QDoubleSpinBox* m_ambient = nullptr;
    CollapsibleGroupBox* m_structuredGroup = nullptr;
    std::array<QSpinBox*,5> m_scanSizes{};
    QDoubleSpinBox* m_baseline = nullptr;
    QDoubleSpinBox* m_lightIntensity = nullptr;
    QCheckBox* m_phase = nullptr;
    QCheckBox* m_hdr = nullptr;
    QComboBox* m_renderer = nullptr;
    QSpinBox* m_samples = nullptr;
    QSpinBox* m_depth = nullptr;
    std::array<QLineEdit*,3> m_materialMaps{};
    QPushButton* m_scanCancel = nullptr;
};
