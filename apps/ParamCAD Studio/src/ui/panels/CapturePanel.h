#pragma once

#include "app/CaptureController.h"
#include "capture/ScanPlanner.h"

#include <QWidget>

#include <vector>

class QDoubleSpinBox;
class QComboBox;
class QSpinBox;
class QCheckBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTreeWidget;

// Capture page: where shots go, the fixed-radius 62-view spherical sweep, and
// what has been captured so far. The controller owns the camera and the files.
class CapturePanel final : public QWidget
{
    Q_OBJECT

public:
    explicit CapturePanel(QWidget* parent = nullptr);

    QString baseDirectory() const;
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

private:
    void browseForDirectory();
    void updateDirectoryLabel();

    QString m_baseDirectory;
    QLineEdit* m_directoryLabel = nullptr;
    QPushButton* m_browseButton = nullptr;
    QDoubleSpinBox* m_distance = nullptr;
    QPushButton* m_photoButton = nullptr;
    QPushButton* m_orbitButton = nullptr;
    QTreeWidget* m_shots = nullptr;
    QLabel* m_status = nullptr;
    QLabel* m_aspectHint = nullptr;
    QLineEdit* m_stepSource = nullptr;
    QPushButton* m_stepBrowse = nullptr;
    QPushButton* m_useMain = nullptr;
    QGroupBox* m_renderGroup = nullptr;
    std::array<QSpinBox*,2> m_photoSize{};
    QDoubleSpinBox* m_ambient = nullptr;
    QGroupBox* m_structuredGroup = nullptr;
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
