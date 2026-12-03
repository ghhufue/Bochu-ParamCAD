#pragma once

#include <reconstruction/brep_closure/ClosedBrepReconstructor.h>

#include <QWidget>
#include <vtkSmartPointer.h>

class QCheckBox;
class QComboBox;
class QHBoxLayout;
class QLabel;
class QPlainTextEdit;
class QSlider;
class VTKViewer;
class vtkActor;
class vtkPlane;
struct BrepStepSession;

class BrepInspectionTab final : public QWidget
{
    Q_OBJECT
public:
    explicit BrepInspectionTab(QWidget* parent = nullptr);
    ~BrepInspectionTab() override;
    void setResult(const reconstruction::ClosedBrepResult& result, const QString& fileName,
                   const QString& error);
    void setStepSession(std::shared_ptr<const BrepStepSession> session);
    bool hasStepSession() const;
    void invalidateStepSession();

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    QString cellLabel(reconstruction::BrepInspectionCell::Label label) const;
    const reconstruction::BrepInspectionAttempt& activeAttempt() const;
    void updateAttempt(bool preferFinal);
    void frameResult();
    void updateDisplay();
    void updateClipping();
    void createStepControls();
    void scheduleStep();
    void runStep();
    void populateStepFeatures();
    void locateStepFusion();
    void displayStep();

    struct StepState;
    std::unique_ptr<StepState> m_step;
    QHBoxLayout* m_viewportLayout;
    QHBoxLayout* m_controls;
    VTKViewer* m_viewer;
    QComboBox* m_attempt;
    QComboBox* m_layer;
    QComboBox* m_cell;
    QComboBox* m_cutter;
    QComboBox* m_holeStage;
    QCheckBox* m_showOutside;
    QCheckBox* m_showPoints;
    QComboBox* m_clipAxis;
    QSlider* m_clipPosition;
    QLabel* m_clipValue;
    QLabel* m_summary;
    QLabel* m_details;
    QPlainTextEdit* m_evidence;
    std::shared_ptr<const reconstruction::BrepInspection> m_inspection;
    std::vector<std::shared_ptr<const reconstruction::BrepInspectionAttempt>> m_attempts;
    std::optional<reconstruction::BrepSurfaceCoverage> m_coverage;
    std::size_t m_preferredAttempt = 0;
    TopoDS_Solid m_finalSolid;
    vtkSmartPointer<vtkPlane> m_clip;
    vtkSmartPointer<vtkActor> m_cuttingActor;
    vtkSmartPointer<vtkActor> m_finalActor;
    vtkSmartPointer<vtkActor> m_beforeHolesActor;
    vtkSmartPointer<vtkActor> m_holeToolsActor;
    vtkSmartPointer<vtkActor> m_pointsActor;
    std::vector<vtkSmartPointer<vtkActor>> m_cells;
    std::vector<vtkSmartPointer<vtkActor>> m_visible;
    bool m_framePending = false;
};
