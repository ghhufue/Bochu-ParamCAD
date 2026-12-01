#pragma once

#include "core/CameraController.h"
#include "capture/CaptureJob.h"
#include "core/PointCloudDocument.h"
#include "rendering/BodyActor.h"
#include "rendering/BoxReferenceActor.h"
#include "rendering/DatumPlaneActor.h"
#include "rendering/PointCloudActor.h"
#include "rendering/ProjectionPreviewActor.h"
#include "rendering/SketchActor.h"
#include "ui/viewport/SketchInteractorStyle.h"
#include "ui/viewport/ViewportTool.h"

#include <QColor>
#include <QSize>
#include <QString>
#include <QTimer>
#include <QVTKOpenGLNativeWidget.h>

#include <vtkSmartPointer.h>
#include <TopoDS_Shape.hxx>

#include <optional>
#include <array>
#include <vector>
#include <string>

class TopoDS_Shape;
class QResizeEvent;
class vtkAxesActor;
class vtkCallbackCommand;
class vtkGenericOpenGLRenderWindow;
class vtkObject;
class vtkOrientationMarkerWidget;
class vtkRenderer;
class vtkActor;
struct PointCloudContourInput;
namespace contour_fitting { struct ParameterizationResult; }
namespace capture { struct ViewCoverage; }

class VTKViewer final : public QVTKOpenGLNativeWidget
{
    Q_OBJECT

public:
    struct BoundaryInspectionCounts {
        std::size_t points = 0, triangles = 0, outerRings = 0, innerRings = 0;
    };

    // An injected document must outlive this view; standalone views create one.
    explicit VTKViewer(QWidget* parent = nullptr, PointCloudDocument* document = nullptr,
                       bool renderingActive = true);
    ~VTKViewer() override;

    CameraParameters cameraParameters() const;
    double parallelScale() const;
    void setParallelScale(double scale);
    bool pointCloudVisible() const { return m_pointCloudVisible; }
    double pointCloudPointSize() const;
    std::set<int> availablePointCloudSurfaces() const { return m_pointCloudActor.availableSurfaceRegions(); }
    std::set<int> displayedPointCloudSurfaces() const { return m_pointCloudActor.displayedSurfaceRegions(); }
    PointCloudSurfaceDisplay pointCloudSurfaceDisplaySnapshot() const { return m_pointCloudActor.surfaceDisplaySnapshot(); }
    const PointCloudSurfaceMesh* pointCloudSurfaceMesh(int region) const { return m_pointCloudActor.surfaceMesh(region); }
    void setAutomaticPointCloudSurfaces(bool enabled);
    void setPointCloudRegionSurface(int region, bool enabled);
    void setPointCloudSurfaceConfidenceCutoff(double cutoff);
    void refreshPointCloudSurfaceSettings();
    std::optional<BoundaryInspectionCounts> inspectPointCloudBoundary(int region, PointCloudContourInput* input = nullptr);
    void setBoundaryInspectionLayers(bool points, bool surface, bool outerRings, bool innerRings);
    void setBoundaryContourPreview(const PointCloudContourInput& input,
                                   const contour_fitting::ParameterizationResult& result, double sourceScale);
    void clearBoundaryContourPreview();
    void closeBoundaryInspection();
    ObjectPresentation objectPresentation() const { return m_bodyActor.presentation(); }
    bool bodyTextureEnabled() const { return m_bodyActor.textureEnabled(); }
    bool captureImage(const QString& filePath, int width, int height);
    // Writes the render window at its native pixel size exactly as displayed.
    // Unlike captureImage(), editing aids stay in the frame.
    bool captureViewport(const QString& filePath);
    // Freeze only visible body geometry into a renderer-neutral value object.
    // Display overlays, point clouds and the legacy surface decal are excluded.
    capture::Geometry captureGeometry() const;
    void setCaptureCoverage(const capture::ViewCoverage& coverage);
    void clearCaptureCoverage();

    // Pixel size of the render window that captureImage() resizes from. It
    // differs from the requested output size, which is what makes the
    // horizontal and vertical focal lengths of a capture differ.
    QSize captureSourceSize() const;

    // Replaces the displayed body with the triangulation of the given core
    // shape. The viewer only consumes a shape; it never interprets features.
    void setBodyShape(const TopoDS_Shape& shape);
    void setProjectionPreviewBody(const TopoDS_Shape& shape, double scaleToCloud);
    void setProjectionPreviewOperations(const std::vector<reconstruction::ProjectionOperation>& operations,
                                        double scaleToCloud, int selectedStep = -1);
    void setProjectionPreviewBodyVisible(bool visible);
    void clearProjectionPreview();
    void updateCadPreview(bool resetSurfaces,
        const std::vector<std::shared_ptr<const PointCloudSurfaceMesh>>& surfaces,
        const std::optional<TopoDS_Shape>& solid, double scaleToCloud);
    void clearCadPreview();
    void setInspectionActors(const std::vector<vtkSmartPointer<vtkActor>>& actors);
    void clearBody();
    bool hasBody() const noexcept;
    const TopoDS_Shape& displayedBody() const { return m_displayedBody; }
    bool pickedBodyPlane(int faceId, modeling::Plane3d& plane, modeling::Vec3& point) const;
    bool objectVisible() const { return m_bodyActor.presentation().visible; }
    // Imported/replaced bodies may change without a feature-history command.
    quint64 bodyRevision() const noexcept { return m_bodyRevision; }
    void renderNow();
    void setRenderingActive(bool active);
    bool renderingActive() const noexcept;
    // Presentation-only finite boundary overlay in the source cloud frame.
    void setAssemblyBoundaries(const std::vector<std::array<double,6>>& lines,const std::vector<bool>& closed,
                               const std::vector<int>& regions = {});
    void setShowAllAssemblyBoundaries(bool enabled);
    std::size_t assemblyBoundarySegmentCount() const {return m_assemblyBoundarySegments;}
    // Coalesce navigation frames without delaying camera updates or captures.
    void requestRender();
    bool beginBoxReferenceSelection(const modeling::BoxPrimitiveParams& box);
    void endBoxReferenceSelection();
    bool boxReferenceSelectionActive() const { return m_referenceSelection; }

    // Mirrors the sketch that is currently open in the feature graph, on the
    // plane the core will build it on. The viewer only consumes the sketch and
    // its derived frame; it never interprets either.
    void setSketch(const modeling::SketchFeatureParams& params,
                   const sketchapp::PlaneFrame& frame);
    void clearSketch();
    bool hasSketch() const noexcept;

    // Consumes document state; only selection gestures and display controls
    // live in the viewport. Document commands are issued by the workspace.
    PointCloudDocument* pointCloudDocument() const noexcept { return m_pointCloudDocument; }
    bool hasPointCloud() const noexcept;
    void resetCameraToPointCloud();
    double pointCloudDiagonal() const;

    // Texture projection. The image is cast onto the body from one direction
    // instead of being unwrapped onto it, so any picture lands on any model
    // without an authoring step. Axis 0 lets the body pick the direction, 1/2/3
    // pin it to X/Y/Z.
    bool loadBodyTexture(const QString& imagePath, QString& error);
    void setBodyTextureData(vtkImageData* image, const QString& path);
    QString bodyTexturePath() const { return m_bodyTexturePath; }
    void clearBodyTexture();
    void setBodyTextureEnabled(bool enabled);
    bool hasBodyTexture() const noexcept;
    void setTextureProjection(int axis);
    int textureProjection() const noexcept;

    // --- In-viewport modeling interaction ---
    //
    // The viewer never decides what a click means: the left button becomes
    // either a body-face pick or a point on the active sketch plane, and both
    // are reported as signals. The tool state machine lives in the window.
    void setViewportTool(ViewportTool tool);
    ViewportTool viewportTool() const noexcept;

    // While sketch interaction is on, a left click resolves against the sketch
    // instead of the body.
    void setSketchInteractionEnabled(bool enabled);
    bool sketchInteractionEnabled() const noexcept;

    // Plane that drawing tools project a click onto while a sketch is open.
    void setSketchPlane(const sketchapp::PlaneFrame& frame);
    void clearSketchPlane();

    // Turns the camera onto the sketch plane: it looks straight down the plane
    // normal in an orthographic projection, with the plane's own Y axis pointing
    // up, so a sketch reads as a flat 2D drawing. The window restores the 3D view
    // it saved before the sketch on exit.
    void alignToSketchPlane(const sketchapp::PlaneFrame& frame, bool fitSketch = false);

    // Whether the open sketch already owns a vertex at the given sketch position.
    // A drawing tool uses it to tell a click that landed on existing geometry from
    // one that has to become a new point entity.
    bool hasSketchVertexAt(const modeling::Point2D& point, double tolerance) const;

    // Translucent overlay on a picked body face; pass a negative index to clear.
    void highlightFace(int faceId);
    void clearFaceHighlight();

    // The three datum planes are the sketch-plane picking targets of the model
    // mode, so they are shown whenever no sketch is being edited and hidden as
    // soon as drawing starts on them.
    void setDatumPlanesVisible(bool visible);
    void highlightDatumPlane(modeling::DatumPlane plane);
    void clearDatumPlaneHighlight();

    // Rubber band: after the first click of a two-click tool the viewer follows
    // the cursor and previews the geometry the tool would create.
    void setSketchDraftAnchor(const modeling::Point2D& anchor);
    void clearSketchDraft();

public slots:
    void resetCamera();
    void rotateCamera(double azimuthDegrees, double elevationDegrees);
    void setStandardView(CameraController::StandardView view);
    void applyCamera(const CameraParameters& parameters);
    void setParallelProjection(bool enabled);

    void setObjectTransform(double px, double py, double pz,
                            double rx, double ry, double rz,
                            double sx, double sy, double sz);
    void setObjectVisible(bool visible);
    void setObjectRepresentation(int representation);
    void setObjectOpacity(double opacity);
    void setObjectColor(const QColor& color);
    void setObjectMetallic(double metallic);
    void setObjectRoughness(double roughness);
    void setObjectMaterialPreview(bool enabled);
    void setBackgroundColor(const QColor& color);
    QColor backgroundColor() const;
    QColor backgroundColor2() const;
    bool gradientBackground() const;
    void setBackgroundGradient(bool enabled, const QColor& secondary);
    void setLightingEnabled(bool enabled);
    void setPointCloudVisible(bool visible);
    void setPointCloudPointSize(double size);

signals:
    void boxReferencePicked(int anchor);
    void boxReferenceSelectionCancelled();
    void sketchInteractionChanged(bool enabled);
    void objectVisibilityChanged(bool visible);
    void objectTransformChanged();
    void captureViewportResized();
    void pointCloudVisibilityChanged(bool visible);
    // Native geometry publication; consumers retain their own OCCT handle.
    void bodyShapeChanged(const TopoDS_Shape& shape);
    void pointCloudSurfaceDisplayChanged();
    void boundaryInspectionClosed();
    // Region of the fitted surface clicked in the viewport; 0 when the click did
    // not land on a displayed surface. Emitted on every click so the picked face
    // name stays current even when the selection itself does not change.
    void pointCloudFacePicked(int region);
    void pointCloudLoaded();
    void cameraChanged(const CameraParameters& parameters);

    // The user is dragging the camera with the right button. A pan translates
    // the camera instead of orbiting it, which is the one camera move that has
    // to survive whatever the panels think the pose should be.
    void cameraPanned();

    // Body face under the cursor, with its exact model-space plane when it is
    // planar. Only emitted while sketch interaction is off.
    void facePicked(int faceId, bool planar, const sketchapp::PlaneFrame& plane);
    void emptyPicked();

    // One of the three datum planes was clicked in the viewport.
    void datumPlanePicked(modeling::DatumPlane plane);

    // Sketch hit under the cursor (Select tool), and a point on the sketch
    // plane (drawing tools).
    void sketchEntityPicked(modeling::SketchEntityId entityId);
    void sketchSelectionCleared();
    void sketchPointRequested(modeling::Point2D point);
    void sketchCancelled();

    // The Delete key was pressed while a sketch is being edited. The viewer has
    // no idea what is selected - the window owns the selection - so it only asks
    // for the removal and lets the window resolve it.
    void sketchDeleteRequested();

private:
    void resizeEvent(QResizeEvent* event) override;
    void setCaptureCoverageVisible(bool visible);
    void renderFrame(bool interacting);
    void refreshAssemblyBoundaries();
    void alignCameraToPlane(vtkRenderer* renderer, const double center[3], const double normal[3],
                            const double up[3], double distance, double halfHeight);
    static void onCameraModified(vtkObject* caller, unsigned long eventId,
                                 void* clientData, void* callData);
    void createOrientationAxes();
    void publishCameraChange();
    void beginCameraInteraction();
    void endCameraInteraction();

    void onLeftButtonPressed(int x, int y);
    void onMouseMoved(int x, int y);
    void onCancelRequested();
    void onKeyPressed(const std::string& keySym);

    bool sketchPointAt(int x, int y, modeling::Point2D& point);
    // Projection of a display position onto the sketch plane, snapped onto an
    // existing vertex when one is within a few pixels. A snapped point is that
    // vertex's exact coordinates, so the caller can recognise it as existing.
    bool snapSketchPointAt(int x, int y, modeling::Point2D& point);
    bool pickBodyFaceAt(int x, int y, int& faceId, sketchapp::PlaneFrame& plane,
                        bool& planar);
    int pickPointCloudRegionAt(int x, int y);
    bool pickDatumPlaneAt(int x, int y, modeling::DatumPlane& plane);
    bool pickSketchEntityAt(int x, int y, modeling::SketchEntityId& entityId);

    // Bounds of everything the user actually modeled, which is what the camera
    // is fitted to. False when the scene has no such geometry yet.
    bool sceneBounds(double bounds[6]);
    const PointCloudSelection& pointCloudSelection() const { return m_pointCloudDocument->selection(); }
    void syncPointCloud();
    void refreshPointCloudSelection();

    vtkSmartPointer<vtkGenericOpenGLRenderWindow> m_renderWindow;
    vtkSmartPointer<vtkRenderer> m_renderer;
    vtkSmartPointer<vtkRenderer> m_referenceRenderer;
    BoxReferenceActor m_boxReferenceActor;
    bool m_referenceSelection = false;
    vtkSmartPointer<SketchInteractorStyle> m_interactorStyle;
    BodyActor m_bodyActor;
    vtkSmartPointer<vtkActor> m_captureCoverageActor;
    ProjectionPreviewActor m_projectionPreview;
    ProjectionPreviewActor m_cadSolidPreview;
    std::vector<vtkSmartPointer<vtkActor>> m_cadSurfacePreviews;
    std::vector<vtkSmartPointer<vtkActor>> m_inspectionActors;
    bool m_hasCadSolidPreview = false;
    bool m_hasProjectionPreview = false;
    TopoDS_Shape m_displayedBody;
    int m_pickedFaceId = -1;
    modeling::Vec3 m_pickedModelPoint;
    QString m_bodyTexturePath;
    quint64 m_bodyRevision = 0;
    PointCloudActor m_pointCloudActor;
    vtkSmartPointer<vtkRenderer> m_boundaryInspectionRenderer;
    std::array<vtkSmartPointer<vtkActor>, 4> m_boundaryInspectionActors;
    vtkSmartPointer<vtkActor> m_boundaryContourActor;
    vtkSmartPointer<vtkActor> m_boundaryResidualActor;
    quint64 m_boundaryInspectionRevision = 0;
    vtkSmartPointer<vtkActor> m_assemblyBoundaryActor;
    int m_boundaryPointCount=0;
    std::size_t m_assemblyBoundarySegments=0;
    std::vector<std::array<double,6>> m_assemblyBoundaryLines;
    std::vector<bool> m_assemblyBoundaryClosed;
    std::vector<int> m_assemblyBoundaryRegions;
    bool m_showAllAssemblyBoundaries=false;
    quint64 m_boundaryRevision=0;
    PointCloudDocument* const m_pointCloudDocument;
    bool m_pointCloudVisible = true;
    SketchActor m_sketchActor;
    DatumPlaneActor m_datumPlanes;
    vtkSmartPointer<vtkAxesActor> m_axesActor;
    vtkSmartPointer<vtkOrientationMarkerWidget> m_orientationWidget;
    vtkSmartPointer<vtkCallbackCommand> m_cameraCallback;
    unsigned long m_cameraObserverTag = 0;
    QTimer m_cameraNotifyTimer;
    QTimer m_renderTimer;
    bool m_cameraDirty = false;
    bool m_cameraInteracting = false;
    bool m_interactionFrameRendered = false;

    ViewportTool m_tool = ViewportTool::Select;
    bool m_sketchInteraction = false;
    bool m_hasSketchPlane = false;
    sketchapp::PlaneFrame m_sketchPlane;
    std::optional<modeling::Point2D> m_draftAnchor;

    // Editing aids, kept so captureImage() can put them back exactly as they
    // were after taking them out of the photographed frame.
    int m_highlightedFace = -1;
    bool m_datumPlanesVisible = false;
};
