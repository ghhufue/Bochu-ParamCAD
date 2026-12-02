cmake_minimum_required(VERSION 3.24)

set(PARAMCAD_VERSION_FILE "${CMAKE_CURRENT_SOURCE_DIR}/VERSION")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${PARAMCAD_VERSION_FILE}")
file(READ "${PARAMCAD_VERSION_FILE}" PARAMCAD_VERSION)
string(STRIP "${PARAMCAD_VERSION}" PARAMCAD_VERSION)
if(NOT PARAMCAD_VERSION MATCHES "^[0-9]+[.][0-9]+[.][0-9]+$")
    message(FATAL_ERROR "ParamCAD Studio VERSION must contain major.minor.patch")
endif()
project(CadPointCloudClient VERSION "${PARAMCAD_VERSION}" LANGUAGES CXX)

find_package(Git QUIET)
set(PARAMCAD_CONFIGURED_GIT_COMMIT "")
set(PARAMCAD_CONFIGURED_SOURCE_STATE "unknown")
if(GIT_EXECUTABLE)
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${CMAKE_CURRENT_SOURCE_DIR}/../.." rev-parse --verify HEAD
        RESULT_VARIABLE configured_head_result
        OUTPUT_VARIABLE configured_head
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    if(configured_head_result STREQUAL "0" AND configured_head MATCHES "^[0-9a-f]+$")
        set(PARAMCAD_CONFIGURED_GIT_COMMIT "${configured_head}")
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" -C "${CMAKE_CURRENT_SOURCE_DIR}/../.." status --porcelain --untracked-files=normal
            RESULT_VARIABLE configured_status_result
            OUTPUT_VARIABLE configured_status
            ERROR_QUIET)
        if(configured_status_result STREQUAL "0")
            if(configured_status STREQUAL "")
                set(PARAMCAD_CONFIGURED_SOURCE_STATE "clean")
            else()
                set(PARAMCAD_CONFIGURED_SOURCE_STATE "dirty")
            endif()
        endif()
    endif()
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/config/GenerateBuildInfo.cmake")
set(PARAMCAD_BUILD_INFO_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated/$<CONFIG>")
set(PARAMCAD_BUILD_INFO_STAMP "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/paramcad_build_info/$<CONFIG>.stamp")
add_custom_target(paramcad_build_info)
add_custom_command(TARGET paramcad_build_info PRE_BUILD
    COMMAND "${CMAKE_COMMAND}"
        "-DREPOSITORY_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
        "-DGIT_EXECUTABLE=${GIT_EXECUTABLE}"
        "-DCONFIGURED_GIT_COMMIT=${PARAMCAD_CONFIGURED_GIT_COMMIT}"
        "-DCONFIGURED_SOURCE_STATE=${PARAMCAD_CONFIGURED_SOURCE_STATE}"
        "-DPRODUCT_VERSION=${PROJECT_VERSION}"
        "-DBUILD_CONFIGURATION=$<CONFIG>"
        "-DOUTPUT_DIRECTORY=${PARAMCAD_BUILD_INFO_DIR}"
        "-DBUILD_INFO_STAMP=${PARAMCAD_BUILD_INFO_STAMP}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/config/GenerateBuildInfo.cmake"
    VERBATIM)

option(CAD_CLIENT_BUILD_TESTS "Build ParamCAD Studio I/O tests" OFF)
option(CAD_CLIENT_BUILD_CAPTURE_TESTS "Build structured-light rendering contract tests" OFF)
option(CAD_CLIENT_BUILD_VALIDATION_TOOLS "Build standard STEP and CAD validation tools" OFF)
option(CAD_CLIENT_BUILD_MODULE_CLIS "Build the unified pcad command line client" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

set(CAD_CLIENT_LOCAL_VTK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../deps/vtk-9.7.0")
if(EXISTS "${CAD_CLIENT_LOCAL_VTK_ROOT}/lib/cmake/vtk-9.7/vtk-config.cmake")
    list(PREPEND CMAKE_PREFIX_PATH "${CAD_CLIENT_LOCAL_VTK_ROOT}")
endif()

# The repository-local OpenCASCADE SDK lives next to the VTK one. Only set the
# default when the caller did not point CMake at another OCCT build.
set(CAD_CLIENT_LOCAL_OCCT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../deps/occt-8.0.1")
if(NOT OpenCASCADE_DIR AND EXISTS "${CAD_CLIENT_LOCAL_OCCT_ROOT}/cmake/OpenCASCADEConfig.cmake")
    set(OpenCASCADE_DIR "${CAD_CLIENT_LOCAL_OCCT_ROOT}/cmake" CACHE PATH
        "Directory that contains OpenCASCADEConfig.cmake")
endif()

# The parametric modeling core is consumed as a normal CMake subproject; the
# client never re-lists the OpenCASCADE libraries it needs.
set(CAD_MODEL_CORE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/../../core/parametric_modeling"
    "${CMAKE_CURRENT_BINARY_DIR}/cad_model_core"
)

# Point-cloud reconstruction is the bridge from observed points to the modeling
# core. Its own test target is not built here: the client consumes the library.
set(GEOMETRIC_RECONSTRUCTION_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/../../core/geometric_reconstruction"
    "${CMAKE_CURRENT_BINARY_DIR}/geometric_reconstruction"
)
if(CAD_CLIENT_BUILD_TESTS)
    enable_testing()
    include("${CMAKE_CURRENT_SOURCE_DIR}/../../core/geometric_reconstruction/cmake/BoundaryTests.cmake")
    add_reconstruction_boundary_tests()
    add_executable(surface_support_validation_test ../../core/geometric_reconstruction/tests/analysis/surface_support_validation_test.cpp)
    target_link_libraries(surface_support_validation_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    add_test(NAME surface_support_validation_test COMMAND surface_support_validation_test)
    set_tests_properties(surface_support_validation_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(native_performance_benchmark ../../tools/benchmarks/native_performance.cpp)
    target_link_libraries(native_performance_benchmark PRIVATE GeometricReconstruction::GeometricReconstruction)
    target_link_directories(native_performance_benchmark PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    add_executable(surface_analysis_test ../../core/geometric_reconstruction/tests/analysis/surface_analysis_test.cpp)
    target_link_libraries(surface_analysis_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    target_include_directories(surface_analysis_test PRIVATE ${OpenCASCADE_INCLUDE_DIR} "${CMAKE_CURRENT_SOURCE_DIR}/../../core/geometric_reconstruction/src")
    target_link_directories(surface_analysis_test PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    add_test(NAME surface_analysis_test COMMAND surface_analysis_test)
    add_executable(plane_support_recovery_test ../../core/geometric_reconstruction/tests/analysis/plane_support_recovery_test.cpp)
    target_link_libraries(plane_support_recovery_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    target_link_directories(plane_support_recovery_test PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    add_test(NAME plane_support_recovery_test COMMAND plane_support_recovery_test)
    set_tests_properties(plane_support_recovery_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(module_settings_test ../../core/geometric_reconstruction/tests/settings/module_settings_test.cpp)
    add_executable(closed_brep_test ../../core/geometric_reconstruction/tests/closed_brep_test.cpp)
    target_link_libraries(closed_brep_test PRIVATE GeometricReconstruction::BrepClosure)
    add_test(NAME closed_brep_test COMMAND closed_brep_test)
    set_tests_properties(closed_brep_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}")
    target_link_libraries(module_settings_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    target_include_directories(module_settings_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../core/geometric_reconstruction/src")
    target_compile_definitions(module_settings_test PRIVATE
        RECONSTRUCTION_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    add_test(NAME module_settings_test COMMAND module_settings_test)
    include("${CMAKE_CURRENT_SOURCE_DIR}/../../core/geometric_reconstruction/cmake/RegressionSources.cmake")
    add_executable(geometric_reconstruction_regression_test ${GEOMETRIC_RECONSTRUCTION_REGRESSION_SOURCES})
    target_link_libraries(geometric_reconstruction_regression_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    target_compile_definitions(geometric_reconstruction_regression_test PRIVATE
        RECONSTRUCTION_TEST_OUTPUT_DIR="${CMAKE_CURRENT_BINARY_DIR}/shared-surface-regression")
    add_test(NAME geometric_reconstruction_regression_test COMMAND geometric_reconstruction_regression_test)
    set_tests_properties(surface_analysis_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    set_tests_properties(geometric_reconstruction_regression_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
endif()

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Gui Widgets Network LinguistTools)
find_package(OpenCASCADE REQUIRED)
include(config/ReconstructionCacheVersions.cmake)
add_library(ParamCADReconstructionCache STATIC src/io/ReconstructionCache.cpp)
target_include_directories(ParamCADReconstructionCache PUBLIC src PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}/generated" "${PARAMCAD_BUILD_INFO_DIR}")
target_link_libraries(ParamCADReconstructionCache PUBLIC Qt6::Core
    GeometricReconstruction::GeometricReconstruction)
add_dependencies(ParamCADReconstructionCache paramcad_build_info)
if(MSVC)
    target_compile_options(ParamCADReconstructionCache PRIVATE /W4 /permissive- /utf-8)
endif()
if(CAD_CLIENT_BUILD_VALIDATION_TOOLS OR CAD_CLIENT_BUILD_TESTS)
    add_executable(surface_support_bundle_validation ../../tools/validation/native/SurfaceSupportBundleValidation.cpp)
    target_sources(surface_support_bundle_validation PRIVATE src/io/PointCloudAnalysis.cpp src/io/PointCloudAdapter.cpp
        src/io/AnalysisBundleExporter.cpp resources/analysis_export.qrc src/core/PointCloudSelection.cpp
        src/core/PointCloudEdits.cpp src/core/PointCloudRelations.cpp src/io/PlyWriter.cpp)
    target_include_directories(surface_support_bundle_validation PRIVATE src)
    target_link_libraries(surface_support_bundle_validation PRIVATE GeometricReconstruction::GeometricReconstruction Qt6::Core
        ParamCADSurfaceMeshing ParamCADReconstructionCache VTK::CommonCore VTK::CommonDataModel)
    if(MSVC)
        target_compile_options(surface_support_bundle_validation PRIVATE /W4 /permissive- /utf-8)
    endif()
endif()
# OpenCASCADE is resolved here as well as inside CadModelCore because the client
# names the STEP data-exchange toolkits its importer uses directly.
find_package(VTK REQUIRED COMPONENTS
    CommonCore
    CommonDataModel
    FiltersSources
    GUISupportQt
    ImagingCore
    InteractionStyle
    InteractionWidgets
    IOImage
    RenderingAnnotation
    RenderingCore
    RenderingOpenGL2
)

add_library(ParamCADSurfaceMeshing STATIC src/rendering/PointCloudSurfaceMesh.cpp src/rendering/PlanarSurfaceDomain.cpp)
target_include_directories(ParamCADSurfaceMeshing PRIVATE src)
target_link_libraries(ParamCADSurfaceMeshing PRIVATE Qt6::Core VTK::CommonCore VTK::CommonDataModel
    GeometricReconstruction::GeometricReconstruction ContourFitting::ContourFitting CGAL::CGAL)
if(MSVC)
    target_compile_options(ParamCADSurfaceMeshing PRIVATE /W4 /permissive- /utf-8)
endif()

if(CAD_CLIENT_BUILD_TESTS)
    add_executable(rendering_performance_benchmark ../../tools/benchmarks/rendering_performance.cpp
        src/rendering/BodyActor.cpp src/rendering/OcctShapeTessellator.cpp)
    target_include_directories(rendering_performance_benchmark PRIVATE src)
    target_link_directories(rendering_performance_benchmark PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(rendering_performance_benchmark PRIVATE Qt6::Widgets ${VTK_LIBRARIES}
        CadModelCore::CadModelCore TKMesh)
    vtk_module_autoinit(TARGETS rendering_performance_benchmark MODULES ${VTK_LIBRARIES})
    add_test(NAME rendering_quality_test COMMAND rendering_performance_benchmark full)
    set_tests_properties(rendering_quality_test PROPERTIES TIMEOUT 90
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(point_cloud_rendering_test tests/point_cloud_rendering_test.cpp
        src/rendering/PointCloudActor.cpp src/core/PointCloudSelection.cpp
        src/core/PointCloudEdits.cpp src/core/PointCloudRelations.cpp src/io/PlyWriter.cpp)
    target_include_directories(point_cloud_rendering_test PRIVATE src)
    target_link_directories(point_cloud_rendering_test PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(point_cloud_rendering_test PRIVATE Qt6::Core ${VTK_LIBRARIES}
        GeometricReconstruction::GeometricReconstruction ParamCADSurfaceMeshing)
    vtk_module_autoinit(TARGETS point_cloud_rendering_test MODULES ${VTK_LIBRARIES})
    add_test(NAME point_cloud_rendering_test COMMAND point_cloud_rendering_test)
    set_tests_properties(point_cloud_rendering_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
endif()

add_library(ParamCADCapture STATIC
    src/capture/CaptureJson.cpp
    src/capture/CaptureJob.h src/capture/CaptureJob.cpp
    src/capture/RenderBackend.h
    src/capture/VtkProjectionBackend.h src/capture/VtkProjectionBackend.cpp
    src/capture/MitsubaBackend.h src/capture/MitsubaBackend.cpp
    src/capture/CaptureSessionController.h src/capture/CaptureSessionController.cpp
    src/capture/ScanPlanner.h src/capture/ScanPlanner.cpp
    src/capture/QualityEvaluation.h src/capture/QualityEvaluation.cpp
)
target_include_directories(ParamCADCapture PUBLIC src)
target_link_libraries(ParamCADCapture PUBLIC Qt6::Core Qt6::Gui
    VTK::CommonCore VTK::CommonDataModel VTK::RenderingCore VTK::RenderingOpenGL2)
vtk_module_autoinit(TARGETS ParamCADCapture MODULES VTK::RenderingOpenGL2)
if(MSVC)
    target_compile_options(ParamCADCapture PRIVATE /W4 /permissive- /utf-8)
endif()

if(CAD_CLIENT_BUILD_CAPTURE_TESTS)
    enable_testing()
    add_executable(structured_light_render_test tests/structured_light_render_test.cpp)
    target_link_libraries(structured_light_render_test PRIVATE ParamCADCapture Qt6::Widgets)
    vtk_module_autoinit(TARGETS structured_light_render_test MODULES VTK::RenderingOpenGL2)
    if(MSVC)
        target_compile_options(structured_light_render_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME structured_light_render_test COMMAND structured_light_render_test)
    set_tests_properties(structured_light_render_test PROPERTIES TIMEOUT 90
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(structured_light_mitsuba_test tests/structured_light_mitsuba_test.cpp)
    target_link_libraries(structured_light_mitsuba_test PRIVATE ParamCADCapture Qt6::Core Qt6::Gui)
    if(MSVC)
        target_compile_options(structured_light_mitsuba_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME structured_light_mitsuba_test COMMAND structured_light_mitsuba_test)
    set_tests_properties(structured_light_mitsuba_test PROPERTIES TIMEOUT 90
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
endif()

qt_add_executable(CadPointCloudClient WIN32
    src/main.cpp
    resources/app.qrc
    src/app/MainWindow.h
    src/app/MainWindow.cpp
    src/app/BrepInspectionTab.cpp
    src/app/BrepInspectionTab.h
    src/app/MainWindowCommands.cpp
    src/app/ParametricModelingTab.h
    src/app/ParametricModelingTab.cpp
    src/app/PlanarJunctionPanel.h
    src/app/PlanarJunctionPanel.cpp
    src/app/FacePhotoDialog.h
    src/app/FacePhotoDialog.cpp
    src/app/FacePhotoVisibility.h
    src/app/FacePhotoVisibility.cpp
    src/app/ImageEvidenceDetector.h
    src/io/CalibratedPhotoSet.h
    src/io/CalibratedPhotoSet.cpp
    src/io/PreparedPhotoEdges.h
    src/io/PreparedPhotoEdges.cpp
    src/app/PointCloudWorkspaceCommands.cpp
    src/cli/CommandProtocol.cpp src/cli/CommandProtocol.h
    src/cli/StudioCommandServer.cpp src/cli/StudioCommandServer.h
    src/app/UiLanguage.h
    src/app/UiLanguage.cpp
    src/app/ShortcutSettings.h
    src/app/ShortcutSettings.cpp
    src/app/SchemaTranslation.h
    src/app/SchemaTranslation.cpp
    src/app/WorkspaceController.h
    src/app/CadReconstructionTask.h
    src/app/CadReconstructionTask.cpp src/app/BrepDepthEvidence.cpp
    src/app/CapturePlan.h
    src/app/CaptureSettings.h
    src/app/CaptureSettings.cpp
    src/app/SketchWorkspaceController.h
    src/app/SketchWorkspaceController.cpp
    src/app/PointCloudWorkspaceController.h
    src/app/PointCloudWorkspaceController.cpp
    src/app/PointCloudWorkspaceContour.cpp
    src/app/ProjectionDebugReport.cpp
    src/ui/HyperparameterSettings.cpp
    src/ui/panels/ProjectionSketchPanel.cpp
    src/app/CaptureWorkspaceController.h
    src/app/CaptureWorkspaceController.cpp
    src/app/ModelViewController.h
    src/app/ModelViewController.cpp
    src/app/ModelingController.h
    src/app/ModelingController.cpp
    src/app/FeatureEditingController.h
    src/app/FeatureEditingController.cpp
    src/app/CaptureController.h
    src/app/CaptureController.cpp
    src/app/ProjectController.h
    src/app/ProjectController.cpp
    src/app/ProjectPaths.h
    src/app/ProjectPaths.cpp
    src/app/ReconstructionController.h
    src/app/ReconstructionController.cpp
    src/core/Scene.h
    src/core/Scene.cpp
    src/core/PointCloudDocument.h
    src/core/PointCloudDocument.cpp
    src/core/PointCloudSelection.h
    src/core/PointCloudSelection.cpp
    src/core/PointCloudEdits.cpp src/io/PlyWriter.cpp
    src/core/PointCloudRelations.cpp
    src/core/CameraController.h
    src/core/CameraController.cpp
    src/core/OrbitCamera.h
    src/core/OrbitCamera.cpp
    src/core/SketchFrame.h
    src/core/SketchFrame.cpp
    src/core/TextParameterCommand.h src/core/TextParameterCommand.cpp
    src/io/FeatureCodec.h
    src/io/FeatureCodec.cpp
    src/io/ProjectStore.h
    src/io/ProjectStore.cpp
    src/core/PresentationState.h
    src/io/ModelLoader.h
    src/io/PointCloudAdapter.h
    src/io/PointCloudAdapter.cpp
    src/io/PointCloudMetadata.h
    src/io/PointCloudDownsampleStore.h
    src/io/PointCloudDownsampleStore.cpp
    src/io/PointCloudDownsampler.h
    src/io/PointCloudDownsampler.cpp
    src/io/PointCloudAnalysis.h
    src/io/PointCloudAnalysis.cpp
    src/io/AnalysisBundleExporter.h src/io/AnalysisBundleExporter.cpp
    src/io/AnalysisBundleReader.h src/io/AnalysisBundleReader.cpp
    resources/analysis_export.qrc
    src/io/StepModelLoader.h
    src/io/StepModelLoader.cpp
    src/io/StepModelExporter.h
    src/io/StepModelExporter.cpp
    src/io/PlyReader.h
    src/io/PlyReader.cpp
    src/io/CameraInfoBuilder.h
    src/io/CameraInfoBuilder.cpp
    src/rendering/BodyActor.h
    src/rendering/BodyActor.cpp
    src/rendering/ProjectedMaterialShader.h
    src/rendering/ProjectionPreviewActor.cpp
    src/rendering/BoxReferenceActor.h
    src/rendering/BoxReferenceActor.cpp
    src/rendering/DatumPlaneActor.h
    src/rendering/DatumPlaneActor.cpp
    src/rendering/PointCloudActor.h
    src/rendering/PointCloudActor.cpp
    src/rendering/SketchActor.h
    src/rendering/SketchActor.cpp
    src/rendering/OcctShapeTessellator.h
    src/rendering/OcctShapeTessellator.cpp
    src/ui/viewport/ViewportTool.h
    src/ui/viewport/SketchInteractorStyle.h
    src/ui/viewport/SketchInteractorStyle.cpp
    src/ui/viewport/VTKViewer.h
    src/ui/viewport/VTKViewer.cpp
    src/ui/viewport/VTKViewerBoundary.cpp
    src/ui/panels/ModelingPanel.h
    src/ui/panels/ModelingPanel.cpp
    src/ui/panels/FeatureDetailsPanel.h
    src/ui/panels/FeatureDetailsPanel.cpp
    src/ui/panels/FeatureEditorPanel.h
    src/ui/panels/FeatureEditorPanel.cpp
    src/ui/panels/TextParameterPanel.h src/ui/panels/TextParameterPanel.cpp
    src/ui/panels/ScenePanel.h
    src/ui/panels/ScenePanel.cpp
    src/ui/panels/PropertyPanel.h
    src/ui/panels/PropertyPanel.cpp
    src/ui/panels/PointCloudPanel.h
    src/ui/panels/PointCloudPanel.cpp
    src/ui/panels/ExternalTriggerPanel.h
    src/ui/panels/ExternalTriggerPanel.cpp
    src/ui/panels/PointCloudRelationsPanel.h
    src/ui/panels/PointCloudRelationsPanel.cpp
    src/ui/panels/CameraPanel.h
    src/ui/panels/CameraPanel.cpp
    src/ui/panels/CapturePanel.h
    src/ui/panels/CapturePanel.cpp
    src/ui/panels/ReconstructPanel.h
    src/ui/panels/ReconstructPanel.cpp
    src/ui/panels/RenderPanel.h
    src/ui/panels/RenderPanel.cpp
    src/ui/panels/SketchPanel.h
    src/ui/panels/SketchPanel.cpp
    src/ui/panels/SketchEntityPanel.h
    src/ui/panels/SketchEntityPanel.cpp
    src/ui/panels/SketchToolPalette.h
    src/ui/panels/SketchToolPalette.cpp
)

set_target_properties(CadPointCloudClient PROPERTIES
    OUTPUT_NAME "ParamCAD Studio"
)

# Interface catalogs. The .ts file is the maintained source of English text;
# qt_add_translations compiles it with lrelease and embeds the .qm under :/i18n,
# so the runtime does not depend on the translation file being deployed.
# IMMEDIATE_CALL avoids Qt's deferred wrapper, which splits on the space in the
# "ParamCAD Studio" directory name on this checkout.
qt_add_translations(CadPointCloudClient
    TS_FILES translations/paramcad_en.ts
    RESOURCE_PREFIX "/i18n"
    IMMEDIATE_CALL
)

if(WIN32)
    configure_file(resources/app-icon.rc.in
        "${CMAKE_CURRENT_BINARY_DIR}/app-icon.rc" @ONLY)
    target_sources(CadPointCloudClient PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/app-icon.rc")
    set_property(SOURCE "${CMAKE_CURRENT_BINARY_DIR}/app-icon.rc" APPEND PROPERTY
        OBJECT_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/resources/icons/paramcad-studio.ico")
endif()

target_include_directories(CadPointCloudClient PRIVATE src "${PARAMCAD_BUILD_INFO_DIR}")
add_dependencies(CadPointCloudClient paramcad_build_info)
# The STEP importer names OCCT toolkits directly; CadModelCore already
# contributes TKernel/TKBRep/TKTopAlgo and the OCCT include directories, so only
# the data-exchange and meshing toolkits are added on top of it.
target_link_directories(CadPointCloudClient PRIVATE ${OpenCASCADE_LIBRARY_DIR})
target_link_libraries(CadPointCloudClient PRIVATE
    ParamCADSurfaceMeshing
    ContourFitting::ContourFitting
    ParamCADCapture
    ParamCADReconstructionCache
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    Qt6::Network
    ${VTK_LIBRARIES}
    CadModelCore::CadModelCore
    GeometricReconstruction::GeometricReconstruction
    TKDE
    TKXSBase
    TKDESTEP
    TKMesh
)

if(MSVC)
    target_compile_options(CadPointCloudClient PRIVATE /W4 /permissive- /utf-8)
endif()

# The repository-local Qt/VTK/OpenCASCADE SDKs are not on PATH and Windows
# resolves dependency DLLs from the executable directory, so stage the runtime
# DLLs next to the binary.
if(WIN32)
    # CGAL is linked through a static library, so CMake's transitive runtime
    # scan does not consistently discover GMP. Locate the vcpkg runtime
    # explicitly so a normal developer build is launchable without a manual
    # DLL copy (the packaging script performs the same validation).
    find_file(CAD_CLIENT_GMP_RUNTIME
        NAMES gmp-10.dll
        PATHS "${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin"
        NO_DEFAULT_PATH
    )
    if(NOT CAD_CLIENT_GMP_RUNTIME)
        message(FATAL_ERROR
            "gmp-10.dll was not found in the active vcpkg x64-windows installation")
    endif()

    add_custom_command(TARGET CadPointCloudClient POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_RUNTIME_DLLS:CadPointCloudClient>
                "$<TARGET_FILE_DIR:CadPointCloudClient>"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${CAD_CLIENT_GMP_RUNTIME}"
                "$<TARGET_FILE_DIR:CadPointCloudClient>"
        COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${OpenCASCADE_BINARY_DIR}"
                "$<TARGET_FILE_DIR:CadPointCloudClient>"
        # Qt platform and style plugins live outside the Qt bin directory.
        COMMAND $<TARGET_FILE:Qt6::windeployqt>
                --no-translations
                "$<TARGET_FILE:CadPointCloudClient>"
        COMMAND_EXPAND_LISTS
        COMMENT "Staging Qt, VTK and OpenCASCADE runtime DLLs"
        VERBATIM
    )

    # Chinese is the source language, so the widgets catalog is the only Qt
    # catalog needed: it translates QDialogButtonBox and QMessageBox defaults.
    get_filename_component(CAD_CLIENT_QT_PREFIX "${Qt6_DIR}/../../.." ABSOLUTE)
    set(CAD_CLIENT_QT_TRANSLATIONS "${CAD_CLIENT_QT_PREFIX}/translations")
    if(EXISTS "${CAD_CLIENT_QT_TRANSLATIONS}/qtbase_zh_CN.qm")
        add_custom_command(TARGET CadPointCloudClient POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory
                    "$<TARGET_FILE_DIR:CadPointCloudClient>/translations"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${CAD_CLIENT_QT_TRANSLATIONS}/qtbase_zh_CN.qm"
                    "$<TARGET_FILE_DIR:CadPointCloudClient>/translations/"
            COMMENT "Staging the Qt Chinese widgets catalog"
            VERBATIM
        )
    endif()
endif()

vtk_module_autoinit(
    TARGETS CadPointCloudClient
    MODULES ${VTK_LIBRARIES}
)

if(CAD_CLIENT_BUILD_CAPTURE_TESTS)
    get_target_property(CAPTURE_CLIENT_TEST_SOURCES CadPointCloudClient SOURCES)
    list(REMOVE_ITEM CAPTURE_CLIENT_TEST_SOURCES src/main.cpp)
    add_executable(structured_light_client_test tests/structured_light_client_test.cpp ${CAPTURE_CLIENT_TEST_SOURCES})
    target_include_directories(structured_light_client_test PRIVATE src "${PARAMCAD_BUILD_INFO_DIR}")
    add_dependencies(structured_light_client_test paramcad_build_info)
    target_link_directories(structured_light_client_test PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(structured_light_client_test PRIVATE ParamCADCapture ParamCADSurfaceMeshing
        ParamCADReconstructionCache ContourFitting::ContourFitting Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Network
        ${VTK_LIBRARIES} CadModelCore::CadModelCore GeometricReconstruction::GeometricReconstruction
        TKDE TKXSBase TKDESTEP TKMesh)
    vtk_module_autoinit(TARGETS structured_light_client_test MODULES ${VTK_LIBRARIES})
    if(MSVC)
        target_compile_options(structured_light_client_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME structured_light_client_test COMMAND structured_light_client_test)
    set_tests_properties(structured_light_client_test PROPERTIES TIMEOUT 180
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
endif()

function(stage_module_configs target)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND}
            "-DMODULE_CONFIG_SOURCE_DIRECTORY=${CMAKE_CURRENT_SOURCE_DIR}/config"
            "-DMODULE_CONFIG_DIRECTORY=$<TARGET_FILE_DIR:${target}>/config"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/config/StageModuleConfigs.cmake"
        VERBATIM)
endfunction()
stage_module_configs(CadPointCloudClient)

if(CAD_CLIENT_BUILD_MODULE_CLIS)
    add_executable(pcad
        src/cli/pcad_main.cpp src/cli/CommandProtocol.cpp src/io/AnalysisBundleReader.cpp
        src/cli/OfflineCadCommands.cpp src/io/AssemblyDiagnostics.cpp
        src/cli/modules/ModuleCli.cpp src/cli/modules/pcad_preprocess.cpp
        src/cli/modules/pcad_detect.cpp src/cli/modules/pcad_analyze.cpp
        src/cli/modules/pcad_recognize.cpp src/cli/modules/pcad_assemble.cpp src/cli/modules/pcad_project.cpp
        src/app/CadReconstructionTask.h src/app/CadReconstructionTask.cpp src/app/BrepDepthEvidence.cpp
        src/app/ReconstructionController.h src/app/ReconstructionController.cpp src/app/ProjectPaths.cpp
        src/capture/CaptureJson.cpp
        src/core/PointCloudDocument.h src/core/PointCloudDocument.cpp
        src/core/PointCloudSelection.cpp src/core/PointCloudEdits.cpp src/core/PointCloudRelations.cpp
        src/io/PointCloudAnalysis.cpp
        src/io/CameraInfoBuilder.cpp src/io/ProjectStore.cpp src/io/FeatureCodec.cpp
        src/io/PlyReader.cpp src/io/PlyWriter.cpp src/io/PointCloudAdapter.cpp src/io/StepModelExporter.cpp)
    target_include_directories(pcad PRIVATE src "${PARAMCAD_BUILD_INFO_DIR}")
    add_dependencies(pcad paramcad_build_info)
    target_link_directories(pcad PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(pcad PRIVATE Qt6::Core Qt6::Gui Qt6::Network VTK::CommonCore VTK::CommonDataModel
        CadModelCore::CadModelCore ParamCADReconstructionCache GeometricReconstruction::GeometricReconstruction TKDE TKXSBase TKDESTEP)
    if(MSVC)
        target_compile_options(pcad PRIVATE /W4 /permissive- /utf-8)
    endif()
    stage_module_configs(pcad)
    if(WIN32)
        add_custom_command(TARGET pcad POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_RUNTIME_DLLS:pcad> "$<TARGET_FILE_DIR:pcad>"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CAD_CLIENT_GMP_RUNTIME}" "$<TARGET_FILE_DIR:pcad>"
            COMMAND ${CMAKE_COMMAND}
                "-DPCAD_EXECUTABLE=$<TARGET_FILE:pcad>" "-DPCAD_DIRECTORY=$<TARGET_FILE_DIR:pcad>"
                "-DPCAD_QT_BIN=${CAD_CLIENT_QT_PREFIX}/bin" "-DPCAD_OCCT_BIN=${OpenCASCADE_BINARY_DIR}"
                "-DPCAD_VTK_BIN=${CAD_CLIENT_LOCAL_VTK_ROOT}/bin"
                "-DPCAD_VCPKG_BIN=${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/bin"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/config/StageCliDependencies.cmake"
            COMMAND_EXPAND_LISTS VERBATIM)
    endif()
    # Building Studio always refreshes its matching CLI. The repository shim
    # follows this generated registration instead of guessing old build paths.
    add_custom_target(pcad_runtime_registration
        COMMAND ${CMAKE_COMMAND} "-DPCAD_EXECUTABLE=$<TARGET_FILE:pcad>"
            "-DPCAD_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
            -P "${CMAKE_CURRENT_SOURCE_DIR}/config/RegisterCliRuntime.cmake"
        DEPENDS pcad VERBATIM)
    add_dependencies(CadPointCloudClient pcad_runtime_registration)
    add_custom_command(TARGET pcad POST_BUILD
        COMMAND ${CMAKE_COMMAND} "-DPCAD_EXECUTABLE=$<TARGET_FILE:pcad>"
            "-DPCAD_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../.."
            -P "${CMAKE_CURRENT_SOURCE_DIR}/config/RegisterCliRuntime.cmake" VERBATIM)
endif()

if(CAD_CLIENT_BUILD_VALIDATION_TOOLS)
    find_package(Eigen3 CONFIG REQUIRED)
    add_executable(cad_reconstruction_validation
        ../../tools/validation/native/cad_reconstruction_validation.cpp
        ../../tools/validation/native/StepCloudSampler.cpp
        ../../tools/validation/native/SurfaceCoverageValidation.cpp
        ../../tools/validation/native/PlaneGrowthValidation.cpp
        ../../tools/validation/native/ObservedSurfaceFitting.cpp
        ../../tools/validation/native/PointCloudCadValidation.cpp
        src/cli/OfflineCadCommands.cpp src/io/AssemblyDiagnostics.cpp
        ../../tools/validation/native/AssemblyDiagnostics.cpp
        ../../tools/validation/native/ReconstructionContractStages.cpp
        ../../tools/validation/native/ReconstructionAnalysisStages.cpp
        ../../tools/validation/native/ReconstructionModelingStages.cpp
        ../../tools/validation/native/ReconstructionWorkflowStage.cpp
        ../../tools/validation/native/ReconstructionAssemblyStages.cpp
        ../../tools/validation/native/ReconstructionProjectionStages.cpp
        src/app/CadReconstructionTask.h src/app/CadReconstructionTask.cpp src/app/BrepDepthEvidence.cpp src/app/ProjectPaths.cpp
        src/io/ProjectStore.cpp src/io/FeatureCodec.cpp src/io/PlyWriter.cpp
        src/core/PointCloudDocument.h src/core/PointCloudDocument.cpp
        src/core/PointCloudSelection.cpp src/core/PointCloudEdits.cpp src/core/PointCloudRelations.cpp
        src/io/PointCloudAnalysis.cpp
        src/io/PlyReader.cpp
        src/io/PointCloudAdapter.cpp
        src/io/StepModelLoader.cpp
        src/io/StepModelExporter.cpp
    )
    target_include_directories(cad_reconstruction_validation PRIVATE src
        ../../core/geometric_reconstruction/src ../../core/parametric_modeling/src)
    target_link_directories(cad_reconstruction_validation PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(cad_reconstruction_validation PRIVATE
        Qt6::Core Qt6::Gui VTK::CommonCore VTK::CommonDataModel ParamCADReconstructionCache GeometricReconstruction::GeometricReconstruction Eigen3::Eigen TKDE TKXSBase TKDESTEP)
    stage_module_configs(cad_reconstruction_validation)
    if(MSVC)
        target_compile_options(cad_reconstruction_validation PRIVATE /W4 /permissive- /utf-8)
        # Native failures get a bounded symbolized JSON stack beside the report.
        target_compile_options(cad_reconstruction_validation PRIVATE /Zi)
        target_compile_options(GeometricReconstruction PRIVATE /Zi)
        target_link_options(cad_reconstruction_validation PRIVATE /DEBUG)
        target_link_libraries(cad_reconstruction_validation PRIVATE dbghelp)
    endif()
endif()

if(CAD_CLIENT_BUILD_TESTS)
    include(CTest)
    add_executable(surface_scene_test ../../core/geometric_reconstruction/tests/surface_scene_test.cpp)
    target_link_libraries(surface_scene_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    add_test(NAME surface_scene_test COMMAND surface_scene_test)
    set_tests_properties(surface_scene_test PROPERTIES
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}")

    add_executable(gusset_history_test ../../core/geometric_reconstruction/tests/gusset_history_test.cpp)
    target_link_libraries(gusset_history_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    add_test(NAME gusset_history_test COMMAND gusset_history_test)
    set_tests_properties(gusset_history_test PROPERTIES
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}")
    add_executable(side_hole_history_test ../../core/geometric_reconstruction/tests/side_hole_history_test.cpp)
    target_link_libraries(side_hole_history_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    add_test(NAME side_hole_history_test COMMAND side_hole_history_test)
    set_tests_properties(side_hole_history_test PROPERTIES
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}")
    add_executable(projection_stage_test ../../core/geometric_reconstruction/tests/projection_stage_test.cpp)
    target_include_directories(projection_stage_test PRIVATE ../../core/geometric_reconstruction/src)
    target_link_libraries(projection_stage_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    add_test(NAME projection_stage_test COMMAND projection_stage_test)
    set_tests_properties(projection_stage_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(assembly_reconstruction_test ../../core/geometric_reconstruction/tests/assembly_reconstruction_test.cpp)
    target_include_directories(assembly_reconstruction_test PRIVATE ../../core/geometric_reconstruction/src)
    target_link_libraries(assembly_reconstruction_test PRIVATE GeometricReconstruction::GeometricReconstruction)
    add_test(NAME assembly_reconstruction_test COMMAND assembly_reconstruction_test)
    set_tests_properties(assembly_reconstruction_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(profile_body_test tests/profile_body_test.cpp src/io/FeatureCodec.cpp)
    target_include_directories(profile_body_test PRIVATE src)
    target_link_libraries(profile_body_test PRIVATE Qt6::Core CadModelCore::CadModelCore)
    add_test(NAME profile_body_test COMMAND profile_body_test)
    set_tests_properties(profile_body_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(text_parameter_command_test tests/text_parameter_command_test.cpp src/core/TextParameterCommand.cpp)
    target_include_directories(text_parameter_command_test PRIVATE src)
    target_link_libraries(text_parameter_command_test PRIVATE Qt6::Core CadModelCore::CadModelCore)
    if(MSVC)
        target_compile_options(text_parameter_command_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME text_parameter_command_test COMMAND text_parameter_command_test)
    set_tests_properties(text_parameter_command_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(feature_details_test tests/feature_details_test.cpp
        src/ui/panels/TextParameterPanel.h src/ui/panels/TextParameterPanel.cpp
        src/ui/panels/FeatureEditorPanel.h src/ui/panels/FeatureEditorPanel.cpp
        src/ui/panels/FeatureDetailsPanel.h src/ui/panels/FeatureDetailsPanel.cpp
        src/ui/panels/ModelingPanel.h src/ui/panels/ModelingPanel.cpp
        src/core/SketchFrame.cpp)
    target_include_directories(feature_details_test PRIVATE src)
    target_link_libraries(feature_details_test PRIVATE Qt6::Widgets CadModelCore::CadModelCore)
    if(MSVC)
        target_compile_options(feature_details_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME feature_details_test COMMAND feature_details_test)
    set_tests_properties(feature_details_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(project_store_test tests/project_store_test.cpp
        src/io/ProjectStore.cpp src/io/FeatureCodec.cpp src/io/PlyWriter.cpp
        src/io/PlyReader.cpp src/io/PointCloudAdapter.cpp
        src/core/PointCloudDocument.h src/core/PointCloudDocument.cpp
        src/core/PointCloudSelection.cpp src/core/PointCloudEdits.cpp src/core/PointCloudRelations.cpp)
    target_include_directories(project_store_test PRIVATE src)
    target_link_libraries(project_store_test PRIVATE Qt6::Core Qt6::Gui
        VTK::CommonCore VTK::CommonDataModel CadModelCore::CadModelCore
        GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(project_store_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME project_store_test COMMAND project_store_test)
    set_tests_properties(project_store_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(step_model_exporter_test tests/step_model_exporter_test.cpp
        src/io/StepModelExporter.cpp src/io/StepModelLoader.cpp)
    target_include_directories(step_model_exporter_test PRIVATE src)
    target_link_directories(step_model_exporter_test PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(step_model_exporter_test PRIVATE
        Qt6::Core CadModelCore::CadModelCore TKDE TKXSBase TKDESTEP)
    if(MSVC)
        target_compile_options(step_model_exporter_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME step_model_exporter_test COMMAND step_model_exporter_test)
    set_tests_properties(step_model_exporter_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(point_cloud_document_test tests/point_cloud_document_test.cpp
        src/core/PointCloudDocument.h src/core/PointCloudDocument.cpp
        src/core/PointCloudSelection.cpp src/core/PointCloudEdits.cpp src/io/PlyWriter.cpp
        src/core/PointCloudRelations.cpp src/io/PlyReader.cpp)
    target_include_directories(point_cloud_document_test PRIVATE src)
    target_link_libraries(point_cloud_document_test PRIVATE
        Qt6::Core VTK::CommonCore VTK::CommonDataModel GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(point_cloud_document_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME point_cloud_document_test COMMAND point_cloud_document_test)
    set_tests_properties(point_cloud_document_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(cad_reconstruction_task_test tests/cad_reconstruction_task_test.cpp
        src/app/CadReconstructionTask.h src/app/CadReconstructionTask.cpp src/app/BrepDepthEvidence.cpp src/app/ProjectPaths.cpp
        src/io/PointCloudAdapter.cpp src/io/PlyReader.cpp)
    target_include_directories(cad_reconstruction_task_test PRIVATE src)
    target_link_libraries(cad_reconstruction_task_test PRIVATE
        Qt6::Core ParamCADReconstructionCache GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(cad_reconstruction_task_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME cad_reconstruction_task_test COMMAND cad_reconstruction_task_test)
    set_tests_properties(cad_reconstruction_task_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(point_cloud_relations_test tests/point_cloud_relations_test.cpp
        src/core/PointCloudSelection.cpp src/core/PointCloudEdits.cpp src/io/PlyWriter.cpp src/core/PointCloudRelations.cpp src/io/PlyReader.cpp)
    target_include_directories(point_cloud_relations_test PRIVATE src)
    target_link_libraries(point_cloud_relations_test PRIVATE Qt6::Core VTK::CommonCore VTK::CommonDataModel GeometricReconstruction::GeometricReconstruction)
    add_test(NAME point_cloud_relations_test COMMAND point_cloud_relations_test)
    add_executable(point_cloud_analysis_test tests/point_cloud_analysis_test.cpp
        src/io/PointCloudAnalysis.cpp src/io/PointCloudAdapter.cpp src/io/PlyReader.cpp)
    target_include_directories(point_cloud_analysis_test PRIVATE src)
    target_link_libraries(point_cloud_analysis_test PRIVATE
        Qt6::Core VTK::CommonCore VTK::CommonDataModel ParamCADReconstructionCache GeometricReconstruction::GeometricReconstruction)
    add_test(NAME point_cloud_analysis_test COMMAND point_cloud_analysis_test)
    if(MSVC)
        target_compile_options(point_cloud_relations_test PRIVATE /W4 /permissive- /utf-8)
        target_compile_options(point_cloud_analysis_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    set_tests_properties(point_cloud_relations_test point_cloud_analysis_test PROPERTIES TIMEOUT 120
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    add_executable(point_cloud_selection_test
        tests/point_cloud_selection_test.cpp
        src/core/PointCloudSelection.cpp
        src/core/PointCloudEdits.cpp src/io/PlyWriter.cpp
        src/core/PointCloudRelations.cpp
    )
    target_include_directories(point_cloud_selection_test PRIVATE src)
    target_link_libraries(point_cloud_selection_test PRIVATE Qt6::Core VTK::CommonCore VTK::CommonDataModel GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(point_cloud_selection_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME point_cloud_selection_test COMMAND point_cloud_selection_test)
    set_tests_properties(point_cloud_selection_test PROPERTIES
        ENVIRONMENT_MODIFICATION
            "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>"
    )
    add_executable(analysis_bundle_export_test tests/analysis_bundle_export_test.cpp
        src/io/AnalysisBundleExporter.cpp resources/analysis_export.qrc)
    target_include_directories(analysis_bundle_export_test PRIVATE src)
    target_link_libraries(analysis_bundle_export_test PRIVATE Qt6::Core VTK::CommonCore
        GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(analysis_bundle_export_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME analysis_bundle_export_test COMMAND analysis_bundle_export_test)
    set_tests_properties(analysis_bundle_export_test PROPERTIES ENVIRONMENT_MODIFICATION
        "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    # Exercise the actual window connections and VTK picking, not a second
    # wiring of the same widgets maintained only for tests.
    get_target_property(CAD_CLIENT_TEST_SOURCES CadPointCloudClient SOURCES)
    list(REMOVE_ITEM CAD_CLIENT_TEST_SOURCES src/main.cpp)
    foreach(interaction_test IN ITEMS cli_workspace_interaction_test point_cloud_interaction_test workspace_interaction_test project_interaction_test scene_interaction_test parameter_editing_test semantic_face_reference_test text_parameter_editing_test navigation_import_test camera_interaction_test)
        if(interaction_test STREQUAL "cli_workspace_interaction_test" AND NOT CAD_CLIENT_BUILD_MODULE_CLIS)
            continue()
        endif()
        add_executable(${interaction_test}
            tests/${interaction_test}.cpp ${CAD_CLIENT_TEST_SOURCES})
        target_include_directories(${interaction_test} PRIVATE src "${PARAMCAD_BUILD_INFO_DIR}")
        add_dependencies(${interaction_test} paramcad_build_info)
        target_link_directories(${interaction_test} PRIVATE ${OpenCASCADE_LIBRARY_DIR})
        target_link_libraries(${interaction_test} PRIVATE
            ParamCADSurfaceMeshing
            ContourFitting::ContourFitting
            ParamCADCapture ParamCADReconstructionCache Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Network ${VTK_LIBRARIES}
            CadModelCore::CadModelCore GeometricReconstruction::GeometricReconstruction
            TKDE TKXSBase TKDESTEP TKMesh)
        vtk_module_autoinit(TARGETS ${interaction_test} MODULES ${VTK_LIBRARIES})
        if(MSVC)
            target_compile_options(${interaction_test} PRIVATE /W4 /permissive- /utf-8)
        endif()
        if(interaction_test STREQUAL "cli_workspace_interaction_test")
            if(CAD_CLIENT_BUILD_MODULE_CLIS)
                add_dependencies(${interaction_test} pcad)
                add_test(NAME ${interaction_test} COMMAND ${interaction_test} $<TARGET_FILE:pcad>)
            endif()
        else()
            add_test(NAME ${interaction_test} COMMAND ${interaction_test})
        endif()
        set_tests_properties(${interaction_test} PROPERTIES TIMEOUT 60
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    endforeach()
    set_tests_properties(workspace_interaction_test PROPERTIES TIMEOUT 120)
    add_test(NAME confirmed_contour_brep_test COMMAND point_cloud_interaction_test --confirmed-contour-smoke)
    set_tests_properties(confirmed_contour_brep_test PROPERTIES TIMEOUT 90
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    if(CAD_CLIENT_BUILD_MODULE_CLIS)
        set_tests_properties(cli_workspace_interaction_test PROPERTIES TIMEOUT 120)
        add_executable(cli_transport_test tests/cli_transport_test.cpp src/cli/CommandProtocol.cpp src/cli/StudioCommandServer.cpp)
        target_include_directories(cli_transport_test PRIVATE src)
        target_link_libraries(cli_transport_test PRIVATE Qt6::Core Qt6::Network)
        add_dependencies(cli_transport_test pcad)
        if(MSVC)
            target_compile_options(cli_transport_test PRIVATE /utf-8)
        endif()
        add_test(NAME cli_transport_test COMMAND cli_transport_test $<TARGET_FILE:pcad>)
        set_tests_properties(cli_transport_test PROPERTIES TIMEOUT 60
            ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
    endif()
    add_executable(orbit_camera_test
        tests/orbit_camera_test.cpp
        src/core/OrbitCamera.cpp
    )
    target_include_directories(orbit_camera_test PRIVATE src)
    if(MSVC)
        target_compile_options(orbit_camera_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME orbit_camera_test COMMAND orbit_camera_test)

    add_executable(camera_info_builder_test
        tests/camera_info_builder_test.cpp
        src/core/OrbitCamera.cpp
        src/io/CameraInfoBuilder.cpp
    )
    target_include_directories(camera_info_builder_test PRIVATE src)
    target_link_libraries(camera_info_builder_test PRIVATE Qt6::Core)
    if(MSVC)
        target_compile_options(camera_info_builder_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME camera_info_builder_test COMMAND camera_info_builder_test)

    add_executable(face_photo_visibility_test tests/face_photo_visibility_test.cpp
        src/app/FacePhotoVisibility.cpp src/io/CalibratedPhotoSet.cpp src/io/CameraInfoBuilder.cpp)
    target_include_directories(face_photo_visibility_test PRIVATE src ../../core/parametric_modeling/include)
    target_link_libraries(face_photo_visibility_test PRIVATE
        Qt6::Core Qt6::Gui VTK::CommonCore VTK::CommonDataModel)
    if(MSVC)
        target_compile_options(face_photo_visibility_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME face_photo_visibility_test COMMAND face_photo_visibility_test)
    set_tests_properties(face_photo_visibility_test PROPERTIES ENVIRONMENT_MODIFICATION
        "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")

    add_executable(point_cloud_io_test
        tests/point_cloud_io_test.cpp
        src/io/PlyReader.cpp
        src/io/PointCloudAdapter.cpp
    )
    target_include_directories(point_cloud_io_test PRIVATE src)
    target_link_libraries(point_cloud_io_test PRIVATE
        Qt6::Core
        GeometricReconstruction::GeometricReconstruction
    )
    if(MSVC)
        target_compile_options(point_cloud_io_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME point_cloud_io_test COMMAND point_cloud_io_test)

    add_executable(point_cloud_downsample_test
        tests/point_cloud_downsample_test.cpp
        src/io/PlyReader.cpp
        src/io/PlyWriter.cpp
        src/io/PointCloudDownsampler.cpp
        src/io/PointCloudDownsampleStore.cpp
    )
    target_include_directories(point_cloud_downsample_test PRIVATE src)
    target_link_libraries(point_cloud_downsample_test PRIVATE Qt6::Core)
    if(MSVC)
        target_compile_options(point_cloud_downsample_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME point_cloud_downsample_test COMMAND point_cloud_downsample_test)

    # The STEP importer is a client-side reader, so it is tested where it lives.
    # OpenCASCADE also writes the sample it reads back, which keeps the repository
    # free of committed model binaries.
    add_executable(step_model_loader_test
        tests/step_model_loader_test.cpp
        src/io/StepModelLoader.cpp
    )
    target_include_directories(step_model_loader_test PRIVATE src)
    target_link_directories(step_model_loader_test PRIVATE ${OpenCASCADE_LIBRARY_DIR})
    target_link_libraries(step_model_loader_test PRIVATE
        Qt6::Core
        CadModelCore::CadModelCore
        TKDE
        TKXSBase
        TKDESTEP
    )
    if(MSVC)
        target_compile_options(step_model_loader_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME step_model_loader_test COMMAND step_model_loader_test)
    set_tests_properties(step_model_loader_test PROPERTIES
        ENVIRONMENT_MODIFICATION
            "PATH=path_list_prepend:${OpenCASCADE_BINARY_DIR}"
    )

    # The trigger front end must build its fields from external JSON and pass
    # them to the script; the test writes both fixtures at run time.
    add_executable(external_trigger_panel_test
        tests/external_trigger_panel_test.cpp
        src/ui/panels/ExternalTriggerPanel.cpp
        src/app/ProjectPaths.cpp
    )
    target_include_directories(external_trigger_panel_test PRIVATE src)
    target_link_libraries(external_trigger_panel_test PRIVATE Qt6::Core Qt6::Widgets
        GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(external_trigger_panel_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME external_trigger_panel_test COMMAND external_trigger_panel_test)
    set_tests_properties(external_trigger_panel_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")

    # Language resolution order (--lang, environment, stored preference) and
    # the normalization used by the Settings > Language menu.
    add_executable(ui_language_test tests/ui_language_test.cpp src/app/UiLanguage.cpp)
    target_include_directories(ui_language_test PRIVATE src)
    target_link_libraries(ui_language_test PRIVATE Qt6::Core)
    if(MSVC)
        target_compile_options(ui_language_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME ui_language_test COMMAND ui_language_test)
    set_tests_properties(ui_language_test PROPERTIES TIMEOUT 30
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")

    add_executable(shortcut_settings_test tests/shortcut_settings_test.cpp src/app/ShortcutSettings.cpp)
    target_include_directories(shortcut_settings_test PRIVATE src)
    target_link_libraries(shortcut_settings_test PRIVATE Qt6::Core Qt6::Widgets)
    if(MSVC)
        target_compile_options(shortcut_settings_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME shortcut_settings_test COMMAND shortcut_settings_test)
    set_tests_properties(shortcut_settings_test PROPERTIES TIMEOUT 30
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")

    # Every module title, group heading and field label in config/i18n/en.json.
    # Run with --dump-missing to list gaps while adding a module.
    add_executable(schema_translation_test tests/schema_translation_test.cpp
        src/app/SchemaTranslation.cpp src/app/UiLanguage.cpp src/app/CaptureSettings.cpp)
    target_include_directories(schema_translation_test PRIVATE src)
    target_compile_definitions(schema_translation_test PRIVATE
        SCHEMA_I18N_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/i18n/en.json")
    target_link_libraries(schema_translation_test PRIVATE
        Qt6::Core Qt6::Gui GeometricReconstruction::GeometricReconstruction)
    if(MSVC)
        target_compile_options(schema_translation_test PRIVATE /W4 /permissive- /utf-8)
    endif()
    add_test(NAME schema_translation_test COMMAND schema_translation_test)
    set_tests_properties(schema_translation_test PROPERTIES TIMEOUT 60
        ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:CadPointCloudClient>")
endif()
