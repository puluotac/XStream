cmake_minimum_required(VERSION 3.26)

project(ct_workstation VERSION 0.1.0 LANGUAGES CXX CUDA)

# Allow an explicit UTF-8 prefix when CMake compiler detection used a different
# Windows code page. This host only has the Chinese MSVC language pack.
set(CT_MSVC_INCLUDE_PREFIX "" CACHE STRING "Override localized MSVC showIncludes prefix")
if(MSVC AND NOT CT_MSVC_INCLUDE_PREFIX STREQUAL "")
    set(CMAKE_CL_SHOWINCLUDES_PREFIX "${CT_MSVC_INCLUDE_PREFIX}")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTORCC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

find_package(Qt6 6.6 REQUIRED COMPONENTS Core Gui Widgets Network)
find_package(OpenCV REQUIRED)
find_package(CUDAToolkit REQUIRED)

# Keep offline builds independent of the licensed DCAM SDK and runtime.
set(PVCAM_FOUND OFF)
set(DCAM_SDK_ROOT "" CACHE PATH "DCAM-SDK4 directory containing inc/ and lib/win64/")
if(DCAM_SDK_ROOT)
    if(NOT WIN32 OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
        message(FATAL_ERROR "BL13HB DCAM requires 64-bit Windows")
    endif()
    foreach(part inc/dcamapi4.h inc/dcamprop.h lib/win64/dcamapi.lib)
        if(NOT EXISTS "${DCAM_SDK_ROOT}/${part}")
            message(FATAL_ERROR "Missing DCAM-SDK4 file: ${part}")
        endif()
    endforeach()
    set(BL13HB_VARIANT "DCAM")
    set(CAMERA_WORKER src/hardware/camera/DcamCameraWorker.cpp)
    message(STATUS "BL13HB DCAM: ORCA-Flash4.0 V3, S7 ARIES with stored table 0")
else()
    set(BL13HB_VARIANT "offline")
    set(CAMERA_WORKER src/hardware/camera/PvcamCameraWorker.cpp)
    message(STATUS "BL13HB OFFLINE ONLY: no PVCAM and no hardware connections")
endif()

qt_standard_project_setup()

add_library(ct_workstation_cuda STATIC
    src/core/recon/Bp3dCudaBackend.h
    src/core/recon/Bp3dCudaBackend.cpp
    src/core/recon/GpuProjectionBatch.h
    src/core/recon/GpuProjectionBatch.cpp
    src/core/recon/GpuVectorBuffer.h
    src/core/recon/GpuVectorBuffer.cpp
    src/core/recon/IReconstructionVolume.h
    src/core/recon/GpuVolumeBuffer.h
    src/core/recon/GpuVolumeBuffer.cpp
    src/cuda/bp3d_kernel.cu
    src/cuda/preprocess_kernels.h
    src/cuda/preprocess_kernels.cu
    src/cuda/offline_tomo_kernels.h
    src/cuda/offline_tomo_kernels.cu
    src/cuda/stripe_removal_kernels.h
    src/cuda/stripe_removal_kernels.cu
    src/cuda/mosaic_fusion.h
    src/cuda/mosaic_fusion.cu
)

target_include_directories(ct_workstation_cuda
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ct_workstation_cuda
    PUBLIC
        Qt6::Core
        ${OpenCV_LIBS}
        CUDA::cudart
        CUDA::cufft
)

set_target_properties(ct_workstation_cuda PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
    CUDA_RESOLVE_DEVICE_SYMBOLS ON
)

set_source_files_properties(
    src/cuda/bp3d_kernel.cu
    src/cuda/preprocess_kernels.cu
    src/cuda/offline_tomo_kernels.cu
    src/cuda/stripe_removal_kernels.cu
    PROPERTIES COMPILE_OPTIONS "--use_fast_math"
)
set_source_files_properties(src/cuda/mosaic_fusion.cu PROPERTIES COMPILE_OPTIONS "--fmad=false")

add_library(ct_workstation_core STATIC
    src/app/ReconstructionController.h
    src/app/ReconstructionController.cpp
    src/core/acq/CtAcquisitionTypes.h
    src/core/acq/BeamQuality.h
    src/core/acq/BeamQuality.cpp
    src/core/acq/ContinuousTiming.h
    src/core/acq/ContinuousTiming.cpp
    src/core/acq/TimingProfileCache.h
    src/core/acq/TimingProfileCache.cpp
    src/core/acq/PvcamRingDiagnostics.h
    src/core/acq/PvcamRingDiagnostics.cpp
    src/core/acq/ContinuousFrameSink.h
    src/core/acq/ContinuousFrameRouter.h
    src/core/acq/ContinuousFrameRouter.cpp
    src/core/acq/FrameBufferPool.h
    src/core/acq/FrameBufferPool.cpp
    src/core/acq/CtReplayAcquisitionWorker.h
    src/core/acq/CtReplayAcquisitionWorker.cpp
    src/core/acq/CtTiffWriter.h
    src/core/acq/CtTiffWriter.cpp
    src/core/stitch/Mosaic.h
    src/core/stitch/MosaicRecovery.h
    src/core/stitch/MosaicRecovery.cpp
    src/core/stitch/MosaicRegistration.h
    src/core/stitch/MosaicRegistration.cpp
    src/core/stitch/MosaicGeometryCorrection.h
    src/core/stitch/MosaicGraph.h
    src/core/stitch/MosaicPairs.h
    src/core/stitch/MosaicPairs.cpp
    src/core/stitch/MosaicVolumeMatch.cpp
    src/core/stitch/MosaicVolumeMatch.h
    src/core/stitch/MosaicVolumeRegistration.cpp
    src/core/stitch/MosaicFusion.h
    src/core/stitch/MosaicFusion.cpp
    src/core/stitch/MosaicPipeline.h
    src/core/stitch/MosaicPipeline.cpp
    src/core/stitch/MosaicGpu.cpp
    src/core/stitch/MosaicGpu.h
    src/core/stitch/ProjectionPreview.cpp
    src/core/stitch/Mosaic.cpp
    src/core/config/AppConfig.h
    src/core/config/AppConfig.cpp
    src/core/recon/RingRemoval.h
    src/core/recon/RingRemoval.cpp
    src/core/common/GeometryVectorGenerator.h
    src/core/common/SliceGeometry.h
    src/core/io/ReconstructionRecord.h
    src/core/common/GeometryVectorGenerator.cpp
    src/core/common/PreviewRenderWorker.h
    src/core/common/PreviewRenderWorker.cpp
    src/core/common/PreviewSliceRenderer.h
    src/core/common/PreviewSliceRenderer.cpp
    src/core/common/ProjectionTypes.h
    src/core/cor/CorEstimatorFft.h
    src/core/cor/CorEstimatorFft.cpp
    src/core/io/FileProjectionSource.h
    src/core/io/FileProjectionSource.cpp
    src/core/io/ImageFileIo.h
    src/core/io/ImageFileIo.cpp
    src/core/acq/GratingLink.h
    src/core/acq/GratingLink.cpp
    src/hardware/camera/BoundedFrameQueue.h
    src/hardware/camera/BoundedFrameQueue.cpp
    src/hardware/camera/CameraFrame.h
    src/hardware/camera/PvcamCameraWorker.h
    ${CAMERA_WORKER}
    src/hardware/kohzu/S7Axes.h
    src/hardware/kohzu/KohzuController.h
    src/hardware/kohzu/KohzuController.cpp
    src/core/preprocess/FbpFilter1D.h
    src/core/preprocess/FbpFilter1D.cpp
    src/core/preprocess/CudaFftPlanCache.h
    src/core/preprocess/CudaFftPlanCache.cpp
    src/core/preprocess/ImageNormalizer.h
    src/core/preprocess/ImageNormalizer.cpp
    src/core/preprocess/PaganinProcessor.h
    src/core/preprocess/PaganinProcessor.cpp
    src/core/recon/CpuVolumeBuffer.h
    src/core/recon/CpuVolumeBuffer.cpp
    src/core/recon/ReconstructionRuntimeCache.h
    src/core/recon/ReconstructionRuntimeCache.cpp
    src/core/recon/OfflineTomoReconstruction.h
    src/core/recon/OfflineTomoReconstruction.cpp
    src/core/recon/GpuWorkPriority.h
    src/core/recon/ReconstructionWorker.h
    src/core/recon/ReconstructionWorker.cpp
    src/core/save/SaveWorker.h
    src/core/save/SaveWorker.cpp
)

target_include_directories(ct_workstation_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ct_workstation_core
    PUBLIC
        Qt6::Core
        Qt6::Gui
        Qt6::Network
        ${OpenCV_LIBS}
        ct_workstation_cuda
)

if(DCAM_SDK_ROOT)
    target_compile_definitions(ct_workstation_core PUBLIC CT_HAS_DCAM)
    target_include_directories(ct_workstation_core PRIVATE "${DCAM_SDK_ROOT}/inc")
    target_link_libraries(ct_workstation_core PRIVATE "${DCAM_SDK_ROOT}/lib/win64/dcamapi.lib")
endif()

if (PVCAM_FOUND)
    target_compile_definitions(ct_workstation_core
        PUBLIC
            CT_HAS_PVCAM
    )
    target_include_directories(ct_workstation_core
        PUBLIC
            "${PVCAM_INCLUDE_DIR}"
    )
    target_link_libraries(ct_workstation_core
        PUBLIC
            "${PVCAM_LIBRARY}"
    )
endif()

if(DCAM_SDK_ROOT)
    # Opt-in only. Ordinary CTest runs must never touch a physical camera.
    add_executable(ct_dcam_camera_test EXCLUDE_FROM_ALL tests/dcam_camera_test.cpp)
    target_link_libraries(ct_dcam_camera_test PRIVATE ct_workstation_core Qt6::Core)
endif()

qt_add_executable(ct_workstation_app
    src/app/main.cpp
    src/ui/ContrastHistogramWidget.h
    src/ui/ContrastHistogramWidget.cpp
    src/ui/MainWindow.h
    src/ui/MainWindow.cpp
    src/ui/MainWindowProjectionPreview.cpp
    src/ui/MainWindowMosaicReconstruction.cpp
    src/ui/MainWindowMosaic.cpp
    src/ui/MainWindowMosaicRecovery.cpp
    src/ui/MainWindowMosaicRecoverySmoke.cpp
    src/ui/ZoomPanImageView.h
    src/ui/ZoomPanImageView.cpp
)

if(DCAM_SDK_ROOT)
    target_sources(ct_workstation_app PRIVATE tests/dcam_ui_smoke.cpp)
endif()

# Identify the BL13HB checkout without inheriting a BL16U2 release tag.
execute_process(COMMAND git describe --always --dirty "--exclude=*" --abbrev=12
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    OUTPUT_VARIABLE CT_SOURCE_REVISION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(CT_SOURCE_REVISION STREQUAL "")
    set(CT_SOURCE_REVISION "unknown")
endif()
target_compile_definitions(ct_workstation_app
    PRIVATE
        CT_STREAM_VERSION=\"${PROJECT_VERSION}+BL13HB-${BL13HB_VARIANT}-${CT_SOURCE_REVISION}\"
)

target_link_libraries(ct_workstation_app
    PRIVATE
        Qt6::Core
        Qt6::Gui
        Qt6::Widgets
        ct_workstation_core
)

if (WIN32)
    # Keep the application and CTest binaries runnable outside a developer shell.
    if(TARGET opencv_world AND CMAKE_BUILD_TYPE STREQUAL "Release")
        file(GLOB ct_cuda_runtime
            "${CUDAToolkit_BIN_DIR}/x64/cufft64_*.dll" "${CUDAToolkit_BIN_DIR}/x64/cudart64_*.dll"
            "${CUDAToolkit_BIN_DIR}/cufft64_*.dll" "${CUDAToolkit_BIN_DIR}/cudart64_*.dll")
        add_custom_target(ct_runtime_dlls
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:opencv_world>"
                ${ct_cuda_runtime} "$<TARGET_FILE_DIR:ct_workstation_core>"
            VERBATIM)
        add_dependencies(ct_workstation_core ct_runtime_dlls)
    endif()
    get_target_property(QT_QMAKE_EXECUTABLE Qt6::qmake IMPORTED_LOCATION)
    if (QT_QMAKE_EXECUTABLE)
        get_filename_component(QT_BIN_DIR "${QT_QMAKE_EXECUTABLE}" DIRECTORY)
        set(WINDEPLOYQT_EXECUTABLE "${QT_BIN_DIR}/windeployqt.exe")
        set_target_properties(ct_workstation_app PROPERTIES
            VS_DEBUGGER_ENVIRONMENT "PATH=${QT_BIN_DIR};%PATH%"
        )

        if (EXISTS "${WINDEPLOYQT_EXECUTABLE}")
            add_custom_command(TARGET ct_workstation_app POST_BUILD
                COMMAND "${WINDEPLOYQT_EXECUTABLE}"
                    --dir "$<TARGET_FILE_DIR:ct_workstation_app>"
                    --no-translations
                    --no-system-d3d-compiler
                    "$<TARGET_FILE:ct_workstation_app>"
                COMMENT "Deploying Qt runtime with windeployqt"
                VERBATIM
            )
        endif()
    endif()
endif()

enable_testing()

add_executable(ct_grating_tests tests/grating_link_tests.cpp)
target_link_libraries(ct_grating_tests PRIVATE ct_workstation_core Qt6::Core Qt6::Network)
add_test(NAME ct_grating_tests COMMAND ct_grating_tests)
set_tests_properties(ct_grating_tests PROPERTIES TIMEOUT 40)

add_executable(ct_beam_quality_tests tests/beam_quality_tests.cpp)
target_link_libraries(ct_beam_quality_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_beam_quality_tests COMMAND ct_beam_quality_tests)
set_tests_properties(ct_beam_quality_tests PROPERTIES TIMEOUT 60)
add_executable(ct_mosaic_recovery_tests tests/mosaic_recovery_tests.cpp)
target_link_libraries(ct_mosaic_recovery_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_mosaic_recovery_tests COMMAND ct_mosaic_recovery_tests)
set_tests_properties(ct_mosaic_recovery_tests PROPERTIES TIMEOUT 90)
foreach(scenario IN ITEMS step fly compute chain)
    add_test(NAME ct_mosaic_resume_ui_${scenario}
        COMMAND ${CMAKE_COMMAND}
            "-DAPP=$<TARGET_FILE:ct_workstation_app>"
            "-DFIXTURE=$<TARGET_FILE:ct_mosaic_recovery_tests>"
            "-DPLUGIN_ROOT=${QT_BIN_DIR}/../plugins"
            "-DSCENARIO=${scenario}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/mosaic_resume_ui.cmake")
    set_tests_properties(ct_mosaic_resume_ui_${scenario} PROPERTIES
        TIMEOUT 480 RUN_SERIAL TRUE SKIP_REGULAR_EXPRESSION "Skipping GUI recovery")
endforeach()

add_executable(ct_workstation_tests
    tests/core_tests.cpp
)

target_include_directories(ct_workstation_tests
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ct_workstation_tests
    PRIVATE
        Qt6::Core
        ${OpenCV_LIBS}
        ct_workstation_core
)

add_test(NAME ct_workstation_tests COMMAND ct_workstation_tests)

add_executable(ct_ring_removal_tests tests/ring_removal_tests.cpp)
target_link_libraries(ct_ring_removal_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_ring_removal_tests COMMAND ct_ring_removal_tests)
set_tests_properties(ct_ring_removal_tests PROPERTIES TIMEOUT 90)

add_executable(ct_reconstruct_headless
    tools/ct_reconstruct_headless.cpp
)

target_include_directories(ct_reconstruct_headless
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ct_reconstruct_headless
    PRIVATE
        Qt6::Core
        ${OpenCV_LIBS}
        ct_workstation_core
)

add_executable(ct_pipeline_replay
    tools/ct_pipeline_replay.cpp
)

target_include_directories(ct_pipeline_replay
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ct_pipeline_replay
    PRIVATE
        Qt6::Core
        ${OpenCV_LIBS}
        ct_workstation_core
)

if (PVCAM_FOUND)
    add_executable(pvcam_smoke_test
        tools/pvcam_smoke_test.cpp
    )

    target_include_directories(pvcam_smoke_test
        PRIVATE
            "${PVCAM_INCLUDE_DIR}"
    )

    target_link_libraries(pvcam_smoke_test
        PRIVATE
            "${PVCAM_LIBRARY}"
    )

    add_executable(pvcam_capture_test
        tools/pvcam_capture_test.cpp
    )

    target_include_directories(pvcam_capture_test
        PRIVATE
            "${PVCAM_INCLUDE_DIR}"
            ${OpenCV_INCLUDE_DIRS}
    )

    target_link_libraries(pvcam_capture_test
        PRIVATE
            "${PVCAM_LIBRARY}"
            ${OpenCV_LIBS}
    )
elseif(NOT DCAM_SDK_ROOT)
    message(STATUS "BL13HB offline build: camera utilities omitted")
endif()

add_executable(ct_mosaic tools/ct_mosaic.cpp)
target_link_libraries(ct_mosaic PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_mosaic_tests COMMAND ct_mosaic --test)
add_executable(ct_s7_tests tests/s7_tests.cpp)
target_link_libraries(ct_s7_tests PRIVATE ct_workstation_core Qt6::Core Qt6::Network)
add_test(NAME ct_s7_tests COMMAND ct_s7_tests)
set_tests_properties(ct_s7_tests PROPERTIES TIMEOUT 40)

add_executable(ct_mosaic_motion_tests tests/mosaic_motion_tests.cpp)
target_link_libraries(ct_mosaic_motion_tests PRIVATE ct_workstation_core Qt6::Core Qt6::Network)
add_test(NAME ct_mosaic_motion_tests COMMAND ct_mosaic_motion_tests)
set_tests_properties(ct_mosaic_motion_tests PROPERTIES TIMEOUT 40)

add_executable(ct_mosaic_fly_tests tests/mosaic_fly_tests.cpp)
target_link_libraries(ct_mosaic_fly_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_mosaic_fly_tests COMMAND ct_mosaic_fly_tests)
set_tests_properties(ct_mosaic_fly_tests PROPERTIES TIMEOUT 90)

string(TOUPPER "${BL13HB_VARIANT}" BL13HB_SUFFIX)
set(CT_APP_OUTPUT_NAME "XStream_BL13HB_${BL13HB_SUFFIX}")
set_target_properties(ct_workstation_app PROPERTIES OUTPUT_NAME "${CT_APP_OUTPUT_NAME}")

add_executable(ct_projection_preview_tests tests/projection_preview_tests.cpp)
target_link_libraries(ct_projection_preview_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_projection_preview_tests COMMAND ct_projection_preview_tests)
set_tests_properties(ct_projection_preview_tests PROPERTIES TIMEOUT 120)

add_executable(ct_mosaic_fbp_geometry_tests tests/mosaic_fbp_geometry_tests.cpp)
target_link_libraries(ct_mosaic_fbp_geometry_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_mosaic_fbp_geometry_tests COMMAND ct_mosaic_fbp_geometry_tests)
set_tests_properties(ct_mosaic_fbp_geometry_tests PROPERTIES TIMEOUT 120)

add_executable(ct_mosaic_registration_tests tests/mosaic_registration_tests.cpp)
target_link_libraries(ct_mosaic_registration_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_mosaic_registration_tests COMMAND ct_mosaic_registration_tests)
set_tests_properties(ct_mosaic_registration_tests PROPERTIES TIMEOUT 90)

add_executable(ct_mosaic_volume_tests tests/mosaic_volume_tests.cpp)
target_link_libraries(ct_mosaic_volume_tests PRIVATE ct_workstation_core Qt6::Core)
add_test(NAME ct_mosaic_volume_tests COMMAND ct_mosaic_volume_tests)
set_tests_properties(ct_mosaic_volume_tests PROPERTIES TIMEOUT 150)
