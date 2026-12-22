cmake_minimum_required(VERSION 3.26)
project(XStreamOfflineAcceptance LANGUAGES NONE)
enable_testing()
if(NOT IS_ABSOLUTE "${APP_HOME}" OR NOT IS_DIRECTORY "${APP_HOME}")
    message(FATAL_ERROR "Set APP_HOME to the absolute directory containing the isolated BL13HB executables")
endif()
file(TO_CMAKE_PATH "${APP_HOME}" bin)
set(exes ct_beam_quality_tests ct_mosaic_recovery_tests ct_workstation_tests ct_ring_removal_tests
    ct_mosaic_motion_tests ct_mosaic_fly_tests ct_projection_preview_tests ct_mosaic_fbp_geometry_tests
    ct_mosaic_registration_tests ct_mosaic_volume_tests)
foreach(tool IN LISTS exes)
    if(NOT EXISTS "${bin}/${tool}.exe")
        message(FATAL_ERROR "Missing ${tool}.exe")
    endif()
    add_test(NAME ${tool} COMMAND "${bin}/${tool}.exe")
endforeach()
add_test(NAME ct_mosaic_tests COMMAND "${bin}/ct_mosaic.exe" --test)
set(app "${bin}/XStream_BL13HB_OFFLINE.exe")
set(scenarioFile "${CMAKE_CURRENT_LIST_DIR}/../../tests/mosaic_resume_ui.cmake")
if(NOT EXISTS "${app}" OR NOT EXISTS "${scenarioFile}")
    message(FATAL_ERROR "Check application folder and source checkout")
endif()
if(NOT PLUGIN_ROOT)
    set(PLUGIN_ROOT "${bin}")
endif()
foreach(scenario IN ITEMS step fly compute chain)
    add_test(NAME ct_mosaic_resume_ui_${scenario}
        COMMAND "${CMAKE_COMMAND}"
            "-DAPP=${app}"
            "-DFIXTURE=${bin}/ct_mosaic_recovery_tests.exe"
            "-DPLUGIN_ROOT=${PLUGIN_ROOT}"
            "-DSCENARIO=${scenario}"
            -P "${scenarioFile}")
    set_tests_properties(ct_mosaic_resume_ui_${scenario} PROPERTIES
        TIMEOUT 480 RUN_SERIAL TRUE SKIP_REGULAR_EXPRESSION "Skipping GUI recovery")
endforeach()
