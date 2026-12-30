# Drift -- ESP-IDF component.
#
# The one app of the drift firmware kit (crosspad-app.json "kits"): built into
# that image only. In any other kit it is a component with no sources, so the
# full firmware carries no Drift code -- every kB of an image is a kB of
# PSRAM (it is copied there at boot). The requirements stay the same either
# way: ESP-IDF reads them in an early pass that does not know the kit.
#
# The engine runs once per audio block on the render thread, the painter once
# per pixel: both are built -O2 over the image's -Os, as the mixer and the USB
# audio path are.

set(_drift_srcs "")
set(_drift_kit "full")
if(DEFINED CROSSPAD_FW_KIT)
    set(_drift_kit "${CROSSPAD_FW_KIT}")
endif()
file(READ "${CMAKE_CURRENT_LIST_DIR}/crosspad-app.json" _drift_app_json)
string(JSON _drift_kit_count LENGTH "${_drift_app_json}" kits)
math(EXPR _drift_last "${_drift_kit_count} - 1")
foreach(_i RANGE ${_drift_last})
    string(JSON _k GET "${_drift_app_json}" kits ${_i})
    if(_k STREQUAL _drift_kit)
        file(GLOB _drift_srcs "${CMAKE_CURRENT_LIST_DIR}/src/*.cpp")
    endif()
endforeach()

idf_component_register(
    SRCS ${_drift_srcs}
    INCLUDE_DIRS "src"
    REQUIRES
        crosspad-core
        crosspad-gui
        lvgl
)

if(_drift_srcs)
    set_source_files_properties("${CMAKE_CURRENT_LIST_DIR}/src/DriftEngine.cpp" "${CMAKE_CURRENT_LIST_DIR}/src/DriftPaint.cpp" PROPERTIES
        COMPILE_OPTIONS "-O2;-fno-math-errno;-fno-trapping-math;-freciprocal-math")
    # WHOLE_ARCHIVE keeps the REGISTER_APP-generated _register_Drift_app()
    # alive through linking -- main calls it via AppRegistry_InitAll().
    if(NOT _drift_kit STREQUAL "drift")
        # A kit with a home screen: the power click goes there.
        target_compile_definitions(${COMPONENT_LIB} PRIVATE DRIFT_SHARES_KIT=1)
    endif()
    set_property(TARGET ${COMPONENT_LIB} PROPERTY WHOLE_ARCHIVE ON)
endif()
