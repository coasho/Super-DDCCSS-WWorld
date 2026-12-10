# flightsim-viewer.exe: the live/replay viewer (ARCH-06; design 9.1, 9.7, 9.10) - it attaches to a published world or
# plays a recording and draws read-only frames. Its `--demo` command line launches the demo publisher (flightsim-demo,
# applications/demo; ARCH-08) beside it and attaches to its world, driving its simulation thread through the demo
# control block (DemoLink): the viewer links no simulation or demo code.
add_executable(flightsim-viewer
    main.cpp
    DemoLink.h
    DemoLink.cpp
    SessionSnapshot.h
    SessionSource.h
    ViewerResetCoordinator.h
    ReplaySessionSource.h
    ReplaySessionSource.cpp
    LiveMirrorSessionSource.h
    LiveMirrorSessionSource.cpp
    DemoSessionSource.h
    DemoSessionSource.cpp
    CameraDirector.h
    CameraDirector.cpp
    TacticalHudBuilder.h
    TacticalHudBuilder.cpp
    ScenarioLoader.h
    ScenarioLoader.cpp
    ViewerTelemetry.h
    ViewerTelemetry.cpp
    LivePythonRunner.h
    LivePythonRunner.cpp
    ViewerControlServer.h
    ViewerControlServer.cpp
    ScenarioPackage.h
    ScenarioPackage.cpp
    HotUpdater.h
    HotUpdater.cpp
    OfflineMapsManager.h
    OfflineMapsManager.cpp
    DiagnosticUploader.h
    DiagnosticUploader.cpp
    StartupSplash.h
    StartupSplash.cpp
    StrikeCapture.h)
fsim_include_view(flightsim-viewer)
target_compile_definitions(flightsim-viewer PRIVATE FSIM_VERSION_STRING="${PROJECT_VERSION}")
if(FSIM_PYTHON_EXECUTABLE)
    target_compile_definitions(flightsim-viewer PRIVATE FSIM_PYTHON_EXECUTABLE_HINT="${FSIM_PYTHON_EXECUTABLE}")
endif()
find_package(ZLIB REQUIRED)
target_link_libraries(flightsim-viewer PRIVATE fsim::ui fsim::world fsim::render fsim::ipc fsim::io fsim::core
    fsim::platform ZLIB::ZLIB)
if(WIN32)
    target_link_libraries(flightsim-viewer PRIVATE gdiplus comdlg32)
endif()
# A GUI application: no console window when double-clicked. When started
# from a terminal it attaches to that console (platform::attachParentConsole).
set_target_properties(flightsim-viewer PROPERTIES WIN32_EXECUTABLE TRUE)
if(WIN32 AND EXISTS "${CMAKE_SOURCE_DIR}/assets/ui/app_icon.rc")
    set(_fsim_icon_rc "${CMAKE_SOURCE_DIR}/assets/ui/app_icon.rc")
    set(_fsim_icon_ico "${CMAKE_SOURCE_DIR}/assets/ui/app_icon.ico")
    if(MSVC)
        set(_fsim_icon_obj "${CMAKE_CURRENT_BINARY_DIR}/viewer_icon.res")
        add_custom_command(
            OUTPUT "${_fsim_icon_obj}"
            COMMAND "${CMAKE_RC_COMPILER}" /nologo /I "${CMAKE_SOURCE_DIR}/assets/ui" /fo "${_fsim_icon_obj}" "${_fsim_icon_rc}"
            DEPENDS "${_fsim_icon_rc}" "${_fsim_icon_ico}"
            COMMENT "Compiling flightsim-viewer Win32 icon resource")
    else()
        set(_fsim_icon_obj "${CMAKE_CURRENT_BINARY_DIR}/viewer_icon.rc.obj")
        add_custom_command(
            OUTPUT "${_fsim_icon_obj}"
            COMMAND "${CMAKE_RC_COMPILER}" -O coff -I "${CMAKE_SOURCE_DIR}/assets/ui" -i "${_fsim_icon_rc}" -o "${_fsim_icon_obj}"
            DEPENDS "${_fsim_icon_rc}" "${_fsim_icon_ico}"
            COMMENT "Compiling flightsim-viewer Win32 icon resource")
    endif()
    add_custom_target(flightsim_viewer_icon DEPENDS "${_fsim_icon_obj}")
    add_dependencies(flightsim-viewer flightsim_viewer_icon)
    target_link_options(flightsim-viewer PRIVATE "${_fsim_icon_obj}")
endif()
fsim_set_warnings(flightsim-viewer)
fsim_relax_third_party_warnings(flightsim-viewer)
add_custom_command(TARGET flightsim-viewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:libJSBSim> $<TARGET_FILE_DIR:flightsim-viewer>)
add_dependencies(flightsim-viewer fsim_cloud_assets)
if(TARGET fsim_ui_assets)
    add_dependencies(flightsim-viewer fsim_ui_assets)
endif()
# The build tree mirrors a package: bin/ beside config/ and share/flightsim/,
# so <exe>/../config and <exe>/../share/flightsim resolve identically in build and dist.
configure_file(${CMAKE_SOURCE_DIR}/assets/config/viewer.json ${CMAKE_BINARY_DIR}/config/viewer.json COPYONLY)
# The build tree's own maps/ (bin/../maps, where the viewer, the physics and
# the cameras read tiles): a junction to the source tree's assets/maps, so
# the gigabytes fetch-maps.cmd put there are not copied.
if(WIN32 AND NOT EXISTS ${CMAKE_BINARY_DIR}/maps)
    file(MAKE_DIRECTORY ${CMAKE_SOURCE_DIR}/assets/maps)
    file(TO_NATIVE_PATH ${CMAKE_BINARY_DIR}/maps _fsim_maps_link)
    file(TO_NATIVE_PATH ${CMAKE_SOURCE_DIR}/assets/maps _fsim_maps_target)
    execute_process(COMMAND cmd /c mklink /J "${_fsim_maps_link}" "${_fsim_maps_target}" OUTPUT_QUIET ERROR_QUIET)
endif()
