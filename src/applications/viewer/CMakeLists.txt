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
    HotUpdater.h
    HotUpdater.cpp
    DiagnosticUploader.h
    DiagnosticUploader.cpp
    StrikeCapture.h)
fsim_include_view(flightsim-viewer)
target_compile_definitions(flightsim-viewer PRIVATE FSIM_VERSION_STRING="${PROJECT_VERSION}")
if(FSIM_PYTHON_EXECUTABLE)
    target_compile_definitions(flightsim-viewer PRIVATE FSIM_PYTHON_EXECUTABLE_HINT="${FSIM_PYTHON_EXECUTABLE}")
endif()
target_link_libraries(flightsim-viewer PRIVATE fsim::ui fsim::world fsim::render fsim::ipc fsim::io fsim::core
    fsim::platform)
# A GUI application: no console window when double-clicked. When started
# from a terminal it attaches to that console (platform::attachParentConsole).
set_target_properties(flightsim-viewer PROPERTIES WIN32_EXECUTABLE TRUE)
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
