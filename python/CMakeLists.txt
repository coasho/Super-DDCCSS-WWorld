# The Python SDK (docs/sdk/python.md).
#
# fsim._native (and fsim._vision, with the renderer) are C extension modules
# over the C ABI, built with this project's GCC against the stable ABI of a
# python.org or conda CPython: one binary for every interpreter from 3.11 on.
# Not MSYS2's Python - PyTorch, Gymnasium and Stable-Baselines3 live in the
# other one. The package is staged in <build>/python, importable from there
# (PYTHONPATH), and installed as the `python` component: dist/python/fsim and
# a wheel beside it.

set(FSIM_PYTHON_EXECUTABLE "" CACHE FILEPATH "CPython >= 3.11 (python.org or conda) the Python SDK is built for; empty = the py launcher's")
set(FSIM_PYTHON_TEST_PATH "" CACHE PATH "Optional project-local Python dependencies for SDK and Hangar tests")

# A usable CPython: 3.11+, with the stable-ABI DLL (python3.dll) beside it.
set(_fsim_py_probe [=[
import os, sys, sysconfig
dll = os.path.join(sys.base_prefix, "python3.dll")
ok = sys.version_info >= (3, 11) and os.path.isfile(dll) and os.path.isfile(os.path.join(sysconfig.get_paths()["include"], "Python.h"))
print("|".join([str(int(ok)), "%d.%d.%d" % sys.version_info[:3], sysconfig.get_paths()["include"], dll, sys.executable]).replace("\\", "/"))
]=])

set(_fsim_py_candidates "")
if(FSIM_PYTHON_EXECUTABLE)
    list(APPEND _fsim_py_candidates "${FSIM_PYTHON_EXECUTABLE}")
else()
    find_program(_fsim_py_launcher NAMES py PATHS "$ENV{SystemRoot}" NO_CACHE)
    if(_fsim_py_launcher)
        execute_process(COMMAND "${_fsim_py_launcher}" -3 -c "import sys; print(sys.executable)"
                        OUTPUT_VARIABLE _exe OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE _rc)
        if(_rc EQUAL 0 AND _exe)
            list(APPEND _fsim_py_candidates "${_exe}")
        endif()
    endif()
endif()

set(_fsim_py_ok FALSE)
foreach(_exe ${_fsim_py_candidates})
    execute_process(COMMAND "${_exe}" -c "${_fsim_py_probe}" OUTPUT_VARIABLE _out OUTPUT_STRIP_TRAILING_WHITESPACE
                    ERROR_QUIET RESULT_VARIABLE _rc)
    if(_rc EQUAL 0 AND _out MATCHES "^1\\|")
        string(REPLACE "|" ";" _fields "${_out}")
        list(GET _fields 1 FSIM_PYTHON_VERSION)
        list(GET _fields 2 FSIM_PYTHON_INCLUDE)
        list(GET _fields 3 FSIM_PYTHON3_DLL)
        list(GET _fields 4 FSIM_PYTHON)
        set(_fsim_py_ok TRUE)
        break()
    endif()
endforeach()

if(NOT _fsim_py_ok)
    message(STATUS "Python SDK: skipped - no CPython >= 3.11 with python3.dll found (set FSIM_PYTHON_EXECUTABLE)")
    return()
endif()
message(STATUS "Python SDK: CPython ${FSIM_PYTHON_VERSION} at ${FSIM_PYTHON}")
set(FSIM_PYTHON "${FSIM_PYTHON}" PARENT_SCOPE)

set(FSIM_PY_STAGE ${CMAKE_BINARY_DIR}/python)
set(FSIM_PY_PACKAGE ${FSIM_PY_STAGE}/fsim)

# `fsim python <script>` runs this: the interpreter the SDK was built for,
# with the staged package on its path.
file(WRITE ${FSIM_PY_STAGE}/fsim-python.cmd
     "@echo off\r\nset \"PYTHONPATH=%~dp0;%PYTHONPATH%\"\r\n\"${FSIM_PYTHON}\" %*\r\n")
# Repository launchers call this interpreter directly so Python arguments do
# not undergo a second CMD parse. Keep the batch entry for direct users.
file(WRITE ${FSIM_PY_STAGE}/fsim-python.json
     "{\n  \"executable\": \"${FSIM_PYTHON}\"\n}\n")

# CPython's stable ABI as a link target: its headers (system, as an imported target's are) and python3.dll, linked
# directly - the interpreter's, never shipped.
add_library(cpython::abi3 INTERFACE IMPORTED)
set_target_properties(cpython::abi3 PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${FSIM_PYTHON_INCLUDE}"
    INTERFACE_LINK_LIBRARIES "${FSIM_PYTHON3_DLL}")

# The extension modules are adapters (ARCH-07): fsim._native in src/adapters/sdk/python - with fsim_python_abi, the
# header and stable-ABI settings both share - and, with the renderer, fsim._vision in src/adapters/vision/python. Their
# targets are built in place in the staged package (FSIM_PY_PACKAGE).
add_subdirectory(${CMAKE_SOURCE_DIR}/src/adapters/sdk/python ${CMAKE_BINARY_DIR}/src/adapters/sdk/python)
set(_fsim_py_modules fsim_python)
set(_fsim_py_exes "$<TARGET_FILE:fsim_python>")
# The platform's own DLLs change with every build; the dependency walk below
# only copies what is missing (right for the toolchain's), so these are
# refreshed explicitly.
set(_fsim_py_own_dlls $<TARGET_FILE:fsim> $<TARGET_FILE:libJSBSim>)
if(TARGET fsim_vision)
    add_subdirectory(${CMAKE_SOURCE_DIR}/src/adapters/vision/python ${CMAKE_BINARY_DIR}/src/adapters/vision/python)
    list(APPEND _fsim_py_modules fsim_python_vision)
    set(_fsim_py_exes "${_fsim_py_exes};$<TARGET_FILE:fsim_python_vision>")
    list(APPEND _fsim_py_own_dlls $<TARGET_FILE:fsim_vision>)
endif()

# The staged package: the Python sources, the modules (built in place), the
# platform's DLLs in bin/ and its data in share/flightsim - the same layout
# as an installed prefix, which is where libfsim.dll looks for its data.
set(_fsim_py_share ${FSIM_PY_PACKAGE}/share/flightsim)
set(_fsim_py_stage_commands
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_CURRENT_SOURCE_DIR}/fsim ${FSIM_PY_PACKAGE})
foreach(_d aircraft engine systems)
    list(APPEND _fsim_py_stage_commands
        COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${FSIM_JSBSIM_DATA_DIR}/${_d} ${_fsim_py_share}/jsbsim/${_d})
endforeach()
if(TARGET fsim_vision AND EXISTS ${CMAKE_BINARY_DIR}/share/flightsim/models)
    # (a copy of the build's, no more: a model gone from there is not left here to stand in for a design's)
    list(APPEND _fsim_py_stage_commands
        COMMAND ${CMAKE_COMMAND} -E rm -rf ${_fsim_py_share}/models
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_BINARY_DIR}/share/flightsim/models ${_fsim_py_share}/models)
endif()
list(APPEND _fsim_py_stage_commands
    COMMAND ${CMAKE_COMMAND} -E make_directory ${_fsim_py_share}/config
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CMAKE_SOURCE_DIR}/assets/config/runways.bin ${_fsim_py_share}/config/runways.bin
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/payloads ${_fsim_py_share}/payloads
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CMAKE_SOURCE_DIR}/tools/models/hangar/hangar/data/equipment_models.json ${_fsim_py_share}/equipment_models.json
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/stores ${_fsim_py_share}/stores
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/surface ${_fsim_py_share}/surface)
list(APPEND _fsim_py_stage_commands
    COMMAND ${CMAKE_COMMAND} -DSRC=${CMAKE_SOURCE_DIR}/aircraft -DDEST=${_fsim_py_share}/aircraft
            -P ${CMAKE_SOURCE_DIR}/cmake/StageDesigns.cmake)
add_custom_target(python_package ALL
    ${_fsim_py_stage_commands}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${FSIM_PY_PACKAGE}/bin
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${_fsim_py_own_dlls} ${FSIM_PY_PACKAGE}/bin
    COMMAND ${CMAKE_COMMAND}
        "-DEXES=${_fsim_py_exes}"
        "-DSEARCH=${FSIM_UCRT64_ROOT}/bin;${CMAKE_BINARY_DIR}/bin"
        "-DOBJDUMP=${FSIM_UCRT64_ROOT}/bin/objdump.exe"
        "-DDEST=${FSIM_PY_PACKAGE}/bin"
        "-DLABEL=python package"
        -P ${CMAKE_SOURCE_DIR}/cmake/DeployRuntime.cmake
    COMMENT "Staging the Python package in ${FSIM_PY_STAGE}"
    VERBATIM)
add_dependencies(python_package ${_fsim_py_modules})

if(FSIM_BUILD_TESTS)
    # The C half of benchmarks/overhead.py: the same loops through the C ABI.
    add_executable(fsim_python_baseline benchmarks/baseline.c)
    target_link_libraries(fsim_python_baseline PRIVATE fsim::sdk)
    set_target_properties(fsim_python_baseline PROPERTIES C_STANDARD 11)
    # The Python SDK's tests: a CTest test per module ("python_sdk test_world", ...), label python_sdk, so a change runs
    # the modules it touches and ctest -j runs them side by side - `ctest -L python_sdk` is the whole set, as the one
    # unittest discovery it replaces was. Mission-training modules also carry ma-training; the contention module, stress.
    # Each module has an output folder of its own. The build checks the glob again (CONFIGURE_DEPENDS), so adding or
    # removing a test module reconfigures; the stress module's methods are read from its text, so its edits do too.
    file(GLOB _fsim_py_test_modules CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/tests/compatibility/python/test_*.py)
    # Reviewed CPU-only SDK modules. New modules keep the conservative serial
    # slot until reviewed; vision, CUDA VecEnv and RCS remain serialized.
    set(_fsim_py_parallel_modules
        test_activities test_adapters test_agents test_altimeter
        test_batch_recording_binding_compatibility test_binding_compatibility
        test_catalog test_controllers test_curve_references
        test_domain_binding_compatibility test_endurance test_engagement test_envelope
        test_esm test_fleet test_intercept test_isolation test_launch test_load_limits
        test_magnetic test_marshall test_mass_accounting test_ma_composition
        test_ma_equipment test_ma_joint test_ma_reports test_ma_service test_mission
        test_mission_concurrency test_mission_systems test_mission_training
        test_must_fly test_navigation test_nurbs test_package_imports test_pattern_shapes
        test_performance_profile test_plugin test_radar test_reports test_route_branches
        test_route_loiters test_route_paths test_route_plans test_route_points
        test_route_rnp test_route_segments test_route_states test_route_terminators
        test_schedule test_state_data test_stores test_tasks test_terrain_check
        test_testbench_entry test_turn_points test_weapons test_weapon_controls
        test_weapon_telemetry test_world test_world_binding_compatibility)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/tests/compatibility/python/test_mission_concurrency.py)
    foreach(_fsim_py_test_file ${_fsim_py_test_modules})
        get_filename_component(_fsim_py_test_module ${_fsim_py_test_file} NAME_WE)
        set(_fsim_py_test_labels python_sdk)
        if(_fsim_py_test_module MATCHES "^test_(mission|ma_)")
            list(APPEND _fsim_py_test_labels ma-training)
        endif()
        # A stress module - long contention cases - runs as a CTest test per test method, side by side; any other as one.
        set(_fsim_py_test_targets ${_fsim_py_test_module})
        if(_fsim_py_test_module STREQUAL "test_mission_concurrency")
            list(APPEND _fsim_py_test_labels stress)
            set(_fsim_py_test_targets)
            file(STRINGS ${_fsim_py_test_file} _fsim_py_test_lines REGEX "^class [A-Za-z0-9_]+\\(unittest\\.TestCase\\)|^    def test_")
            foreach(_fsim_py_test_line ${_fsim_py_test_lines})
                if(_fsim_py_test_line MATCHES "^class ([A-Za-z0-9_]+)")
                    set(_fsim_py_test_class ${CMAKE_MATCH_1})
                elseif(_fsim_py_test_line MATCHES "def (test_[A-Za-z0-9_]+)")
                    list(APPEND _fsim_py_test_targets "${_fsim_py_test_module}.${_fsim_py_test_class}.${CMAKE_MATCH_1}")
                endif()
            endforeach()
        endif()
        foreach(_fsim_py_test_target ${_fsim_py_test_targets})
            set(_fsim_py_test "python_sdk ${_fsim_py_test_target}")
            add_test(NAME "${_fsim_py_test}" COMMAND "${FSIM_PYTHON}" -B -m unittest ${_fsim_py_test_target}
                     WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/tests/compatibility/python)
            set(_fsim_py_test_env "PYTHONPATH=${FSIM_PY_STAGE}" "FSIM_TEST_OUTPUT=${CMAKE_BINARY_DIR}/python-test/${_fsim_py_test_target}")
            if(TARGET climb_task)  # the C++ plugin example: test_plugin.py trains nothing, but loads and checks it
                list(APPEND _fsim_py_test_env "FSIM_TEST_PLUGIN=$<TARGET_FILE:climb_task>")
            endif()
            set_tests_properties("${_fsim_py_test}" PROPERTIES ENVIRONMENT "${_fsim_py_test_env}" LABELS "${_fsim_py_test_labels}" TIMEOUT 900)
            if(_fsim_py_test_module IN_LIST _fsim_py_parallel_modules)
                set_property(TEST "${_fsim_py_test}" APPEND PROPERTY LABELS slot-read-only)
            endif()
            if(FSIM_PYTHON_TEST_PATH)
                set_property(TEST "${_fsim_py_test}" APPEND PROPERTY ENVIRONMENT_MODIFICATION
                    "PYTHONPATH=path_list_append:${FSIM_PYTHON_TEST_PATH}")
            endif()
            if(stress IN_LIST _fsim_py_test_labels)  # (two busy threads each: the range's and the actor's)
                set_tests_properties("${_fsim_py_test}" PROPERTIES PROCESSORS 2)
            endif()
        endforeach()
    endforeach()
    # ADR-31's AB-1: every entry point of the SDK (the DLLs' exports, the Python package) belongs to a principal in
    # docs/sdk/boundary.toml, and docs/sdk/boundary.md is what that file renders
    set(_fsim_boundary_args --fsim-dll $<TARGET_FILE:fsim> --objdump "${FSIM_UCRT64_ROOT}/bin/objdump.exe"
        --cxxfilt "${FSIM_UCRT64_ROOT}/bin/c++filt.exe" --python-path "${FSIM_PY_STAGE}")
    if(TARGET fsim_vision)
        list(APPEND _fsim_boundary_args --vision-dll $<TARGET_FILE:fsim_vision>)
    endif()
    add_test(NAME sdk_boundary COMMAND "${FSIM_PYTHON}" ${CMAKE_SOURCE_DIR}/tools/validation/boundary/boundary.py check
             ${_fsim_boundary_args})
    set_tests_properties(sdk_boundary PROPERTIES TIMEOUT 120)
    # The MA-training compatibility comparison's own refusals (tools/validation/ma_contract/baseline.py compare; M8): each Python
    # description held to its contract, and every artifact of a selected build required and captured afresh - against
    # this build's real binaries and deliberately incomplete copies of them; the frozen baseline is not touched.
    add_test(NAME ma_baseline_checker COMMAND "${FSIM_PYTHON}" -B ${CMAKE_SOURCE_DIR}/tools/validation/ma_contract/test_baseline.py
             --build ${CMAKE_BINARY_DIR} --ucrt64 "${FSIM_UCRT64_ROOT}")
    set_tests_properties(ma_baseline_checker PROPERTIES LABELS ma-training TIMEOUT 900)
    # hangar, the aircraft design tool: its methods against theory and
    # published data, and every stage end to end through this package - a
    # test per test class, so ctest -j runs them side by side, each with an
    # output folder of its own (the classes found here: CMake looks again when
    # a test file changes)
    file(GLOB _hangar_modules ${CMAKE_SOURCE_DIR}/tools/models/hangar/tests/test_*.py)
    # Reviewed pure arithmetic/geometry or per-class temporary-output cases.
    # New modules default to the serial slot. Canonical authored-table/cache
    # writers are intentionally absent; they keep RUN_SERIAL below.
    set(_hangar_parallel_modules
        test_breakup test_control_kinematics test_damage test_effects
        test_engineering test_execution_resource_caps test_fleet_build
        test_flightcal test_gear_plan_cache test_mach_topology test_mass_accounting
        test_methods test_performance test_pipeline test_rotor_power
        test_store_discovery test_vlm_condition_cache test_vulnerability)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_hangar_modules})
    foreach(_hangar_file ${_hangar_modules})
        get_filename_component(_hangar_module ${_hangar_file} NAME_WE)
        file(STRINGS ${_hangar_file} _hangar_classes REGEX "^class [A-Za-z0-9_]+\\(unittest\\.TestCase\\)")
        foreach(_hangar_line ${_hangar_classes})
            string(REGEX REPLACE "^class ([A-Za-z0-9_]+)\\(.*" "\\1" _hangar_class "${_hangar_line}")
            set(_hangar_test "hangar ${_hangar_module}.${_hangar_class}")
            add_test(NAME "${_hangar_test}" COMMAND "${FSIM_PYTHON}" -m unittest -v "tests.${_hangar_module}.${_hangar_class}"
                     WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/tools/models/hangar)
            # (the timeout catches a hang: test_methods.Model3D takes ~110 s alone but ~870 s on CI's 4-core runner
            # among 16 tests at once, so 900 s timed it out; a native crash prints the Python stack it died in -
            # CI's intermittent segfaults printed one, in numpy, but faulted in a thread with no Python in it: not
            # OpenBLAS's workers but 3.12's WMI query thread (tests/__init__.py, .github/workflows/ci.yml). One BLAS
            # thread each, as the tests run 16 at once anyway)
            set_tests_properties("${_hangar_test}" PROPERTIES TIMEOUT 1800 LABELS hangar
                ENVIRONMENT "PYTHONPATH=${FSIM_PY_STAGE};FSIM_TEST_OUTPUT=${CMAKE_BINARY_DIR}/hangar-test/${_hangar_module}.${_hangar_class};PYTHONFAULTHANDLER=1;OPENBLAS_NUM_THREADS=1")
            if(_hangar_module IN_LIST _hangar_parallel_modules)
                set_property(TEST "${_hangar_test}" APPEND PROPERTY LABELS slot-read-only)
            endif()
            if(_hangar_test STREQUAL "hangar test_methods.Model3D" OR
               _hangar_test STREQUAL "hangar test_vulnerability.Dispensers" OR
               _hangar_test STREQUAL "hangar test_vulnerability.Components")
                set_tests_properties("${_hangar_test}" PROPERTIES PROCESSORS 8)
                set_property(TEST "${_hangar_test}" APPEND PROPERTY ENVIRONMENT "FSIM_HANGAR_THREADS=8")
            endif()
            if(FSIM_PYTHON_TEST_PATH)
                set_property(TEST "${_hangar_test}" APPEND PROPERTY ENVIRONMENT_MODIFICATION
                    "PYTHONPATH=path_list_append:${FSIM_PYTHON_TEST_PATH}")
            endif()
        endforeach()
    endforeach()
endif()

# Installed as its own component: dist/python/fsim, and a wheel beside it
# (pip install fsim-<version>-cp311-abi3-win_amd64.whl).
install(DIRECTORY ${FSIM_PY_PACKAGE} DESTINATION . COMPONENT python PATTERN "__pycache__" EXCLUDE)
install(CODE "execute_process(COMMAND \"${FSIM_PYTHON}\" \"${CMAKE_CURRENT_SOURCE_DIR}/tools/make_wheel.py\"
                                      \"\${CMAKE_INSTALL_PREFIX}/fsim\" \"${PROJECT_VERSION}\" \"\${CMAKE_INSTALL_PREFIX}\"
                              RESULT_VARIABLE _rc)
              if(NOT _rc EQUAL 0)
                  message(FATAL_ERROR \"python: the wheel could not be built\")
              endif()"
        COMPONENT python)

if(FSIM_BUILD_TESTS)
    include(${CMAKE_SOURCE_DIR}/cmake/SerialVerification.cmake)
endif()
