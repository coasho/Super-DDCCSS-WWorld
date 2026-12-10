# Runtime asset tree assembled under the build directory: <build>/share/flightsim.
# io::AssetResolver looks in <exe>/../share/flightsim, so bin/ + share/ form the
# same layout an installed package has (design 11.3 "Distribution").
set(FSIM_SHARE_DIR ${CMAKE_BINARY_DIR}/share/flightsim)
file(MAKE_DIRECTORY ${FSIM_SHARE_DIR}/models)

# Copy manifests / notices from the source tree.
# (a store's model is its design's, aircraft/<name>/<name>.glb: cmake/StageDesigns.cmake)
file(GLOB _fsim_model_manifests ${CMAKE_SOURCE_DIR}/assets/models/*.manifest ${CMAKE_SOURCE_DIR}/assets/models/*.glb ${CMAKE_SOURCE_DIR}/assets/models/*.rcs.bin
     ${CMAKE_SOURCE_DIR}/assets/models/NOTICE.md)
foreach(_m ${_fsim_model_manifests})
    configure_file(${_m} ${FSIM_SHARE_DIR}/models/ COPYONLY)
endforeach()
# A model the source tree no longer has is taken out of the build's copy: the viewer looks in models/ before a
# design's folder, so one left behind would stand in for the design's (the stores' were here until hangar built them).
file(GLOB _fsim_staged_models ${FSIM_SHARE_DIR}/models/*.manifest ${FSIM_SHARE_DIR}/models/*.glb ${FSIM_SHARE_DIR}/models/*.rcs.bin)
foreach(_m ${_fsim_staged_models})
    get_filename_component(_name ${_m} NAME)
    if(NOT _name STREQUAL "Cesium_Air.glb" AND NOT EXISTS ${CMAKE_SOURCE_DIR}/assets/models/${_name})
        file(REMOVE ${_m})
    endif()
endforeach()

# Sample aircraft model (Apache-2.0, CesiumGS/cesium sample data), fetched once.
set(_fsim_air ${FSIM_SHARE_DIR}/models/Cesium_Air.glb)
if(NOT EXISTS ${_fsim_air})
    message(STATUS "flightsim: downloading sample vehicle model Cesium_Air.glb")
    file(DOWNLOAD
        https://raw.githubusercontent.com/CesiumGS/cesium/main/Apps/SampleData/models/CesiumAir/Cesium_Air.glb
        ${_fsim_air}
        STATUS _fsim_dl TIMEOUT 60)
    list(GET _fsim_dl 0 _fsim_dl_code)
    if(NOT _fsim_dl_code EQUAL 0)
        message(WARNING "flightsim: sample model download failed (${_fsim_dl}); the viewer falls back to the placeholder")
        file(REMOVE ${_fsim_air})
    endif()
endif()

# The clouds' files (takram's three-geospatial shaders and textures, the precomputed atmosphere; assets/clouds),
# copied on each build so an edited shader is the one the viewer reads.
add_custom_target(fsim_cloud_assets ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/clouds ${FSIM_SHARE_DIR}/clouds
    COMMENT "flightsim: the clouds' files into share/flightsim/clouds")

# Viewer UI 16:9 scenario gallery preview thumbnails (assets/ui/thumbs/*.png -> share/flightsim/ui/thumbs).
if(EXISTS ${CMAKE_SOURCE_DIR}/assets/ui/thumbs)
    add_custom_target(fsim_ui_assets ALL
        COMMAND ${CMAKE_COMMAND} -E make_directory ${FSIM_SHARE_DIR}/ui/thumbs
        COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/ui/thumbs ${FSIM_SHARE_DIR}/ui/thumbs
        COMMENT "flightsim: viewer UI thumbnail assets into share/flightsim/ui/thumbs")
endif()

# Cards, runway catalog, and authored flight models use the same installed layout in every
# executable build, including Headless. Python and installation reuse this
# staging script; source-tree fallback must not hide a missing executable copy.
if(EXISTS ${CMAKE_SOURCE_DIR}/assets/config/runways.bin)
    configure_file(${CMAKE_SOURCE_DIR}/assets/config/runways.bin ${FSIM_SHARE_DIR}/config/runways.bin COPYONLY)
endif()
add_custom_target(fsim_payload_cards ALL
    COMMAND ${CMAKE_COMMAND} -E make_directory ${FSIM_SHARE_DIR}/config
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CMAKE_SOURCE_DIR}/assets/config/runways.bin ${FSIM_SHARE_DIR}/config/runways.bin
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CMAKE_SOURCE_DIR}/tools/models/hangar/hangar/data/equipment_models.json ${FSIM_SHARE_DIR}/equipment_models.json
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/payloads ${FSIM_SHARE_DIR}/payloads
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/stores ${FSIM_SHARE_DIR}/stores
    COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different ${CMAKE_SOURCE_DIR}/assets/surface ${FSIM_SHARE_DIR}/surface
    COMMAND ${CMAKE_COMMAND} "-DSRC=${CMAKE_SOURCE_DIR}/aircraft" "-DDEST=${FSIM_SHARE_DIR}/aircraft"
        -P ${CMAKE_SOURCE_DIR}/cmake/StageDesigns.cmake
    COMMENT "flightsim: payload cards, runway catalog and authored flight models into share/flightsim"
    VERBATIM)
