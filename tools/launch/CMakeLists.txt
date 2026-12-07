# Native zero-DLL Windows root GUI launcher (`Super-DDCCSS-WWorld.exe`) for standalone releases.
if(WIN32)
    add_executable(Super-DDCCSS-WWorld WIN32 launcher_win32.cpp)
    set_target_properties(Super-DDCCSS-WWorld PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    if(EXISTS "${CMAKE_SOURCE_DIR}/assets/ui/app_icon.rc")
        set(_fsim_launcher_rc "${CMAKE_SOURCE_DIR}/assets/ui/app_icon.rc")
        set(_fsim_launcher_ico "${CMAKE_SOURCE_DIR}/assets/ui/app_icon.ico")
        if(MSVC)
            set(_fsim_launcher_obj "${CMAKE_CURRENT_BINARY_DIR}/launcher_icon.res")
            add_custom_command(
                OUTPUT "${_fsim_launcher_obj}"
                COMMAND "${CMAKE_RC_COMPILER}" /nologo /I "${CMAKE_SOURCE_DIR}/assets/ui" /fo "${_fsim_launcher_obj}" "${_fsim_launcher_rc}"
                DEPENDS "${_fsim_launcher_rc}" "${_fsim_launcher_ico}"
                COMMENT "Compiling Super-DDCCSS-WWorld launcher Win32 icon resource")
        else()
            set(_fsim_launcher_obj "${CMAKE_CURRENT_BINARY_DIR}/launcher_icon.rc.obj")
            add_custom_command(
                OUTPUT "${_fsim_launcher_obj}"
                COMMAND "${CMAKE_RC_COMPILER}" -O coff -I "${CMAKE_SOURCE_DIR}/assets/ui" -i "${_fsim_launcher_rc}" -o "${_fsim_launcher_obj}"
                DEPENDS "${_fsim_launcher_rc}" "${_fsim_launcher_ico}"
                COMMENT "Compiling Super-DDCCSS-WWorld launcher Win32 icon resource")
        endif()
        add_custom_target(fsim_launcher_icon DEPENDS "${_fsim_launcher_obj}")
        add_dependencies(Super-DDCCSS-WWorld fsim_launcher_icon)
        target_link_options(Super-DDCCSS-WWorld PRIVATE "${_fsim_launcher_obj}")
    endif()
    if(MINGW)
        target_link_options(Super-DDCCSS-WWorld PRIVATE -municode -static -static-libgcc -static-libstdc++)
    endif()
    fsim_set_warnings(Super-DDCCSS-WWorld)
endif()
