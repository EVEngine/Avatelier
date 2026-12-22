# Loaded by EVEngine as a project include, after its own project() call.
include("${CMAKE_CURRENT_LIST_DIR}/HostlessShaderc.cmake")
function(avatelier_live_host)
    get_filename_component(root "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/.." ABSOLUTE)
    if(NOT AVATELIER_LIVE_LIBDIR)
        message(FATAL_ERROR "AVATELIER_LIVE_LIBDIR is required to link the live host")
    endif()
    if(CMAKE_CONFIGURATION_TYPES)
        set(libs "${AVATELIER_LIVE_LIBDIR}/$<CONFIG>")
    else()
        set(libs "${AVATELIER_LIVE_LIBDIR}")
    endif()
    if(MSVC)
        set(prefix "")
        set(suffix ".lib")
    else()
        set(prefix "lib")
        set(suffix ".a")
    endif()
    set_source_files_properties(main.cpp
        DIRECTORY "${CMAKE_SOURCE_DIR}/src/engine"
        PROPERTIES HEADER_FILE_ONLY TRUE)
    set_target_properties(eve PROPERTIES OUTPUT_NAME live)
    target_sources(eve PRIVATE
        "${root}/src/garment/live/entry.cpp"
        "${root}/src/garment/live/host.cpp")
    target_link_libraries(eve
        "${libs}/${prefix}avatelier_live${suffix}"
        "${libs}/${prefix}avatelier_pattern${suffix}"
        "${libs}/${prefix}avatelier_body${suffix}")
endfunction()
cmake_language(DEFER CALL avatelier_live_host)
