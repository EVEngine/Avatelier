include("${CMAKE_CURRENT_LIST_DIR}/HostlessShaderc.cmake")
function(avatelier_studio_host)
    set(atelier "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/..")
    find_package(Vulkan REQUIRED COMPONENTS shaderc_combined)
    # The engine target only supplies the linked modules. Avatelier owns main.
    set_source_files_properties(main.cpp
        DIRECTORY "${CMAKE_SOURCE_DIR}/src/engine"
        PROPERTIES HEADER_FILE_ONLY TRUE)
    set_target_properties(eve PROPERTIES OUTPUT_NAME studio)
    target_sources(eve PRIVATE
        "${atelier}/apps/studio/entry.cpp"
        "${atelier}/apps/studio/host.cpp"
        "${atelier}/apps/studio/drape.cpp"
        "${atelier}/apps/studio/drape_controls.cpp")
    target_include_directories(eve PRIVATE
        "${atelier}/include"
        "${atelier}/src/garment"
        "${atelier}/src/garment/live"
        "${atelier}/apps/studio")
    if(NOT AVATELIER_STUDIO_LIBDIR)
        message(FATAL_ERROR "AVATELIER_STUDIO_LIBDIR is required to link the workbench")
    endif()
    if(CMAKE_CONFIGURATION_TYPES)
        set(libs "${AVATELIER_STUDIO_LIBDIR}/$<CONFIG>")
    else()
        set(libs "${AVATELIER_STUDIO_LIBDIR}")
    endif()
    target_link_libraries(eve
        "${libs}/avatelier_protores.lib"
        "${libs}/avatelier_body.lib"
        "${libs}/avatelier_pattern.lib"
        Vulkan::Vulkan Vulkan::shaderc_combined)
endfunction()
cmake_language(DEFER CALL avatelier_studio_host)
