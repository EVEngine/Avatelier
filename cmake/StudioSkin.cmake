# Use the pinned engine's bindings, shadows and IBL in the Studio skin variant.
function(avatelier_skin_shader target atelier)
    set(shaders "${CMAKE_SOURCE_DIR}/src/modules/graphics/shaders")
    set(skin "${atelier}/apps/studio/skin.glsl")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${shaders}/mesh3d.frag" "${skin}")
    file(READ "${shaders}/mesh3d.frag" source)
    file(READ "${skin}" lighting)
    set(hook "return eveCoreShadeLight(N, V, albedo, metallic, roughness, L, radiance, 1.0);")
    string(FIND "${source}" "${hook}" position)
    if(position EQUAL -1)
        message(FATAL_ERROR "Update Studio skin lighting for this EVEngine mesh shader")
    endif()
    string(REPLACE "${hook}" "${lighting}" source "${source}")
    set(fragment "${CMAKE_CURRENT_BINARY_DIR}/studio_skin.frag")
    set(header "${CMAKE_CURRENT_BINARY_DIR}/studio_skin.inc")
    file(CONFIGURE OUTPUT "${fragment}" CONTENT "${source}" @ONLY)
    add_custom_command(OUTPUT "${header}"
        COMMAND Vulkan::glslc "-I${shaders}" -mfmt=c -MD -MF "${header}.d"
            "${fragment}" -o "${header}"
        DEPENDS "${fragment}" DEPFILE "${header}.d" VERBATIM)
    add_custom_target(avatelier_studio_skin DEPENDS "${header}")
    add_dependencies(${target} avatelier_studio_skin)
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
endfunction()
