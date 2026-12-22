include("${CMAKE_CURRENT_LIST_DIR}/StudioSkin.cmake")
if(WIN32)
    include("${CMAKE_CURRENT_LIST_DIR}/HostlessShaderc.cmake")
endif()
function(avatelier_studio_host)
    set(atelier "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/..")
    # Clang diagnoses these pinned dependency headers in each translation unit.
    # Keep include order (especially Vulkan-Hpp) and all Studio warnings intact.
    if(CMAKE_CXX_COMPILER_ID MATCHES "^(Apple)?Clang$" AND NOT MSVC
       AND NOT EVENGINE_ENABLE_STRICT_WARNINGS)
        foreach(header IN ITEMS
                graphics/Graphics.h graphics/vulkan/Graphics.h
                action/ActionTimeline.h action/ActionCameraBlock.h
                action/ActionAttackVfxBlock.h action/ActionParameterCurve.h
                vkbuilder.hpp vulkan/vk_mem_alloc.h vma/vk_mem_alloc.h
                Poco/Dynamic/VarHolder.h)
            target_compile_options(eve_engine_includes INTERFACE
                "$<$<COMPILE_LANGUAGE:CXX,OBJCXX>:--system-header-prefix=${header}>")
        endforeach()
    endif()
    find_package(Vulkan REQUIRED COMPONENTS shaderc_combined glslc)
    set(studio_shaderc Vulkan::shaderc_combined)
    if(APPLE)
        # EVEngine already links SPIRV-Tools for asset validation. Keep shaderc's
        # private copy of the same symbols out of the executable.
        find_library(AVATELIER_SHADERC_DYLIB NAMES shaderc_shared
            HINTS "$ENV{VULKAN_SDK}/lib" REQUIRED)
        set(studio_shaderc "${AVATELIER_SHADERC_DYLIB}")
    elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        # Some distributions split glslang and SPIRV-Tools out of the archive.
        include(CheckCXXSourceCompiles)
        include(CMakePushCheckState)
        cmake_push_check_state(RESET)
        set(CMAKE_REQUIRED_LIBRARIES Vulkan::shaderc_combined)
        check_cxx_source_compiles("#include <shaderc/shaderc.h>
            int main() { shaderc_compiler_release(shaderc_compiler_initialize()); }"
            AVATELIER_SHADERC_ARCHIVE_LINKS)
        if(NOT AVATELIER_SHADERC_ARCHIVE_LINKS)
            find_library(AVATELIER_SHADERC_SHARED NAMES shaderc_shared shaderc REQUIRED)
            set(studio_shaderc "${AVATELIER_SHADERC_SHARED}")
        endif()
        cmake_pop_check_state()
    endif()
    # Runtime hair and compute shaders must work without glslc on the user's PATH.
    if(NOT WIN32)
        target_compile_definitions(EVGraphics PRIVATE EVE_HAS_SHADERC=1)
        target_include_directories(EVGraphics SYSTEM PRIVATE "${Vulkan_INCLUDE_DIRS}")
    endif()
    avatelier_skin_shader(eve "${atelier}")
    # The engine target only supplies the linked modules. Avatelier owns main.
    set_source_files_properties("${CMAKE_SOURCE_DIR}/src/engine/main.cpp"
        DIRECTORY "${CMAKE_SOURCE_DIR}/src/engine"
        PROPERTIES HEADER_FILE_ONLY TRUE)
    set_target_properties(eve PROPERTIES OUTPUT_NAME studio
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/$<CONFIG>")
    target_compile_features(eve PRIVATE cxx_std_20)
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
        "${libs}/${CMAKE_STATIC_LIBRARY_PREFIX}avatelier_protores${CMAKE_STATIC_LIBRARY_SUFFIX}"
        "${libs}/${CMAKE_STATIC_LIBRARY_PREFIX}avatelier_pattern${CMAKE_STATIC_LIBRARY_SUFFIX}"
        "${libs}/${CMAKE_STATIC_LIBRARY_PREFIX}avatelier_body${CMAKE_STATIC_LIBRARY_SUFFIX}"
        Vulkan::Vulkan ${studio_shaderc})
endfunction()
cmake_language(DEFER CALL avatelier_studio_host)
