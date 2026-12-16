# The hostless profile skips Vulkan discovery, but EVGraphics still enables
# shaderc when it finds the SDK archive. Keep this workaround target-local.
function(avatelier_shaderc_headers)
    if(TARGET EVGraphics AND EVE_SHADERC_LIB)
        get_filename_component(sdk_lib "${EVE_SHADERC_LIB}" DIRECTORY)
        get_filename_component(sdk "${sdk_lib}" DIRECTORY)
        if(NOT EXISTS "${sdk}/Include/shaderc/shaderc.h")
            message(FATAL_ERROR "Missing shaderc headers for ${EVE_SHADERC_LIB}")
        endif()
        target_include_directories(EVGraphics SYSTEM PRIVATE "${sdk}/Include")
    endif()
endfunction()

cmake_language(DEFER CALL avatelier_shaderc_headers)
