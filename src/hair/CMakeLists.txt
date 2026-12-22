cmake_minimum_required(VERSION 3.24)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(AvatelierHairDeck LANGUAGES CXX)
    include(CTest)
endif()
set(hair_engine "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/EVEngine/src")
set(hair_tensor "${hair_engine}/modules/tensor")
if(NOT TARGET zeroerr)
    add_subdirectory("${hair_engine}/../external/zeroerr" zeroerr EXCLUDE_FROM_ALL)
endif()
option(AVATELIER_HAIRDECK_VULKAN "Execute HairDeck on a headless Vulkan device" OFF)
set(onnx_import "${hair_tensor}/OnnxQuant.cpp")
if(WIN32 AND AVATELIER_HAIRDECK_VULKAN)
    # The pinned EVEngine importer has no initializer provider API. Adapt its
    # single graph initializer call locally, leaving the submodule untouched.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${onnx_import}")
    file(READ "${onnx_import}" source)
    set(call "auto t = tensor(f.bytes);")
    string(FIND "${source}" "${call}" hook)
    if(hook EQUAL -1)
        message(FATAL_ERROR "Review HairDeck initializer hook for this EVEngine version")
    endif()
    string(REPLACE "${call}" "auto t = hairdeck::WeightIndex::initializer<Reader>(f.bytes, tensor);" source "${source}")
    set(onnx_import "${CMAKE_CURRENT_BINARY_DIR}/HairDeckImport.cpp")
    file(CONFIGURE OUTPUT "${onnx_import}" CONTENT "#include \"weight_index.hpp\"
@source@" @ONLY)
endif()
add_executable(avatelier_hairdeck main.cpp mesh.cpp
    ${hair_engine}/engine/common/Diagnostic.cpp ${hair_engine}/engine/common/Result.cpp
    ${hair_engine}/engine/common/Status.cpp ${hair_engine}/engine/common/Exception.cpp
    ${hair_engine}/engine/common/RenderTrace.cpp
    ${hair_tensor}/Tensor.cpp ${hair_tensor}/CpuKernels.cpp ${hair_tensor}/AffineQuant.cpp
    ${hair_tensor}/OnnxExecute.cpp ${hair_tensor}/OnnxMisc.cpp ${onnx_import})
target_compile_features(avatelier_hairdeck PRIVATE cxx_std_20)
target_include_directories(avatelier_hairdeck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${hair_engine}/engine ${hair_engine}/modules)
target_link_libraries(avatelier_hairdeck PRIVATE zeroerr)
target_precompile_headers(avatelier_hairdeck PRIVATE <tensor/Quant.h>)
if(MSVC)
    target_compile_options(avatelier_hairdeck PRIVATE /utf-8 /bigobj)
endif()
if(AVATELIER_HAIRDECK_VULKAN)
    find_package(Vulkan REQUIRED COMPONENTS shaderc_combined)
    file(SHA256 "${Vulkan_shaderc_combined_LIBRARY}" shaderc_digest)
    string(SUBSTRING "${shaderc_digest}" 0 16 shaderc_id)
    target_compile_definitions(avatelier_hairdeck PRIVATE HAIRDECK_SHADERC_ID="${shaderc_id}")
    target_sources(avatelier_hairdeck PRIVATE vulkan.cpp)
    target_compile_definitions(avatelier_hairdeck PRIVATE AVATELIER_HAIRDECK_VULKAN)
    target_link_libraries(avatelier_hairdeck PRIVATE Vulkan::Vulkan Vulkan::shaderc_combined)
endif()
set(AVATELIER_HAIRDECK_MODEL "" CACHE PATH "Directory produced by HairDeck prepare.py")
if(BUILD_TESTING AND AVATELIER_HAIRDECK_MODEL)
    add_test(NAME hairdeck_gemm COMMAND avatelier_hairdeck "${AVATELIER_HAIRDECK_MODEL}" check-length)
    add_test(NAME hairdeck_decoder COMMAND avatelier_hairdeck "${AVATELIER_HAIRDECK_MODEL}" check-decoder)
    add_test(NAME hairdeck_dit COMMAND avatelier_hairdeck "${AVATELIER_HAIRDECK_MODEL}" check)
    if(AVATELIER_HAIRDECK_VULKAN)
        set(hair_smoke "${CMAKE_CURRENT_BINARY_DIR}/hairdeck-smoke.glb")
        add_test(NAME hairdeck_generate COMMAND avatelier_hairdeck "${AVATELIER_HAIRDECK_MODEL}"
            generate "${hair_smoke}" 4 7)
        set_tests_properties(hairdeck_generate PROPERTIES FIXTURES_SETUP hair_mesh)
        find_package(Python3 QUIET COMPONENTS Interpreter)
        if(Python3_Interpreter_FOUND)
            if(WIN32)
                add_test(NAME hairdeck_weights COMMAND Python3::Interpreter
                    "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/hair/check_weights.py" $<TARGET_FILE:avatelier_hairdeck>
                    "${AVATELIER_HAIRDECK_MODEL}" "${CMAKE_CURRENT_BINARY_DIR}")
            endif()
            add_test(NAME hairdeck_glb COMMAND Python3::Interpreter
                "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/hair/check_glb.py" "${hair_smoke}")
            add_test(NAME hairdeck_disk COMMAND Python3::Interpreter
                "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/hair/check_disk.py" $<TARGET_FILE:avatelier_hairdeck>
                "${AVATELIER_HAIRDECK_MODEL}" "${CMAKE_CURRENT_BINARY_DIR}")
            add_test(NAME hairdeck_cache COMMAND Python3::Interpreter
                "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/hair/check_cache.py" $<TARGET_FILE:avatelier_hairdeck>
                "${AVATELIER_HAIRDECK_MODEL}" "${hair_smoke}")
            set_tests_properties(hairdeck_glb hairdeck_cache PROPERTIES FIXTURES_REQUIRED hair_mesh)
        endif()
    endif()
endif()
