set(pose_engine "${CMAKE_CURRENT_SOURCE_DIR}/third_party/EVEngine/src")
set(pose_tensor "${pose_engine}/modules/tensor")
if(NOT TARGET zeroerr)
    add_subdirectory("${pose_engine}/../external/zeroerr" pose-zeroerr EXCLUDE_FROM_ALL)
endif()
add_library(avatelier_protores STATIC src/pose/protores.cpp
    ${pose_engine}/engine/common/Diagnostic.cpp ${pose_engine}/engine/common/Result.cpp
    ${pose_engine}/engine/common/Status.cpp ${pose_engine}/engine/common/Exception.cpp
    ${pose_engine}/engine/common/RenderTrace.cpp
    ${pose_tensor}/Tensor.cpp ${pose_tensor}/CpuKernels.cpp ${pose_tensor}/AffineQuant.cpp
    ${pose_tensor}/OnnxExecute.cpp ${pose_tensor}/OnnxMisc.cpp ${pose_tensor}/OnnxQuant.cpp)
target_include_directories(avatelier_protores PRIVATE ${pose_engine}/engine ${pose_engine}/modules)
target_link_libraries(avatelier_protores PUBLIC avatelier_body PRIVATE zeroerr)
target_precompile_headers(avatelier_protores PRIVATE <tensor/Quant.h>)
if(MSVC)
    target_compile_options(avatelier_protores PRIVATE /utf-8 /bigobj)
endif()
target_link_libraries(avatelier_autopose PRIVATE avatelier_protores)
target_compile_definitions(avatelier_autopose PRIVATE AVATELIER_PROTORES)
set(pose_model "${CMAKE_CURRENT_SOURCE_DIR}/data/pose/protores.onnx")
set_property(TARGET avatelier_autopose APPEND PROPERTY LINK_DEPENDS "${pose_model}")
add_custom_target(avatelier_pose_model
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:avatelier_autopose>"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${pose_model}" "$<TARGET_FILE_DIR:avatelier_autopose>/protores.onnx"
    VERBATIM)
add_dependencies(avatelier_autopose avatelier_pose_model)
if(BUILD_TESTING)
    add_test(NAME protores_parity COMMAND avatelier_autopose --parity "${CMAKE_CURRENT_SOURCE_DIR}/data/pose/protores.txt")
endif()
option(AVATELIER_SMPL_VULKAN "Optional research SMPL-IK Vulkan backend (external weights)" OFF)
if(AVATELIER_SMPL_VULKAN)
    find_package(Vulkan REQUIRED COMPONENTS shaderc_combined)
    file(SHA256 "${Vulkan_shaderc_combined_LIBRARY}" pose_shaderc_digest)
    string(SUBSTRING "${pose_shaderc_digest}" 0 16 pose_shaderc_id)
    set_property(SOURCE src/hair/vulkan.cpp APPEND PROPERTY COMPILE_DEFINITIONS HAIRDECK_SHADERC_ID="${pose_shaderc_id}")
    target_sources(avatelier_protores PRIVATE src/pose/smpl_vulkan.cpp src/hair/vulkan.cpp)
    target_link_libraries(avatelier_protores PRIVATE Vulkan::Vulkan Vulkan::shaderc_combined)
    target_compile_definitions(avatelier_autopose PRIVATE AVATELIER_SMPL_VULKAN)
endif()
