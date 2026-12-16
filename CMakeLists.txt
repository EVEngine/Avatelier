cmake_minimum_required(VERSION 3.24)
project(Avatelier LANGUAGES CXX)

include(ExternalProject)
set(engine "${CMAKE_CURRENT_SOURCE_DIR}/third_party/EVEngine")
if(NOT EXISTS "${engine}/external/zeroerr/CMakeLists.txt")
    message(FATAL_ERROR "Run git submodule update --init --recursive first")
endif()

# EVEngine uses CMAKE_SOURCE_DIR for its own sources and dependency bootstrap.
# Give it a separate CMake root while controlling the module graph here.
include("${engine}/cmake/module_manifest.cmake")
set(modules math graphics camera model3d animation ik avatar physics physics_cloth
            asset_import asset_graphics asset_physics)
foreach(name IN LISTS EVE_ALL_MODULES)
    if(EVE_MODULE_${name}_REQUIRED)
        list(APPEND modules "${name}")
    endif()
endforeach()

# The minimal preset also includes gameplay modules. Restrict it to the
# transitive dependencies of our roots and the engine's mandatory modules.
set(queue ${modules})
while(queue)
    list(POP_FRONT queue name)
    if(NOT name IN_LIST EVE_ALL_MODULES)
        message(FATAL_ERROR "Unknown EVEngine module: ${name}")
    endif()
    foreach(dep IN LISTS EVE_MODULE_${name}_DEPS)
        if(NOT dep IN_LIST modules)
            list(APPEND modules "${dep}")
            list(APPEND queue "${dep}")
        endif()
    endforeach()
endwhile()
list(REMOVE_DUPLICATES modules)
list(SORT modules)
message(STATUS "Avatelier engine modules: ${modules}")

set(options
    -DEVENGINE_PROFILE:STRING=minimal
    -DEVENGINE_BUILD_HOST:BOOL=OFF
    -DEVENGINE_BUILD_DEMO:BOOL=OFF
    -DEVENGINE_MODULE_LINKAGE:STRING=OBJECT
    -DBUILD_TESTING:BOOL=OFF)
if(NOT CMAKE_CONFIGURATION_TYPES)
    list(APPEND options "-DCMAKE_BUILD_TYPE:STRING=${CMAKE_BUILD_TYPE}")
endif()
foreach(name IN LISTS EVE_ALL_MODULES)
    if(name IN_LIST modules)
        list(APPEND options "-DEVENGINE_MODULE_${name}:BOOL=ON")
    else()
        list(APPEND options "-DEVENGINE_MODULE_${name}:BOOL=OFF")
    endif()
endforeach()
ExternalProject_Add(avatelier_engine
    SOURCE_DIR "${engine}"
    BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/engine"
    DOWNLOAD_COMMAND ""
    UPDATE_COMMAND ""
    CMAKE_CACHE_ARGS ${options}
    BUILD_ALWAYS TRUE
    INSTALL_COMMAND ""
    STEP_TARGETS configure)

add_custom_target(check_modules
    COMMAND "${CMAKE_COMMAND}" "-Dengine_build=${CMAKE_CURRENT_BINARY_DIR}/engine"
            "-Dexpected=${modules}" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/CheckModules.cmake"
    DEPENDS avatelier_engine-configure
    VERBATIM)

add_library(avatelier_body STATIC src/body.cpp)
target_include_directories(avatelier_body PUBLIC include)
target_compile_features(avatelier_body PUBLIC cxx_std_20)

# Compile the adapter against the pinned engine headers. Final native host
# linkage is separate from the standalone numerical example.
add_library(avatelier_evmesh OBJECT src/evmesh.cpp)
add_dependencies(avatelier_evmesh avatelier_engine-configure)
target_include_directories(avatelier_evmesh PRIVATE
    "${engine}/src/engine" "${engine}/src/modules" "${engine}/third-party/glm")
target_link_libraries(avatelier_evmesh PRIVATE avatelier_body)

add_executable(avatelier_fit_example examples/fit.cpp)
target_link_libraries(avatelier_fit_example PRIVATE avatelier_body)
include(CTest)
if(BUILD_TESTING)
    add_executable(body_tests tests/body.cpp)
    target_link_libraries(body_tests PRIVATE avatelier_body)
    add_test(NAME body COMMAND body_tests)
    add_test(NAME fit_example COMMAND avatelier_fit_example 800)
    set_tests_properties(fit_example PROPERTIES PASS_REGULAR_EXPRESSION "measured_mm.:800")
endif()
if(MSVC)
    target_compile_options(avatelier_evmesh PRIVATE /utf-8)
endif()

target_sources(avatelier_body PRIVATE src/mannequin.cpp)
add_executable(avatelier_mannequin examples/mannequin.cpp)
target_link_libraries(avatelier_mannequin PRIVATE avatelier_body)
if(BUILD_TESTING)
    add_executable(mannequin_tests tests/mannequin.cpp)
    target_link_libraries(mannequin_tests PRIVATE avatelier_body)
    add_test(NAME mannequin COMMAND mannequin_tests)
endif()
