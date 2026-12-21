if(NOT AVATELIER_WITH_EVENGINE)
    message(FATAL_ERROR "The live cloth host requires AVATELIER_WITH_EVENGINE=ON")
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(live_dir "${CMAKE_BINARY_DIR}/live")
set(live_engine "${CMAKE_BINARY_DIR}/live-engine")
set(nedo_pt "${CMAKE_SOURCE_DIR}/data/garment/nedo.pt")
set(nedo_bin "${CMAKE_SOURCE_DIR}/data/garment/nedo.bin")
set(live_font "${CMAKE_SOURCE_DIR}/third_party/EVEngine/examples/afterstorm/assets/fonts/DejaVuSans-Bold.ttf")

ExternalProject_Add(avatelier_live_host
    SOURCE_DIR "${CMAKE_SOURCE_DIR}/third_party/EVEngine"
    BINARY_DIR "${live_engine}"
    DOWNLOAD_COMMAND ""
    UPDATE_COMMAND ""
    CMAKE_ARGS
        "-C${CMAKE_BINARY_DIR}/avatelier_engine-prefix/tmp/avatelier_engine-cache-$<CONFIG>.cmake"
    CMAKE_CACHE_ARGS
        -DEVENGINE_BUILD_HOST:BOOL=ON
        -DEVENGINE_MODULE_font:BOOL=ON
        -DCMAKE_SUPPRESS_REGENERATION:BOOL=ON
        "-DCMAKE_PROJECT_EVEngine_INCLUDE:FILEPATH=${CMAKE_SOURCE_DIR}/cmake/LiveRuntime.cmake"
        "-DAVATELIER_LIVE_LIBDIR:PATH=${CMAKE_BINARY_DIR}"
    BUILD_COMMAND "${CMAKE_COMMAND}" --build "${live_engine}" --config "$<CONFIG>" --target eve
    INSTALL_COMMAND ""
    BUILD_ALWAYS TRUE
    DEPENDS avatelier_engine-configure avatelier_live avatelier_pattern avatelier_body)

if(CMAKE_CONFIGURATION_TYPES)
    set(live_exe "${live_engine}/src/engine/$<CONFIG>/live${CMAKE_EXECUTABLE_SUFFIX}")
else()
    set(live_exe "${live_engine}/src/engine/live${CMAKE_EXECUTABLE_SUFFIX}")
endif()

add_custom_target(live
    COMMAND "${CMAKE_COMMAND}"
            "-Dpython=${Python3_EXECUTABLE}"
            "-Dscript=${CMAKE_SOURCE_DIR}/tools/garment/nedo_weights.py"
            "-Dpt=${nedo_pt}"
            "-Dbin=${nedo_bin}"
            -P "${CMAKE_SOURCE_DIR}/cmake/NedoWeights.cmake"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${live_dir}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${live_exe}" "${live_dir}/live${CMAKE_EXECUTABLE_SUFFIX}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/third_party/EVEngine/src/scripts/load.nut" "${live_dir}/load.nut"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/src/garment/live/config.nut" "${live_dir}/config.nut"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/src/garment/live/main.nut" "${live_dir}/main.nut"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${live_font}" "${live_dir}/DejaVuSans-Bold.ttf"
    COMMENT "Stage the live cloth host"
    VERBATIM)
add_dependencies(live avatelier_live_host)
