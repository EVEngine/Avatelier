if(NOT AVATELIER_WITH_EVENGINE)
    message(FATAL_ERROR "The workbench requires AVATELIER_WITH_EVENGINE=ON")
endif()
if(NOT WIN32)
    message(FATAL_ERROR "The character workbench host is built on Windows")
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(AVATELIER_STUDIO_INPUT "${CMAKE_SOURCE_DIR}/data/body" CACHE PATH
    "Directory containing male-layers.glb and female-layers.glb")

set(studio_dir "${CMAKE_BINARY_DIR}/studio")
set(studio_engine "${CMAKE_BINARY_DIR}/studio-engine")
set(nedo_pt "${CMAKE_SOURCE_DIR}/data/garment/nedo.pt")
set(nedo_bin "${CMAKE_SOURCE_DIR}/data/garment/nedo.bin")
set(vest_obj "${CMAKE_BINARY_DIR}/studio-vest.obj")

add_custom_command(
    OUTPUT "${studio_dir}/male.bin" "${studio_dir}/female.bin"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${studio_dir}"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tools/studio/pack.py"
            "${AVATELIER_STUDIO_INPUT}" "${studio_dir}"
    DEPENDS "${CMAKE_SOURCE_DIR}/tools/studio/pack.py"
    COMMENT "Pack layered body models"
    VERBATIM)

add_custom_command(
    OUTPUT "${vest_obj}"
    COMMAND "${CMAKE_COMMAND}"
            "-Dexe=$<TARGET_FILE:avatelier>"
            "-Dpattern=${CMAKE_SOURCE_DIR}/data/patterns/vest.ava"
            "-Dout=${vest_obj}"
            -P "${CMAKE_SOURCE_DIR}/cmake/CaptureStdout.cmake"
    DEPENDS avatelier "${CMAKE_SOURCE_DIR}/data/patterns/vest.ava"
    COMMENT "Tessellate the vest pattern"
    VERBATIM)

add_custom_command(
    OUTPUT "${studio_dir}/garment.bin"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tools/garment/pack_garment.py"
            "${vest_obj}" "${studio_dir}"
    DEPENDS "${vest_obj}" "${CMAKE_SOURCE_DIR}/tools/garment/pack_garment.py"
            "${studio_dir}/male.bin"
    COMMENT "Pack the painting workspace"
    VERBATIM)

ExternalProject_Add(avatelier_studio_host
    SOURCE_DIR "${CMAKE_SOURCE_DIR}/third_party/EVEngine"
    BINARY_DIR "${studio_engine}"
    DOWNLOAD_COMMAND ""
    UPDATE_COMMAND ""
    CMAKE_ARGS
        "-C${CMAKE_BINARY_DIR}/avatelier_engine-prefix/tmp/avatelier_engine-cache-$<CONFIG>.cmake"
    CMAKE_CACHE_ARGS
        -DEVENGINE_BUILD_HOST:BOOL=ON
        -DEVENGINE_MODULE_font:BOOL=ON
        -DEVENGINE_MODULE_tensor:BOOL=ON
        -DCMAKE_SUPPRESS_REGENERATION:BOOL=ON
        "-DCMAKE_PROJECT_EVEngine_INCLUDE:FILEPATH=${CMAKE_SOURCE_DIR}/cmake/StudioRuntime.cmake"
        "-DAVATELIER_STUDIO_LIBDIR:PATH=${CMAKE_BINARY_DIR}"
    BUILD_COMMAND "${CMAKE_COMMAND}" --build "${studio_engine}" --config "$<CONFIG>" --target eve
    INSTALL_COMMAND ""
    BUILD_ALWAYS TRUE
    DEPENDS avatelier_engine-configure avatelier_protores avatelier_body avatelier_pattern)

set(pattern_copies "")
foreach(name IN ITEMS oxford dress blazer hoodie)
    list(APPEND pattern_copies COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${CMAKE_SOURCE_DIR}/data/patterns/${name}.ava" "${studio_dir}/patterns/${name}.ava")
endforeach()
file(GLOB hair_models "${CMAKE_SOURCE_DIR}/data/hair/*.glb")
set(hair_copies "")
foreach(model IN LISTS hair_models)
    list(APPEND hair_copies COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${model}" "${studio_dir}/hair/")
endforeach()
file(GLOB engine_licenses "${CMAKE_SOURCE_DIR}/third_party/EVEngine/LICENSE*")
set(license_copies "")
foreach(license IN LISTS engine_licenses)
    list(APPEND license_copies COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${license}" "${studio_dir}/")
endforeach()

add_custom_target(studio_assets
    DEPENDS "${studio_dir}/male.bin" "${studio_dir}/female.bin" "${studio_dir}/garment.bin")

add_custom_target(studio
    COMMAND "${CMAKE_COMMAND}"
            "-Dpython=${Python3_EXECUTABLE}"
            "-Dscript=${CMAKE_SOURCE_DIR}/tools/garment/nedo_weights.py"
            "-Dpt=${nedo_pt}"
            "-Dbin=${nedo_bin}"
            -P "${CMAKE_SOURCE_DIR}/cmake/NedoWeights.cmake"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${studio_dir}/patterns" "${studio_dir}/hair"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${nedo_bin}" "${studio_dir}/patterns/nedo.bin"
    ${pattern_copies}
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${studio_engine}/src/engine/$<CONFIG>/studio.exe" "${studio_dir}/studio.exe"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/third_party/EVEngine/src/scripts/load.nut" "${studio_dir}/load.nut"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/apps/studio/config.nut" "${studio_dir}/config.nut"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/apps/studio/main.nut" "${studio_dir}/main.nut"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_SOURCE_DIR}/apps/studio/README.md" "${studio_dir}/README.md"
    ${license_copies}
    ${hair_copies}
    COMMENT "Stage the character workbench"
    VERBATIM)
add_dependencies(studio avatelier_studio_host studio_assets)
