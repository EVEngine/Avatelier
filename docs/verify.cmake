foreach(page index cpp_api group__measurements group__physiology group__posing group__clothing group__adapters garment_guide user_zh user_en dev_zh dev_en anatomy_zh anatomy_en namespaceavatelier
        cli_reference character_notes architecture recipe_proposal workflow studio_guide assets
        mcp_guide troubleshooting formats layers_zh layers_en research_index roadmap testing body_engines)
    if(NOT EXISTS "html/${page}.html")
        message(FATAL_ERROR "Missing page: ${page}")
    endif()
endforeach()
file(READ "html/namespaceavatelier.html" api)
foreach(symbol circumference_mm fit_channel fit_mesh_ring mannequin evaluate_body fit_upper_arm measure_recipe fit_measurement inspect_outfit load_engine_surface to_engine_skeleton anatomy_geometry)
    if(NOT api MATCHES "${symbol}")
        message(FATAL_ERROR "Missing API: ${symbol}")
    endif()
endforeach()
message(STATUS "Verified guide pages and public API")
