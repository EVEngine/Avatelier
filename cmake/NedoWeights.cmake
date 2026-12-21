if(EXISTS "${bin}")
    return()
endif()
if(NOT EXISTS "${pt}")
    message(FATAL_ERROR "First obtain the pinned checkpoint per docs/design/nedo.md.")
endif()
execute_process(
    COMMAND "${python}" "${script}" "${pt}" "${bin}"
    RESULT_VARIABLE result)
if(result)
    message(FATAL_ERROR "Weight conversion failed (${result})")
endif()
