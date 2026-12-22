execute_process(
    COMMAND "${exe}" garment "${pattern}" --obj
    OUTPUT_FILE "${out}"
    RESULT_VARIABLE result
    ERROR_VARIABLE errors)
if(result)
    message(FATAL_ERROR "Cannot tessellate ${pattern} (${result})\n${errors}")
endif()
