if(NOT AVATELIER OR NOT OUTPUT)
    message(FATAL_ERROR "anatomy_obj.cmake requires -DAVATELIER and -DOUTPUT")
endif()
execute_process(
    COMMAND "${AVATELIER}" body --layer anatomy
    OUTPUT_FILE "${OUTPUT}"
    ERROR_VARIABLE anatomy_err
    RESULT_VARIABLE anatomy_rc)
if(NOT anatomy_rc EQUAL 0)
    message(FATAL_ERROR "avatelier body --layer anatomy exited ${anatomy_rc}\n${anatomy_err}")
endif()
file(STRINGS "${OUTPUT}" anatomy_names REGEX "o elbow_tendon\\.R")
if(NOT anatomy_names)
    message(FATAL_ERROR "anatomy export has no object elbow_tendon.R")
endif()
