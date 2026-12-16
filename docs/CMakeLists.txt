cmake_minimum_required(VERSION 3.24)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(AvatelierDocs NONE)
endif()
get_filename_component(root "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
find_program(AVATELIER_DOXYGEN NAMES doxygen)
if(NOT AVATELIER_DOXYGEN)
    if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
        message(FATAL_ERROR "Install Doxygen or set AVATELIER_DOXYGEN to its executable")
    endif()
    message(STATUS "Doxygen unavailable, skipping the optional docs target")
    return()
endif()
configure_file(Doxyfile.in Doxyfile @ONLY)
add_custom_target(docs
    COMMAND "${AVATELIER_DOXYGEN}" Doxyfile
    COMMAND "${CMAKE_COMMAND}" -P "${CMAKE_CURRENT_SOURCE_DIR}/verify.cmake"
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    VERBATIM)
