# Static Poco Foundation and JSON for the avatelier CLI.
# The sources are vendored in third_party/poco. EVEngine ignores its own
# third-party/ checkout, so that tree is not available on CI.
# Platform *_UNIX.cpp / *_WIN32.cpp files are #included by the portable
# translation units, so only the unsuffixed sources are compiled.
function(avatelier_link_poco target)
    if(NOT TARGET avatelier_poco_foundation)
        set(poco "${CMAKE_CURRENT_SOURCE_DIR}/third_party/poco")
        file(GLOB foundation_src CONFIGURE_DEPENDS "${poco}/Foundation/src/*.cpp")
        list(FILTER foundation_src EXCLUDE REGEX "_[^/\\\\]+\\.cpp$")
        if(WIN32)
            list(FILTER foundation_src EXCLUDE REGEX "SyslogChannel\\.cpp$")
            file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/poco")
            file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/poco/pocomsg.h"
[=[
#pragma once
#define POCO_CTG_FATAL 0x00000001L
#define POCO_CTG_CRITICAL 0x00000002L
#define POCO_CTG_ERROR 0x00000003L
#define POCO_CTG_WARNING 0x00000004L
#define POCO_CTG_NOTICE 0x00000005L
#define POCO_CTG_INFORMATION 0x00000006L
#define POCO_CTG_DEBUG 0x00000007L
#define POCO_CTG_TRACE 0x00000008L
#define POCO_MSG_LOG 0x00001000L
]=])
        else()
            list(FILTER foundation_src EXCLUDE REGEX "WindowsConsoleChannel\\.cpp$|EventLogChannel\\.cpp$")
        endif()
        file(GLOB foundation_c CONFIGURE_DEPENDS
            "${poco}/Foundation/src/pcre_*.c"
            "${poco}/Foundation/src/adler32.c"
            "${poco}/Foundation/src/compress.c"
            "${poco}/Foundation/src/crc32.c"
            "${poco}/Foundation/src/deflate.c"
            "${poco}/Foundation/src/infback.c"
            "${poco}/Foundation/src/inffast.c"
            "${poco}/Foundation/src/inflate.c"
            "${poco}/Foundation/src/inftrees.c"
            "${poco}/Foundation/src/trees.c"
            "${poco}/Foundation/src/zutil.c")
        set_source_files_properties(${foundation_c} PROPERTIES LANGUAGE C)
        add_library(avatelier_poco_foundation STATIC ${foundation_src} ${foundation_c})
        target_include_directories(avatelier_poco_foundation
            PUBLIC "${poco}/Foundation/include"
            PRIVATE "${poco}/Foundation/src" "${CMAKE_CURRENT_BINARY_DIR}/poco")
        target_compile_features(avatelier_poco_foundation PUBLIC cxx_std_17)
        target_compile_definitions(avatelier_poco_foundation PUBLIC
            POCO_STATIC POCO_NO_AUTOMATIC_LIBS POCO_ENABLE_CPP11 POCO_ENABLE_CPP14)
        if(WIN32)
            target_compile_definitions(avatelier_poco_foundation PUBLIC
                POCO_OS_FAMILY_WINDOWS UNICODE _UNICODE)
            target_link_libraries(avatelier_poco_foundation PUBLIC iphlpapi)
        elseif(APPLE)
            target_compile_definitions(avatelier_poco_foundation PUBLIC
                POCO_OS_FAMILY_UNIX POCO_HAVE_IPv6 POCO_NO_STAT64)
            target_link_libraries(avatelier_poco_foundation PUBLIC ${CMAKE_DL_LIBS})
        elseif(UNIX)
            target_compile_definitions(avatelier_poco_foundation PUBLIC
                POCO_OS_FAMILY_UNIX _REENTRANT _THREAD_SAFE _LARGEFILE64_SOURCE
                _FILE_OFFSET_BITS=64 _XOPEN_SOURCE=500 POCO_HAVE_FD_EPOLL)
            target_link_libraries(avatelier_poco_foundation PUBLIC pthread ${CMAKE_DL_LIBS} rt)
        endif()
        if(MSVC)
            target_compile_definitions(avatelier_poco_foundation PRIVATE _CRT_SECURE_NO_WARNINGS)
        endif()

        file(GLOB json_src CONFIGURE_DEPENDS "${poco}/JSON/src/*.cpp")
        list(APPEND json_src "${poco}/JSON/src/pdjson.c")
        add_library(avatelier_poco_json STATIC ${json_src})
        if(WIN32)
            set_source_files_properties("${poco}/JSON/src/pdjson.c" PROPERTIES LANGUAGE CXX)
        endif()
        target_include_directories(avatelier_poco_json
            PUBLIC "${poco}/JSON/include"
            PRIVATE "${poco}/JSON/src")
        target_link_libraries(avatelier_poco_json PUBLIC avatelier_poco_foundation)
        target_compile_features(avatelier_poco_json PUBLIC cxx_std_17)
        if(MSVC)
            target_compile_definitions(avatelier_poco_json PRIVATE _CRT_SECURE_NO_WARNINGS)
        endif()
    endif()
    target_link_libraries(${target} PRIVATE avatelier_poco_json)
endfunction()
