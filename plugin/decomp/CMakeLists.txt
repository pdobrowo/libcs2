###
 # CS2 library
 # plugin: decomp
 #
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 ##
cmake_minimum_required(VERSION 3.16...4.0)
project(decomp LANGUAGES CXX)

# modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")

# cs2
find_package(CS2 REQUIRED)

# CGAL
find_package(CGAL REQUIRED)
include(${CGAL_USE_FILE})

# output directory
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../bin")

# inc
set(decomp_HEADERS
    decomp3f.h
)

# src
set(decomp_SOURCES
    ${decomp_HEADERS}
    decomp3f.cpp
)

add_library(decomp SHARED ${decomp_SOURCES})

set_target_properties(decomp PROPERTIES CXX_VISIBILITY_PRESET hidden)

target_include_directories(decomp
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/inc"
)

if(MSVC)
    target_compile_options(decomp
        PRIVATE
            /W4
            $<$<CONFIG:Release>:/O2>
    )
else()
    target_compile_options(decomp
        PRIVATE
            -Wall
            -Wextra
            -pedantic
            -Wno-long-long
            $<$<CONFIG:Release>:-fomit-frame-pointer>
    )
endif()

target_link_libraries(decomp
    PRIVATE
        CS2::cs2
)

message(STATUS "CS2 system: ${CMAKE_SYSTEM_NAME}")
message(STATUS "CS2 system version: ${CMAKE_SYSTEM_VERSION}")
message(STATUS "CS2 compiler: ${CMAKE_CXX_COMPILER_ID}")
message(STATUS "CS2 processor: ${CMAKE_SYSTEM_PROCESSOR}")
