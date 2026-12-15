###
 # CS2 library
 #
 # Copyright 2015 Przemyslaw Dobrowolski <przemyslaw.dobrowolski@xtb.com>
 #
 ##
cmake_minimum_required(VERSION 3.16...4.0)
project(mplanner LANGUAGES C CXX)

# modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")

# cs2
find_package(CS2 REQUIRED)

# test
set(CS2_TEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../test")

# output directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../bin")

# optimizations
set(COMPILER_RELEASE_OPTIMIZATION -O3)

set(mplanner_HEADERS
    # test
    "${CS2_TEST_DIR}/inc/test/testpredg3f.h"
)

set(mplanner_SOURCES
    ${mplanner_HEADERS}
    main.cpp

    # test
    "${CS2_TEST_DIR}/src/testpredg3f.c"
)

add_executable(mplanner ${mplanner_SOURCES})

target_include_directories(mplanner
    PRIVATE
        "${CS2_TEST_DIR}/inc"
)

target_compile_options(mplanner
    PRIVATE
        -Wall
        -Wextra
        -Wno-long-long
        -Wno-variadic-macros
        $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer -mtune=native>
)

target_link_libraries(mplanner
    PRIVATE
        CS2::cs2
)
