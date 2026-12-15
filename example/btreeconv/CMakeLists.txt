###
 # CS2 library
 #
 # Copyright 2015 Przemyslaw Dobrowolski <przemyslaw.dobrowolski@xtb.com>
 #
 ##
cmake_minimum_required(VERSION 3.16...4.0)
project(btreeconv LANGUAGES C CXX)

include(CheckCXXCompilerFlag)

# modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")

# cs2
find_package(CS2 REQUIRED)

# test
set(CS2_TEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../test")

# output directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../bin")

# optimizations
check_cxx_compiler_flag(-Ofast COMPILER_SUPPORT_OFAST)
if(COMPILER_SUPPORT_OFAST)
    set(COMPILER_RELEASE_OPTIMIZATION -Ofast)
else()
    set(COMPILER_RELEASE_OPTIMIZATION -O3)
endif()

set(btreeconv_HEADERS
    # test
    "${CS2_TEST_DIR}/inc/test/testpredg3f.h"
)

set(btreeconv_SOURCES
    ${btreeconv_HEADERS}
    main.cpp

    # test
    "${CS2_TEST_DIR}/src/testpredg3f.c"
)

add_executable(btreeconv ${btreeconv_SOURCES})

target_include_directories(btreeconv
    PRIVATE
        "${CS2_TEST_DIR}/inc"
)

target_compile_options(btreeconv
    PRIVATE
        -Wall
        -Wextra
        -pedantic
        -Wno-long-long
        -Wno-variadic-macros
        $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer -mtune=native>
)

target_link_libraries(btreeconv
    PRIVATE
        CS2::cs2
)
