###
 # CS2 library
 #
 # Copyright 2015 Przemyslaw Dobrowolski <przemyslaw.dobrowolski@xtb.com>
 #
 ##
cmake_minimum_required(VERSION 3.16...4.0)
project(decomp LANGUAGES CXX)

include(CheckCXXCompilerFlag)

# modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")

# cs2
find_package(CS2 REQUIRED)

# output directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../bin")

# optimizations
check_cxx_compiler_flag(-Ofast COMPILER_SUPPORT_OFAST)
if(COMPILER_SUPPORT_OFAST)
    set(COMPILER_RELEASE_OPTIMIZATION -Ofast)
else()
    set(COMPILER_RELEASE_OPTIMIZATION -O3)
endif()

set(decomp_HEADERS
)

set(decomp_SOURCES
    ${decomp_HEADERS}
    main.cpp
)

add_executable(decomp ${decomp_SOURCES})

target_compile_options(decomp
    PRIVATE
        -Wall
        -Wextra
        -pedantic
        -Wno-long-long
        -Wno-variadic-macros
        $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer -mtune=native>
)

target_link_libraries(decomp
    PRIVATE
        CS2::cs2
)
