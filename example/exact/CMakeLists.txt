###
 # CS2 library
 #
 # Copyright 2015 Przemyslaw Dobrowolski <przemyslaw.dobrowolski@xtb.com>
 #
 ##
cmake_minimum_required(VERSION 3.16...4.0)
project(exact LANGUAGES CXX)

# modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../cmake")

# cs2
find_package(CS2 REQUIRED)

# output directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../bin")

# optimizations
set(COMPILER_RELEASE_OPTIMIZATION -O3)

set(exact_HEADERS
)

set(exact_SOURCES
    ${exact_HEADERS}
    main.cpp
)

add_executable(exact ${exact_SOURCES})

target_compile_options(exact
    PRIVATE
        -Wall
        -Wextra
        -pedantic
        -Wno-long-long
        -Wno-variadic-macros
        $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer -mtune=native>
)

target_link_libraries(exact
    PRIVATE
        CS2::cs2
)
