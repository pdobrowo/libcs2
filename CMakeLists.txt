##
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 # This file is part of the Configuration Space Library (libcs2), a library
 # for creating configuration spaces of various motion planning problems.
 #
 # Permission is hereby granted, free of charge, to any person obtaining a copy
 # of this software and associated documentation files (the "Software"), to deal
 # in the Software without restriction, including without limitation the rights
 # to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 # copies of the Software, and to permit persons to whom the Software is
 # furnished to do so, subject to the following conditions:
 #
 # The above copyright notice and this permission notice shall be included in
 # all copies or substantial portions of the Software.
 #
 # THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 # IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 # FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 # AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 # LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 # OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 # SOFTWARE.
 ##
cmake_minimum_required(VERSION 3.16...4.0)
project(cs2 LANGUAGES C CXX)

# options
option(BUILD_TESTING "Build unit tests" ON)
option(CS2_BUILD_EXAMPLES "Build example binaries" ON)

# export compile_commands.json for clangd/tooling
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# deps: gmp (system)
find_package(GMP REQUIRED)

# feature detection
include(CheckIncludeFile)
check_include_file(execinfo.h CS2_HAVE_EXECINFO_H)

# deps: qhull (local)
set(QHULL_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/deps/qhull")

# optimizations
set(COMPILER_RELEASE_OPTIMIZATION -O3)

# output directories
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/lib")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/lib")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/bin")

# inc
set(cs2_HEADERS
    # floating-point arithmetic
    inc/cs2/vec3f.h
    inc/cs2/vec4f.h
    inc/cs2/mat33f.h
    inc/cs2/mat44f.h
    inc/cs2/plane3f.h
    inc/cs2/plane4f.h
    inc/cs2/pin3f.h
    inc/cs2/spin3f.h
    inc/cs2/spinquad3f.h
    inc/cs2/predh3f.h
    inc/cs2/preds3f.h
    inc/cs2/predg3f.h
    inc/cs2/predbb3f.h
    inc/cs2/predtt3f.h
    inc/cs2/predcc3f.h
    inc/cs2/predmm3f.h
    inc/cs2/bezierqq1f.h
    inc/cs2/bezierqq4f.h
    inc/cs2/beziertreeqq4f.h
    inc/cs2/hull4f.h
    inc/cs2/mathf.h

    # exact integer arithmetic
    inc/cs2/vec3z.h
    inc/cs2/vec4z.h
    inc/cs2/mat33z.h
    inc/cs2/mat44z.h
    inc/cs2/plane3z.h
    inc/cs2/plane4z.h
    inc/cs2/pin3z.h
    inc/cs2/spin3z.h
    inc/cs2/spinquad3z.h
    inc/cs2/predh3z.h
    inc/cs2/preds3z.h
    inc/cs2/predg3z.h

    # other
    inc/cs2/arch.h
    inc/cs2/defs.h
    inc/cs2/plugin.h
    inc/cs2/timer.h
    inc/cs2/rand.h
    inc/cs2/mem.h
    inc/cs2/fmt.h
    inc/cs2/assert.h
    inc/cs2/color.h
)

# src
set(cs2_SOURCES
    ${cs2_HEADERS}

    # floating-point arithmetic
    src/vec3f.c
    src/vec4f.c
    src/mat33f.c
    src/mat44f.c
    src/plane3f.c
    src/plane4f.c
    src/pin3f.c
    src/spin3f.c
    src/spinquad3f.c
    src/predh3f.c
    src/preds3f.c
    src/predg3f.c
    src/predbb3f.c
    src/predtt3f.c
    src/predcc3f.c
    src/predmm3f.c
    src/bezierqq1f.c
    src/bezierqq4f.c
    src/beziertreeqq4f.c
    src/hull4f.c
    src/mathf.c

    # exact integer arithmetic
    src/vec3z.c
    src/vec4z.c
    src/mat33z.c
    src/mat44z.c
    src/plane3z.c
    src/plane4z.c
    src/pin3z.c
    src/spin3z.c
    src/spinquad3z.c
    src/predh3z.c
    src/preds3z.c
    src/predg3z.c

    # other
    src/plugin.c
    src/timer.c
    src/rand.c
    src/mem.c
    src/fmt.c
    src/assert.c
)

add_library(cs2 SHARED ${cs2_SOURCES})
add_library(cs2_s STATIC ${cs2_SOURCES})
add_library(CS2::cs2 ALIAS cs2)
add_library(CS2::cs2_s ALIAS cs2_s)

set_target_properties(cs2 PROPERTIES C_VISIBILITY_PRESET hidden)
target_compile_definitions(cs2 PRIVATE CS2_BUILD_SHARED)
target_compile_definitions(cs2_s PUBLIC CS2_STATIC)

if(MSVC)
    set(QHULL_STATIC_LIB "${QHULL_BASE_DIR}/lib/qhullstatic_r.lib")
else()
    set(QHULL_STATIC_LIB "${QHULL_BASE_DIR}/lib/libqhullstatic_r.a")
endif()

foreach(_target IN ITEMS cs2 cs2_s)
    target_include_directories(${_target}
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}/inc"
        PRIVATE
            "${QHULL_BASE_DIR}/include"
    )

    if(NOT MSVC)
        target_compile_definitions(${_target} PRIVATE _GNU_SOURCE)
    endif()

    if(CS2_HAVE_EXECINFO_H)
        target_compile_definitions(${_target} PRIVATE CS2_HAVE_EXECINFO_H)
    endif()

    if(MSVC)
        target_compile_options(${_target}
            PRIVATE
                /W4
                $<$<CONFIG:Release>:/O2>
        )
    else()
        target_compile_options(${_target}
            PRIVATE
                -Wall
                -Wextra
                -Wno-long-long
                -Wformat=2
                $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer>
        )
    endif()

    target_link_libraries(${_target}
        PUBLIC
            GMP::GMP
            "${QHULL_STATIC_LIB}"
    )

    if(NOT MSVC)
        target_link_libraries(${_target} PUBLIC m)
    endif()

    if(UNIX AND CMAKE_DL_LIBS)
        target_link_libraries(${_target} PUBLIC ${CMAKE_DL_LIBS})
    endif()

    if(CMAKE_SYSTEM_NAME MATCHES "^(FreeBSD|OpenBSD|NetBSD|DragonFly)$")
        # link: backtrace, backtrace_symbols
        target_link_libraries(${_target} PUBLIC execinfo)
    endif()

    if(WIN32)
        # link: CaptureStackBackTrace / SymFromAddr / SymGetLineFromAddr64
        target_link_libraries(${_target} PUBLIC dbghelp)
    endif()
endforeach()

message(STATUS "CS2 system: ${CMAKE_SYSTEM_NAME}")
message(STATUS "CS2 system version: ${CMAKE_SYSTEM_VERSION}")
message(STATUS "CS2 compiler: ${CMAKE_C_COMPILER_ID}")
message(STATUS "CS2 processor: ${CMAKE_SYSTEM_PROCESSOR}")

# tests
if(BUILD_TESTING)
    enable_testing()
    add_subdirectory(test)
endif()

# examples
if(CS2_BUILD_EXAMPLES)
    add_subdirectory(example/btreeconv)
    add_subdirectory(example/decomp)
    add_subdirectory(example/exact)
    add_subdirectory(example/float)
    add_subdirectory(example/mplanner)
endif()
