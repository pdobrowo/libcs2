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
# includes
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    include(CodeCoverage)
    append_coverage_compiler_flags()
endif()

# deps: cmocka (local)
set(CMOCKA_BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../deps/cmocka")

# inc
set(test_HEADERS
    # runner
    inc/test/test.h

    # test
    inc/test/testpredg3f.h
)

# colocated suites (src/*_test.c)
file(GLOB test_COLOCATED_SUITES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*_test.c")

# src
set(test_SOURCES
    ${test_HEADERS}

    # runner
    src/main.c
    src/test.c

    # test
    src/testpredg3f.c

    # colocated suites
    ${test_COLOCATED_SUITES}
)

add_executable(cs2_test ${test_SOURCES})

set_target_properties(cs2_test PROPERTIES
    OUTPUT_NAME test
    C_STANDARD 99
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)

target_include_directories(cs2_test
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/inc"
        "${CMOCKA_BASE_DIR}/include"
)

target_compile_definitions(cs2_test PRIVATE _GNU_SOURCE)

target_compile_options(cs2_test
    PRIVATE
        -Wall
        -Wextra
        -Wno-long-long
        -Wformat=2
        -Wno-variadic-macros
        $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer -mtune=native>
)

target_link_libraries(cs2_test
    PRIVATE
        CS2::cs2_s
        "${CMOCKA_BASE_DIR}/lib/libcmocka.a"
)

if(CMAKE_SYSTEM_NAME STREQUAL "SunOS")
    target_link_options(cs2_test PRIVATE -fstack-protector-strong)
endif()

add_test(NAME cs2_test COMMAND cs2_test)

# code coverage
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    setup_target_for_coverage_gcovr_html(NAME test_coverage EXECUTABLE cs2_test DEPENDENCIES cs2_test)
endif()
