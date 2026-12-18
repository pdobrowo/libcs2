###
 # CS2 library
 #
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 ##
# test
set(CS2_TEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../test")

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
