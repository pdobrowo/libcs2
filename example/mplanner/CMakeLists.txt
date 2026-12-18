###
 # CS2 library
 #
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 ##
# test
set(CS2_TEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../test")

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
