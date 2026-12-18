###
 # CS2 library
 #
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 ##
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
