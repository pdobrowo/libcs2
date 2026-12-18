###
 # CS2 library
 #
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 ##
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
