###
 # CS2 library
 #
 # Copyright (c) 2015-2026 Przemysław Dobrowolski
 #
 ##
set(float_HEADERS
)

set(float_SOURCES
    ${float_HEADERS}
    main.cpp
)

add_executable(float ${float_SOURCES})

target_compile_options(float
    PRIVATE
        -Wall
        -Wextra
        -pedantic
        -Wno-long-long
        -Wno-variadic-macros
        $<$<CONFIG:Release>:${COMPILER_RELEASE_OPTIMIZATION} -fomit-frame-pointer -mtune=native>
)

target_link_libraries(float
    PRIVATE
        CS2::cs2
)
