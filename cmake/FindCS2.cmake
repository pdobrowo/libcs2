#
# Try to find the CS2 libraries
#
# Imported targets:
#   CS2::cs2   - shared CS2 library
#   CS2::cs2_s - static CS2 library
#
# Variables:
#   CS2_FOUND            - system has CS2 lib
#   CS2_INCLUDE_DIR      - the CS2 include directories
#   CS2_LIBRARY_DIR      - the CS2 library directory
#   CS2_LIBRARIES        - libraries needed to use CS2 (shared)
#   CS2_STATIC_LIBRARIES - libraries needed to use CS2 (static)
#

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}")

# cs2: base
get_filename_component(CS2_DIR "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

# deps: gmp
find_package(GMP REQUIRED)

# deps: qhull
set(QHULL_BASE_DIR "${CS2_DIR}/deps/qhull")
if(MSVC)
    set(QHULL_STATIC_LIB "${QHULL_BASE_DIR}/lib/qhullstatic_r.lib")
else()
    set(QHULL_STATIC_LIB "${QHULL_BASE_DIR}/lib/libqhullstatic_r.a")
endif()

# cs2: include
set(CS2_INCLUDE_DIR
    "${CS2_DIR}/inc"
    ${GMP_INCLUDE_DIR}
)

# cs2: library directory
set(CS2_LIBRARY_DIR "${CS2_DIR}/lib")

# platform system libraries
set(_cs2_sys_libs)
if(NOT MSVC)
    list(APPEND _cs2_sys_libs m)
endif()
if(UNIX AND CMAKE_DL_LIBS)
    list(APPEND _cs2_sys_libs ${CMAKE_DL_LIBS})
endif()
if(CMAKE_SYSTEM_NAME MATCHES "^(FreeBSD|OpenBSD|NetBSD|DragonFly)$")
    # link: backtrace, backtrace_symbols
    list(APPEND _cs2_sys_libs execinfo)
endif()
if(WIN32)
    # link: CaptureStackBackTrace / SymFromAddr / SymGetLineFromAddr64
    list(APPEND _cs2_sys_libs dbghelp)
endif()

# cs2: shared & static variable lists
set(CS2_LIBRARIES
    "${CS2_LIBRARY_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}cs2${CMAKE_SHARED_LIBRARY_SUFFIX}"
    ${GMP_LIBRARIES}
    "${QHULL_STATIC_LIB}"
    ${_cs2_sys_libs}
)

set(CS2_STATIC_LIBRARIES
    "${CS2_LIBRARY_DIR}/${CMAKE_STATIC_LIBRARY_PREFIX}cs2_s${CMAKE_STATIC_LIBRARY_SUFFIX}"
    ${GMP_LIBRARIES}
    "${QHULL_STATIC_LIB}"
    ${_cs2_sys_libs}
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(CS2
    DEFAULT_MSG
    CS2_DIR
    CS2_INCLUDE_DIR
    CS2_LIBRARY_DIR
)

if(CS2_FOUND)
    if(NOT TARGET CS2::cs2)
        add_library(CS2::cs2 SHARED IMPORTED)
        set_target_properties(CS2::cs2 PROPERTIES
            IMPORTED_LOCATION "${CS2_LIBRARY_DIR}/${CMAKE_SHARED_LIBRARY_PREFIX}cs2${CMAKE_SHARED_LIBRARY_SUFFIX}"
            INTERFACE_INCLUDE_DIRECTORIES "${CS2_INCLUDE_DIR}"
            INTERFACE_LINK_LIBRARIES "GMP::GMP;${QHULL_STATIC_LIB};${_cs2_sys_libs}"
        )
    endif()

    if(NOT TARGET CS2::cs2_s)
        add_library(CS2::cs2_s STATIC IMPORTED)
        set_target_properties(CS2::cs2_s PROPERTIES
            IMPORTED_LOCATION "${CS2_LIBRARY_DIR}/${CMAKE_STATIC_LIBRARY_PREFIX}cs2_s${CMAKE_STATIC_LIBRARY_SUFFIX}"
            INTERFACE_INCLUDE_DIRECTORIES "${CS2_INCLUDE_DIR}"
            INTERFACE_LINK_LIBRARIES "GMP::GMP;${QHULL_STATIC_LIB};${_cs2_sys_libs}"
        )
    endif()
endif()
