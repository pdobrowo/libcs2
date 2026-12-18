#!/bin/sh
set -e

if [ -d include ]; then
    echo "qhull: already built"
else (
    echo "qhull: build"
    rm -rf include lib .build
    git clone https://github.com/qhull/qhull .build
    (
        cd .build;
        git checkout tags/v8.1-alpha6
        cmake -S . -B .cmake -G "Unix Makefiles" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="`pwd`/install" -DCMAKE_POSITION_INDEPENDENT_CODE:BOOL=true -DBUILD_SHARED_LIBS=OFF
        cmake --build .cmake -j 2
        cmake --install .cmake
    )
    mv .build/install/include .
    mkdir lib
    cp .build/install/lib/lib*.a lib
    echo "qhull: done"
)
fi

