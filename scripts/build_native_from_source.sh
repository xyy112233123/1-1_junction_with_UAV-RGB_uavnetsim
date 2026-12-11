#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
build="$root/outputs/native_source_build"
mkdir "$build"
tar -xzf "$root/native/sumo-patched-source.tar.gz" -C "$build"
cmake -S "$build/sumo_src" -B "$build/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS_RELWITHDEBINFO='-O2 -g -UNDEBUG' -DCHECK_OPTIONAL_LIBS=OFF -DENABLE_PYTHON_BINDINGS=OFF -DENABLE_JAVA_BINDINGS=OFF -DFMI=OFF -DNETEDIT=OFF
cmake --build "$build/build" --target sumo --parallel "${COTV_BUILD_JOBS:-4}"
sha256sum "$build/sumo_src/bin/sumo"
