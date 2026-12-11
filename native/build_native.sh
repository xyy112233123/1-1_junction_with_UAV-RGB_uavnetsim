#!/usr/bin/env bash
set -euo pipefail
root=/ssd/xyy/for_sumo/outputs/cav_ppo/three_in_two_out_exp_20261206_05/ssm_fix_01
deps=/ssd/xyy/for_sumo/outputs/cotv_dublin_stage1_20261127/deps/root/usr
cmp "$root/MSDevice_SSM.original.cpp" "$root/sumo_src/src/microsim/devices/MSDevice_SSM.cpp"
cmp "$root/MSDevice_SSM.original.h" "$root/sumo_src/src/microsim/devices/MSDevice_SSM.h"
cp "$root/MSDevice_SSM.fixed.cpp" "$root/sumo_src/src/microsim/devices/MSDevice_SSM.cpp"
mkdir -p "$root/sumo_src/bin"
export PYTHONPATH=/usr/share/sumo/tools
export LD_LIBRARY_PATH="$deps/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
"$deps/bin/cmake" -S "$root/sumo_src" -B "$root/sumo_build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS_RELWITHDEBINFO='-O2 -g -UNDEBUG' -DCMAKE_C_FLAGS_RELWITHDEBINFO='-O2 -g -UNDEBUG' -DCMAKE_PREFIX_PATH="$deps" -DXercesC_INCLUDE_DIR="$deps/include" -DXercesC_LIBRARY=/usr/lib/x86_64-linux-gnu/libxerces-c-3.2.so -DCHECK_OPTIONAL_LIBS=OFF -DENABLE_PYTHON_BINDINGS=OFF -DENABLE_JAVA_BINDINGS=OFF -DFMI=OFF -DNETEDIT=OFF -DCMAKE_EXPORT_COMPILE_COMMANDS=ON > "$root/configure.log" 2>&1
"$deps/bin/cmake" --build "$root/sumo_build" --target sumo --parallel 8 > "$root/build.log" 2>&1
"$root/sumo_src/bin/sumo" --version > "$root/sumo_version.txt"
sha256sum "$root/sumo_src/bin/sumo" "$root/MSDevice_SSM.original.cpp" "$root/MSDevice_SSM.fixed.cpp" > "$root/native_SHA256.txt"
