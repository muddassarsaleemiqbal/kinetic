#!/bin/sh
# Builds the five engines and all six runners. See README.md.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
: "${OSS:?where the sources are}" "${BESIDE:?where to build}"
mkdir -p "$BESIDE"

cmake -G Ninja -S "$OSS/box3d" -B "$BESIDE/b3" -DCMAKE_BUILD_TYPE=Release -DBOX3D_SAMPLES=OFF -DBOX3D_BENCHMARKS=ON \
    -DBOX3D_VALIDATE=OFF
ninja -C "$BESIDE/b3"
g++ -O2 -std=c++17 -I"$OSS/box3d/include" "$here/engines/box3d.cpp" -o "$BESIDE/run-box3d" \
    "$(find "$BESIDE/b3" -name 'libbox3d*.a')" -lpthread

cmake -G Ninja -S "$OSS/joltphysics/Build" -B "$BESIDE/jolt" -DCMAKE_BUILD_TYPE=Distribution -DTARGET_VIEWER=OFF \
    -DTARGET_SAMPLES=OFF -DTARGET_UNIT_TESTS=OFF -DTARGET_HELLO_WORLD=OFF -DJPH_USE_VK=OFF
ninja -C "$BESIDE/jolt"
# Jolt asks that whoever uses it is built with its own flags.
jolt="-DJPH_OBJECT_LAYER_BITS=16 -DJPH_OBJECT_STREAM -DJPH_USE_AVX -DJPH_USE_AVX2 -DJPH_USE_CPU_COMPUTE -DJPH_USE_F16C
    -DJPH_USE_FMADD -DJPH_USE_LZCNT -DJPH_USE_SSE4_1 -DJPH_USE_SSE4_2 -DJPH_USE_TZCNT -O3 -DNDEBUG -std=c++17
    -flto=auto -fno-rtti -ffp-contract=fast -mavx2 -mbmi -mpopcnt -mlzcnt -mf16c -mfma -mfpmath=sse -pthread"
# shellcheck disable=SC2086
g++ $jolt -I"$OSS/joltphysics" "$here/engines/jolt.cpp" "$BESIDE/jolt/libJolt.a" -o "$BESIDE/run-jolt"

python3 -m venv "$BESIDE/venv"
"$BESIDE/venv/bin/pip" install --no-deps mujoco==4.2.0 mujoco-core==4.2.0
mujoco=$(dirname "$(find "$BESIDE/venv" -name 'libmujoco.so*' | head -1)")
g++ -O2 -std=c++17 -I"$mujoco/include" "$here/engines/mujoco.cpp" -o "$BESIDE/run-mujoco" \
    "$(find "$mujoco" -name 'libmujoco.so*' | head -1)" -Wl,-rpath,"$mujoco"

cmake -G Ninja -S "$OSS/chrono" -B "$BESIDE/chrono" -DCMAKE_BUILD_TYPE=Release -DBUILD_DEMOS=OFF -DCH_ENABLE_YAML=OFF
ninja -C "$BESIDE/chrono" Chrono_core
g++ -O3 -march=native -fopenmp -std=c++17 -I"$OSS/chrono/src" -I"$BESIDE/chrono" \
    -I"$OSS/chrono/src/chrono/collision/bullet" -I/usr/include/eigen3 "$here/engines/chrono.cpp" \
    -o "$BESIDE/run-chrono" "$BESIDE/chrono/lib/libChrono_core.so" -Wl,-rpath,"$BESIDE/chrono/lib"

(cd "$here/rapier" && RUSTFLAGS="-C target-feature=+avx2,+fma" CARGO_TARGET_DIR="$BESIDE/target-rapier" \
    cargo build --release)
(cd "$here/kinetic" && CARGO_TARGET_DIR="$BESIDE/target-kinetic" cargo build --release)
