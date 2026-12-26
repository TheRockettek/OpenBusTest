#!/usr/bin/env bash
set -euo pipefail

export OPENBUS_OMSI_ROOT="/home/rock/.local/share/Steam/steamapps/common/OMSI 2"
if [[ "${OPENBUS_BENCHMARK:-0}" == "1" ]]; then
    export OPENBUS_BUS_CONFIG="${OPENBUS_BUS_CONFIG:-Vehicles/MAN_DL05/MAN_DL05.bus}"
    export OPENBUS_MODEL_CONFIG="${OPENBUS_MODEL_CONFIG:-Vehicles/MAN_DL05/Model/DL05.cfg}"
fi
export OPENBUS_VSYNC="off"

# General settings for OpenBus
export OPENBUS_MAP_AI_COUNT="100"
export OPENBUS_MAP_BUS_COUNT="20"
export OPENBUS_MAP_HUMAN_COUNT="100"
export OPENBUS_MAP_TRAFFIC_DENSITY_MULTIPLIER="1"
export OPENBUS_MAP_AI_SPAWN_DIAGNOSTICS="1"
export OPENBUS_MAP_AI_SPAWN_VISIBLE="0"
export OPENBUS_MAP_SURFACE_HEIGHT_FALLBACK="1"

# Performance settings for OpenBus
export OPENBUS_ASSET_WORKERS="24"
export OPENBUS_FRUSTUM_CULLING="1"
export OPENBUS_MATERIAL_BATCHING="1"

# Rendering settings for OpenBus
export OPENBUS_MIN_OBJECT_SIZE_MIRRORS_PERCENT="10"
export OPENBUS_MIN_OBJECT_SIZE_MAIN_VIEW_PERCENT="1"

# Audio settings for OpenBus
export OPENBUS_DOPPLER="1"

# Reflection settings for OpenBus
export OPENBUS_REFLECTION_SIZE="1024"
export OPENBUS_REFLECTION_INTERVAL="4"
export OPENBUS_REFLECTION_TRANSPARENT="1"

# Physics settings for OpenBus
export OPENBUS_WHEELS_FROM_ODE="0"

# Script settings for OpenBus
export OPENBUS_SCRIPT_BACKEND="native"
export OPENBUS_SCRIPT_HZ="60"

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build-linux-clang}"
CLANG_C_COMPILER="${OPENBUS_CLANG:-clang}"
CLANG_CXX_COMPILER="${OPENBUS_CLANGXX:-clang++}"

cd "$ROOT_DIR"
if ! command -v "$CLANG_C_COMPILER" >/dev/null 2>&1; then
    printf 'Clang C compiler not found: %s. Install Clang or set OPENBUS_CLANG.\n' \
        "$CLANG_C_COMPILER" >&2
    exit 1
fi
if ! command -v "$CLANG_CXX_COMPILER" >/dev/null 2>&1; then
    printf 'Clang C++ compiler not found: %s. Install Clang or set OPENBUS_CLANGXX.\n' \
        "$CLANG_CXX_COMPILER" >&2
    exit 1
fi

cmake -S . -B "$BUILD_DIR" \
    -DCMAKE_C_COMPILER="$CLANG_C_COMPILER" \
    -DCMAKE_CXX_COMPILER="$CLANG_CXX_COMPILER" \
    -DCMAKE_BUILD_TYPE=Release \
    -DOPENBUS_ENABLE_PERF_TRACE=OFF
cmake --build "$BUILD_DIR" --target OpenBus --parallel 8

# Preferences live beside each executable. A new regular build should start
# with the user's existing profiling settings rather than different defaults.
GRAPHICS_PREFERENCES="$BUILD_DIR/OpenBus_graphics.ini"
PROFILE_GRAPHICS_PREFERENCES="$ROOT_DIR/build-linux-profile-clang/OpenBus_graphics.ini"
if [[ ! -e "$GRAPHICS_PREFERENCES" && -f "$PROFILE_GRAPHICS_PREFERENCES" ]]; then
    cp -- "$PROFILE_GRAPHICS_PREFERENCES" "$GRAPHICS_PREFERENCES"
    printf 'Initialized graphics settings from %s\n' "$PROFILE_GRAPHICS_PREFERENCES"
fi

export OPENBUS_VSYNC="${OPENBUS_VSYNC:-off}"
exec "$BUILD_DIR/OpenBus"
