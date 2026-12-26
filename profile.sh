#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-${ROOT_DIR}/build-linux-profile-clang}"
BUILD_JOBS="${OPENBUS_BUILD_JOBS:-8}"
CLANG_C_COMPILER="${OPENBUS_CLANG:-clang}"
CLANG_CXX_COMPILER="${OPENBUS_CLANGXX:-clang++}"
MEMORY_TRACE_FILE="${OPENBUS_MEMORY_TRACE_FILE:-${ROOT_DIR}/openbus-memory.heaptrack}"

if [[ ! "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
    printf 'OPENBUS_BUILD_JOBS must be a positive integer (got: %s).\n' \
        "$BUILD_JOBS" >&2
    exit 2
fi

memory_profiling=0
memory_only=0
heaptrack_options=()
for argument in "$@"; do
    case "$argument" in
        --memory) memory_profiling=1 ;;
        --memory-only)
            memory_profiling=1
            memory_only=1
            ;;
        --raw)
            memory_profiling=1
            heaptrack_options+=(--raw)
            ;;
        -h|--help)
            printf 'Usage: %s [--memory] [--memory-only] [--raw]\n' "${BASH_SOURCE[0]}"
            printf '  --memory       Capture memory allocations with Heaptrack.\n'
            printf '  --memory-only  Capture memory without automatic CPU trace recording.\n'
            printf '  --raw          Record raw Heaptrack data for later interpretation.\n'
            printf 'Environment: BUILD_DIR, OPENBUS_BUILD_JOBS, OPENBUS_CLANG, OPENBUS_CLANGXX,\n'
            printf '             OPENBUS_MEMORY_TRACE_FILE\n'
            exit 0
            ;;
        *)
            printf 'Unknown option: %s\n' "$argument" >&2
            exit 2
            ;;
    esac
done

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
if (( memory_profiling )) && ! command -v heaptrack >/dev/null 2>&1; then
    printf 'Heaptrack is required for memory profiling. Install heaptrack, then rerun %s.\n' \
        "${BASH_SOURCE[0]}" >&2
    exit 1
fi

cmake -S . -B "$BUILD_DIR" \
    -DCMAKE_C_COMPILER="$CLANG_C_COMPILER" \
    -DCMAKE_CXX_COMPILER="$CLANG_CXX_COMPILER" \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DOPENBUS_ENABLE_PERF_TRACE=ON
cmake --build "$BUILD_DIR" --target OpenBus --parallel "$BUILD_JOBS"

export OPENBUS_OMSI_ROOT="/home/rock/.local/share/Steam/steamapps/common/OMSI 2"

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

# Trace settings for OpenBus
export OPENBUS_TRACE="1"
export OPENBUS_TRACE_FILE="openbus_trace.json"
export OPENBUS_TRACE_MAX_EVENTS="10000000"
export OPENBUS_TRACE_MIN_US="10"
export OPENBUS_TRACE_SAMPLE_EVERY_N_FRAMES="1"

if (( memory_profiling )); then
    printf 'Heaptrack output base: %s\n' "$MEMORY_TRACE_FILE"
    exec heaptrack "${heaptrack_options[@]}" -o "$MEMORY_TRACE_FILE" "$BUILD_DIR/OpenBus"
fi

exec "$BUILD_DIR/OpenBus"
