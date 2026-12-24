#pragma once

#include <cfenv>

#if defined(_WIN32) && defined(_MSC_VER)
#include <float.h>
#endif

#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__SSE__) || defined(_M_X64))
#include <xmmintrin.h>
#define OPENBUS_VEHICLE_O3D_HAS_MXCSR 1
#endif

namespace openbus::rendering::detail {

inline bool supportsVehicleO3DCacheFloatingPointMode() {
#if defined(__FAST_MATH__) || defined(_M_FP_FAST) || !defined(OPENBUS_VEHICLE_O3D_HAS_MXCSR)
    return false;
#else
    if (std::fegetround() != FE_TONEAREST || (_mm_getcsr() & 0xffc0U) != 0x1f80U) {
        return false;
    }
#if defined(_WIN32) && defined(_MSC_VER)
    unsigned int control = 0;
    return _controlfp_s(&control, 0, 0) == 0 && (control & _MCW_EM) == _MCW_EM;
#elif defined(__GLIBC__) && defined(__USE_GNU)
    return ::fegetexcept() == 0;
#else
    return false;
#endif
#endif
}

} // namespace openbus::rendering::detail

#ifdef OPENBUS_VEHICLE_O3D_HAS_MXCSR
#undef OPENBUS_VEHICLE_O3D_HAS_MXCSR
#endif
