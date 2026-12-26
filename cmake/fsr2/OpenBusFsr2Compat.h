// Force-included into the FidelityFX FSR 2 core when building with GCC or Clang.
// The upstream core targets MSVC and relies on a few Microsoft CRT helpers.
#pragma once

#include <cstddef>
#include <cstdio>
#include <cstring>
#include <cwchar>

#ifndef _MSC_VER
template <typename T, std::size_t N> constexpr std::size_t openbusFsr2CountOf(T (&)[N]) {
    return N;
}
#define _countof(array) openbusFsr2CountOf(array)

template <std::size_t N> inline int wcscpy_s(wchar_t (&destination)[N], const wchar_t* source) {
    std::wcsncpy(destination, source, N - 1);
    destination[N - 1] = L'\0';
    return 0;
}

#define sprintf_s snprintf
#endif
