/*
==========================================================================
    Copyright (C) 2025, 2026 Axel Sandstedt

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
==========================================================================
*/

#ifndef __DS_SIMD_H__
#define __DS_SIMD_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ds_define.h"

#if defined(__DS_X64__)

    typedef __m128 f32W128;

    #if defined(DS_AVX)
        #if !defined(__AVX__)
            #error "ds_simd.h: DS_AVX without the compiler targeting AVX; the CMake option DS_AVX sets both"
        #endif

        typedef __m256 f32W;
        #define F32W_LANES 8
    #else
        typedef __m128 f32W;
        #define F32W_LANES 4
    #endif

#else
    #error "ds_simd.h: f32W128 and f32W have no types on this CPU architecture"
#endif

#ifdef __cplusplus
}
#endif

#endif
