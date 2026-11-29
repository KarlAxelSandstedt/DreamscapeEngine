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
#include "ds_types.h"

#if defined(__DS_X64__)

    typedef __m128 f32w128;

    #if defined(DS_AVX)
        #if !defined(__AVX__)
            #error "ds_simd.h: DS_AVX without the compiler targeting AVX; the CMake option DS_AVX sets both"
        #endif

        typedef __m256 f32w;
        #define F32W_LANES 8
    #else
        typedef __m128 f32w;
        #define F32W_LANES 4
    #endif

#else
    #error "ds_simd.h: f32w128 and f32w have no types on this CPU architecture"
#endif

static ds_ForceInline f32w128 F32W128Load(const f32 src[4]);
static ds_ForceInline f32w F32WLoad(const f32 src[F32W_LANES]);

static ds_ForceInline f32w128 F32W128Load(const f32 src[4])
{
#if defined(__DS_X64__)
    return _mm_loadu_ps(src);
#else
    #error "F32W128Load: no body for this CPU architecture"
#endif
}

static ds_ForceInline f32w F32WLoad(const f32 src[F32W_LANES])
{
#if defined(__DS_X64__) && defined(DS_AVX)
    return _mm256_loadu_ps(src);
#elif defined(__DS_X64__)
    return _mm_loadu_ps(src);
#else
    #error "F32WLoad: no body for this CPU architecture"
#endif
}

#ifdef __cplusplus
}
#endif

#endif
