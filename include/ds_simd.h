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

/* Unaligned Load */
static ds_ForceInline f32w128   F32W128Load(const f32 src[4]);
static ds_ForceInline f32w      F32WLoad(const f32 src[F32W_LANES]);
/* Unaligned Store */
static ds_ForceInline void      F32W128Store(f32 dst[4], const f32w128 src);
static ds_ForceInline void      F32WStore(f32 dst[F32W_LANES], const f32w src);
/* Set every lane to value */
static ds_ForceInline f32w128   F32W128Broadcast(const f32 value);
static ds_ForceInline f32w      F32WBroadcast(const f32 value);
/* Add */
static ds_ForceInline f32w128   F32W128Add(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WAdd(const f32w a, const f32w b);
/* Sub */
static ds_ForceInline f32w128   F32W128Sub(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WSub(const f32w a, const f32w b);
/* Mul */
static ds_ForceInline f32w128   F32W128Mul(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WMul(const f32w a, const f32w b);
/* Lane i is the C expression (a[i] < b[i]) ? a[i] : b[i], bit identically */
static ds_ForceInline f32w128   F32W128Min(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WMin(const f32w a, const f32w b);
/* Lane i is the C expression (a[i] > b[i]) ? a[i] : b[i], bit identically */
static ds_ForceInline f32w128   F32W128Max(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WMax(const f32w a, const f32w b);
/* Lane i has every bit set if a[i] <= b[i], no bit set otherwise */
static ds_ForceInline f32w128   F32W128LessEqual(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WLessEqual(const f32w a, const f32w b);
/* Bitwise and of every lane */
static ds_ForceInline f32w128   F32W128And(const f32w128 a, const f32w128 b);
static ds_ForceInline f32w      F32WAnd(const f32w a, const f32w b);
/* Bit i of the result is the sign bit of lane i, the other bits are 0 */
static ds_ForceInline u32       F32W128SignBitMask(const f32w128 a);
static ds_ForceInline u32       F32WSignBitMask(const f32w a);
/*
Return, bit identically, the C expression
    4 lanes: F32Min(F32Min(a[0], a[2]), F32Min(a[1], a[3]))
    8 lanes: the 4 lane expression of m[i] = F32Min(a[i], a[i + 4])
*/
static ds_ForceInline f32       F32W128ScalarMin(const f32w128 a);
static ds_ForceInline f32       F32WScalarMin(const f32w a);
/*
Return, bit identically, the C expression
    4 lanes: F32Max(F32Max(a[0], a[2]), F32Max(a[1], a[3]))
    8 lanes: the 4 lane expression of m[i] = F32Max(a[i], a[i + 4])
*/
static ds_ForceInline f32       F32W128ScalarMax(const f32w128 a);
static ds_ForceInline f32       F32WScalarMax(const f32w a);



#if defined(__DS_X64__)

static ds_ForceInline f32w128 F32W128Load(const f32 src[4])
{
    return _mm_loadu_ps(src);
}

static ds_ForceInline void F32W128Store(f32 dst[4], const f32w128 src)
{
    _mm_storeu_ps(dst, src);
}

static ds_ForceInline f32w128 F32W128Broadcast(const f32 value)
{
    return _mm_set1_ps(value);
}

static ds_ForceInline f32w128 F32W128Add(const f32w128 a, const f32w128 b)
{
    return _mm_add_ps(a, b);
}

static ds_ForceInline f32w128 F32W128Sub(const f32w128 a, const f32w128 b)
{
    return _mm_sub_ps(a, b);
}

static ds_ForceInline f32w128 F32W128Mul(const f32w128 a, const f32w128 b)
{
    return _mm_mul_ps(a, b);
}

static ds_ForceInline f32w128 F32W128Min(const f32w128 a, const f32w128 b)
{
    return _mm_min_ps(a, b);
}

static ds_ForceInline f32w128 F32W128Max(const f32w128 a, const f32w128 b)
{
    return _mm_max_ps(a, b);
}

static ds_ForceInline f32w128 F32W128LessEqual(const f32w128 a, const f32w128 b)
{
    return _mm_cmple_ps(a, b);
}

static ds_ForceInline f32w128 F32W128And(const f32w128 a, const f32w128 b)
{
    return _mm_and_ps(a, b);
}

static ds_ForceInline u32 F32W128SignBitMask(const f32w128 a)
{
    return (u32) _mm_movemask_ps(a);
}

static ds_ForceInline f32 F32W128ScalarMin(const f32w128 a)
{
    /*
    pair = min [ 0 1 2 3 ]
               [ 2 3 2 3 ]
    */
    const f32w128 pair = _mm_min_ps(a, _mm_movehl_ps(a, a));

    /*
    lane 0 = min [ pair0 ]
                 [ pair1 ]
    */
    return _mm_cvtss_f32(_mm_min_ps(pair, _mm_shuffle_ps(pair, pair, 1)));
}

static ds_ForceInline f32 F32W128ScalarMax(const f32w128 a)
{
    const f32w128 pair = _mm_max_ps(a, _mm_movehl_ps(a, a));
    return _mm_cvtss_f32(_mm_max_ps(pair, _mm_shuffle_ps(pair, pair, 1)));
}

#else
    #error "ds_simd.h: the F32W128 functions have no bodies on this CPU architecture"
#endif

#if defined(__DS_X64__) && defined(DS_AVX)

static ds_ForceInline f32w F32WLoad(const f32 src[F32W_LANES])
{
    return _mm256_loadu_ps(src);
}

static ds_ForceInline void F32WStore(f32 dst[F32W_LANES], const f32w src)
{
    _mm256_storeu_ps(dst, src);
}

static ds_ForceInline f32w F32WBroadcast(const f32 value)
{
    return _mm256_set1_ps(value);
}

static ds_ForceInline f32w F32WAdd(const f32w a, const f32w b)
{
    return _mm256_add_ps(a, b);
}

static ds_ForceInline f32w F32WSub(const f32w a, const f32w b)
{
    return _mm256_sub_ps(a, b);
}

static ds_ForceInline f32w F32WMul(const f32w a, const f32w b)
{
    return _mm256_mul_ps(a, b);
}

static ds_ForceInline f32w F32WMin(const f32w a, const f32w b)
{
    return _mm256_min_ps(a, b);
}

static ds_ForceInline f32w F32WMax(const f32w a, const f32w b)
{
    return _mm256_max_ps(a, b);
}

static ds_ForceInline f32w F32WLessEqual(const f32w a, const f32w b)
{
    return _mm256_cmp_ps(a, b, _CMP_LE_OS);
}

static ds_ForceInline f32w F32WAnd(const f32w a, const f32w b)
{
    return _mm256_and_ps(a, b);
}

static ds_ForceInline u32 F32WSignBitMask(const f32w a)
{
    return (u32) _mm256_movemask_ps(a);
}

static ds_ForceInline f32 F32WScalarMin(const f32w a)
{
    /* lanes [ 0 1 2 3 ] against [ 4 5 6 7 ] */
    return F32W128ScalarMin(_mm_min_ps(_mm256_castps256_ps128(a), _mm256_extractf128_ps(a, 1)));
}

static ds_ForceInline f32 F32WScalarMax(const f32w a)
{
    return F32W128ScalarMax(_mm_max_ps(_mm256_castps256_ps128(a), _mm256_extractf128_ps(a, 1)));
}

#elif defined(__DS_X64__)

static ds_ForceInline f32w F32WLoad(const f32 src[F32W_LANES])
{
    return _mm_loadu_ps(src);
}

static ds_ForceInline void F32WStore(f32 dst[F32W_LANES], const f32w src)
{
    _mm_storeu_ps(dst, src);
}

static ds_ForceInline f32w F32WBroadcast(const f32 value)
{
    return _mm_set1_ps(value);
}

static ds_ForceInline f32w F32WAdd(const f32w a, const f32w b)
{
    return _mm_add_ps(a, b);
}

static ds_ForceInline f32w F32WSub(const f32w a, const f32w b)
{
    return _mm_sub_ps(a, b);
}

static ds_ForceInline f32w F32WMul(const f32w a, const f32w b)
{
    return _mm_mul_ps(a, b);
}

static ds_ForceInline f32w F32WMin(const f32w a, const f32w b)
{
    return _mm_min_ps(a, b);
}

static ds_ForceInline f32w F32WMax(const f32w a, const f32w b)
{
    return _mm_max_ps(a, b);
}

static ds_ForceInline f32w F32WLessEqual(const f32w a, const f32w b)
{
    return _mm_cmple_ps(a, b);
}

static ds_ForceInline f32w F32WAnd(const f32w a, const f32w b)
{
    return _mm_and_ps(a, b);
}

static ds_ForceInline u32 F32WSignBitMask(const f32w a)
{
    return (u32) _mm_movemask_ps(a);
}

static ds_ForceInline f32 F32WScalarMin(const f32w a)
{
    return F32W128ScalarMin(a);
}

static ds_ForceInline f32 F32WScalarMax(const f32w a)
{
    return F32W128ScalarMax(a);
}

#else
    #error "ds_simd.h: the F32W functions have no bodies on this CPU architecture"
#endif

#ifdef __cplusplus
}
#endif

#endif
