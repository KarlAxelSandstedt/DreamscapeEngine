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

#include <float.h>

#include "ds_test.h"
#include "ticket_factory.h"
#include "ds_graphics.h"
#include "ds_renderer.h"
#include "ds_platform.h"

static u32 BitTestClz64(const u64 x)
{
    u32 n = 0;
    for (u64 bit = (u64) 1 << 63; bit && !(x & bit); bit >>= 1) { n += 1; }
    return n;
}

static u32 BitTestCtz64(const u64 x)
{
    u32 n = 0;
    for (u64 bit = 1; bit && !(x & bit); bit <<= 1) { n += 1; }
    return n;
}

static u32 BitTestOnes64(const u64 x)
{
    u32 n = 0;
    for (u64 bit = 1; bit; bit <<= 1) { n += !!(x & bit); }
    return n;
}

/* Clz/Ctz/C/Cz (32 and 64 bit) against bit loops: single bits, edges, random values of every bit length. */
static struct test_Output BitCountTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    /* 64 values of every bit length: the top bit, random lower bits, and a random number of low zero bits */
    for (u32 i = 0; i < 64*64; ++i)
    {
        const u32 length = i / 64 + 1;
        const u64 top = (u64) 1 << (length - 1);
        const u64 low = RngU64() & (top - 1);
        const u64 low_zeros = RngU64Range(0, length - 1);
        const u64 x = top | ((low >> low_zeros) << low_zeros);
        TEST_EQUAL(BitTestClz64(x), Clz64(x));
        TEST_EQUAL(BitTestCtz64(x), Ctz64(x));
        TEST_EQUAL(BitTestOnes64(x), C64(x));
        TEST_EQUAL(64 - BitTestOnes64(x), Cz64(x));

        if (length <= 32)
        {
            const u32 x32 = (u32) x;
            TEST_EQUAL(BitTestClz64(x32) - 32, Clz32(x32));
            TEST_EQUAL(BitTestCtz64(x32), Ctz32(x32));
            TEST_EQUAL(BitTestOnes64(x32), C32(x32));
            TEST_EQUAL(32 - BitTestOnes64(x32), Cz32(x32));
        }
    }

    TEST_EQUAL(0, Clz64(U64_MAX));
    TEST_EQUAL(63, Clz64(1));
    TEST_EQUAL(63, Ctz64((u64) 1 << 63));
    TEST_EQUAL(0, Clz32(U32_MAX));
    TEST_EQUAL(31, Clz32(1));
    TEST_EQUAL(31, Ctz32(0x80000000u));
    TEST_EQUAL(32, C32(U32_MAX));
    TEST_EQUAL(0, Cz32(U32_MAX));
    TEST_EQUAL(64, Cz64(0));

	return output;
}

/* U64AddReturnOverflow / U64MulReturnOverflow: nonzero exactly on overflow; the low bits are the wrapped result. */
static struct test_Output OverflowTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    u64 dst;
    TEST_FALSE(U64AddReturnOverflow(&dst, 2, 3));
    TEST_EQUAL(5, dst);
    TEST_TRUE(U64AddReturnOverflow(&dst, U64_MAX, 1));
    TEST_EQUAL(0, dst);
    TEST_FALSE(U64AddReturnOverflow(&dst, U64_MAX - 7, 7));
    TEST_EQUAL(U64_MAX, dst);

    TEST_FALSE(U64MulReturnOverflow(&dst, 3, 5));
    TEST_EQUAL(15, dst);
    TEST_TRUE(U64MulReturnOverflow(&dst, (u64) 1 << 32, (u64) 1 << 32));
    TEST_EQUAL(0, dst);
    TEST_FALSE(U64MulReturnOverflow(&dst, U64_MAX, 1));
    TEST_EQUAL(U64_MAX, dst);
    TEST_FALSE(U64MulReturnOverflow(&dst, 0, U64_MAX));
    TEST_EQUAL(0, dst);

    for (u32 i = 0; i < 1000; ++i)
    {
        /* one draw per statement: the operands' order is the compiler's (springclean #200) */
        const u64 a_bits = RngU64();
        const u64 a = a_bits >> RngU64Range(0, 63);
        const u64 b_bits = RngU64();
        const u64 b = b_bits >> RngU64Range(0, 63);
        TEST_EQUAL((a + b < a), !!U64AddReturnOverflow(&dst, a, b));
        TEST_EQUAL(a + b, dst);
        const u32 overflow = (a != 0 && b > U64_MAX / a);
        TEST_EQUAL(overflow, (u32) !!U64MulReturnOverflow(&dst, a, b));
        TEST_EQUAL(a * b, dst);
    }

	return output;
}

/*
 * Single thread: return values of every atomic family (old value for FetchX, new value for XFetch,
 * success + updated comparand for CompareExchange), values above 2^31 / 2^63 included (MSVC returns signed).
 */
static struct test_Output AtomicSingleThreadTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    u32 a32 = 0x80000005u;
    TEST_EQUAL(0x80000005u, (u32) AtomicFetchAddRlx32(&a32, 3));
    TEST_EQUAL(0x80000008u, a32);
    TEST_EQUAL(0x80000008u, (u32) AtomicFetchSubRel32(&a32, 8));
    TEST_EQUAL(0x80000000u, a32);
    TEST_EQUAL(0x80000010u, (u32) AtomicAddFetchAcqRel32(&a32, 16));
    TEST_EQUAL(0x8000000fu, (u32) AtomicSubFetchSeqCst32(&a32, 1));
    TEST_EQUAL(0x8000000fu, (u32) AtomicLoadAcq32(&a32));
    AtomicStoreRel32(&a32, U32_MAX);
    TEST_EQUAL(U32_MAX, (u32) AtomicLoadRlx32(&a32));
    TEST_EQUAL(0, (u32) AtomicAddFetchRlx32(&a32, 1));

    /* results are u32/u64 on every compiler: no sign extension of values >= 2^31 into 64 bits */
    a32 = 0x80000001u;
    const u64 widened_load = AtomicLoadAcq32(&a32);
    const u64 widened_fetch = AtomicFetchAddRlx32(&a32, 1);
    const u64 widened_add_fetch = AtomicAddFetchRlx32(&a32, 1);
    TEST_EQUAL(0x80000001ull, widened_load);
    TEST_EQUAL(0x80000001ull, widened_fetch);
    TEST_EQUAL(0x80000003ull, widened_add_fetch);
    TEST_EQUAL(0x80000003ull / 512, AtomicLoadRlx32(&a32) / 512);

    /* subtrahends >= 2^31 / 2^63 (MSVC negated them as signed: -(long) 0x80000000 overflows) */
    TEST_EQUAL(0x80000003u, (u32) AtomicFetchSubRlx32(&a32, 0x80000000u));
    TEST_EQUAL(3, a32);
    TEST_EQUAL(4, (u32) AtomicSubFetchRlx32(&a32, U32_MAX));
    TEST_EQUAL(0x80000004u, (u32) AtomicSubFetchAcq32(&a32, 0x80000000u));
    u64 sub64 = 5;
    TEST_EQUAL(5, (u64) AtomicFetchSubRlx64(&sub64, 0x8000000000000000ull));
    TEST_EQUAL(0x8000000000000005ull, sub64);
    TEST_EQUAL(0x8000000000000006ull, (u64) AtomicSubFetchRel64(&sub64, U64_MAX));
    TEST_EQUAL(6, (u64) AtomicSubFetchSeqCst64(&sub64, 0x8000000000000000ull));
    AtomicStoreRlx32(&a32, 0);

    u32 cmp32 = 1;
    TEST_FALSE(AtomicCompareExchangeAcqRlx32(&a32, &cmp32, 7));
    TEST_EQUAL(0, cmp32);
    TEST_EQUAL(0, a32);
    TEST_TRUE(AtomicCompareExchangeAcqRlx32(&a32, &cmp32, 0xfffffff0u));
    TEST_EQUAL(0xfffffff0u, a32);

    u64 a64 = 0x8000000000000005ull;
    TEST_EQUAL(0x8000000000000005ull, (u64) AtomicFetchAddRlx64(&a64, 3));
    TEST_EQUAL(0x8000000000000008ull, a64);
    TEST_EQUAL(0x8000000000000008ull, (u64) AtomicFetchSubAcq64(&a64, 0x100000000ull));
    TEST_EQUAL(0x7fffffff00000008ull, a64);
    TEST_EQUAL(0x8000000000000008ull, (u64) AtomicAddFetchRel64(&a64, 0x100000000ull));
    TEST_EQUAL(0x8000000000000007ull, (u64) AtomicSubFetchRlx64(&a64, 1));
    AtomicStoreSeqCst64(&a64, U64_MAX);
    TEST_EQUAL(U64_MAX, (u64) AtomicLoadSeqCst64(&a64));

    u64 cmp64 = 0;
    TEST_FALSE(AtomicCompareExchangeRelRlx64(&a64, &cmp64, 1));
    TEST_EQUAL(U64_MAX, cmp64);
    TEST_TRUE(AtomicCompareExchangeAcqRelAcq64(&a64, &cmp64, 0x123456789abcdef0ull));
    TEST_EQUAL(0x123456789abcdef0ull, (u64) AtomicLoadAcq64(&a64));

    u64 to_addr = 0;
    AtomicLoadToAddrAcq64(&a64, &to_addr);
    TEST_EQUAL(0x123456789abcdef0ull, to_addr);
    u64 from_addr = 42;
    AtomicStoreFromAddrRel64(&a64, &from_addr);
    TEST_EQUAL(42, a64);

	return output;
}

/* Tickets are handed out in order up to max_tickets; returning tickets frees as many; a closed factory says so. */
static struct test_Output TicketFactoryTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct ticketFactory tf;
    TicketFactoryInit(&tf, 4);

    u32 ticket;
    for (u32 i = 0; i < 4; ++i)
    {
        TEST_EQUAL(1, TicketFactoryTryGetTicket(&ticket, &tf));
        TEST_EQUAL(i, ticket);
    }
    TEST_EQUAL(0, TicketFactoryTryGetTicket(&ticket, &tf));

    TicketFactoryReturnTickets(&tf, 3);
    for (u32 i = 4; i < 7; ++i)
    {
        TEST_EQUAL(i, TicketFactoryGetTicket(&tf));
    }
    TEST_EQUAL(0, TicketFactoryTryGetTicket(&ticket, &tf));

    TicketFactoryReturnTickets(&tf, 4);
    TEST_EQUAL(7, TicketFactoryGetTicket(&tf));

    AtomicStoreRel32(&tf.a_open, 0);
    TEST_EQUAL(TICKET_FACTORY_CLOSED, TicketFactoryTryGetTicket(&ticket, &tf));
    /* closed: GetTicket ends its wait and says so (it returned an unwritten ticket) */
    TEST_EQUAL(TICKET_FACTORY_CLOSED, TicketFactoryGetTicket(&tf));

    TicketFactoryDestroy(&tf);

	return output;
}

/*
 * Counting past 2^16 (Windows used to cap its semaphores at 65535: the 65536th post was fatal there), Wait on a
 * positive count, TryWait on zero; Init with a large value.
 */
static struct test_Output SemaphoreTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    semaphore sem;
    SemaphoreInit(&sem, 0);
    TEST_EQUAL(0, SemaphoreTryWait(&sem));
    const u32 count = 70000;
    for (u32 i = 0; i < count; ++i)
    {
        SemaphorePost(&sem);
    }
    SemaphoreWait(&sem);
    u32 taken = 1;
    while (SemaphoreTryWait(&sem))
    {
        taken += 1;
    }
    TEST_EQUAL(count, taken);
    SemaphoreDestroy(&sem);

    SemaphoreInit(&sem, count);
    TEST_EQUAL(1, SemaphoreTryWait(&sem));
    SemaphoreDestroy(&sem);

	return output;
}

/* constant expressions: usable in static initializers */
static const i64 g_limits_min[4] = { I8_MIN, I16_MIN, I32_MIN, I64_MIN };

/*
 * ds_types.h limits against stdint.h (springclean 19: I8/I16/I32_MIN were positive), their types, and the
 * layout the math unions promise (members alias buf, matrices column-major, no padding).
 */
/* Min, Max and Clamp of every integer width: both orders, equal values, the limits, and Clamp at and past its bounds. */
static struct test_Output IntegerMinMaxClampTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_EQUAL(3u, U32Min(3, 5));           TEST_EQUAL(3u, U32Min(5, 3));           TEST_EQUAL(7u, U32Min(7, 7));
    TEST_EQUAL(5u, U32Max(3, 5));           TEST_EQUAL(5u, U32Max(5, 3));           TEST_EQUAL(0u, U32Max(0, 0));
    TEST_EQUAL(0u, U32Min(0, U32_MAX));     TEST_EQUAL(U32_MAX, U32Max(0, U32_MAX));
    TEST_EQUAL(2u, U32Clamp(1, 2, 8));      TEST_EQUAL(2u, U32Clamp(2, 2, 8));      TEST_EQUAL(5u, U32Clamp(5, 2, 8));
    TEST_EQUAL(8u, U32Clamp(8, 2, 8));      TEST_EQUAL(8u, U32Clamp(U32_MAX, 2, 8));

    TEST_EQUAL(3ull, U64Min(3, 5));         TEST_EQUAL(3ull, U64Min(5, 3));         TEST_EQUAL(7ull, U64Min(7, 7));
    TEST_EQUAL(5ull, U64Max(3, 5));         TEST_EQUAL(5ull, U64Max(5, 3));
    TEST_EQUAL(0ull, U64Min(0, U64_MAX));   TEST_EQUAL(U64_MAX, U64Max(0, U64_MAX));
    TEST_EQUAL(2ull, U64Clamp(1, 2, 8));    TEST_EQUAL(2ull, U64Clamp(2, 2, 8));    TEST_EQUAL(5ull, U64Clamp(5, 2, 8));
    TEST_EQUAL(8ull, U64Clamp(8, 2, 8));    TEST_EQUAL(8ull, U64Clamp(U64_MAX, 2, 8));

    TEST_EQUAL(-5, I32Min(-5, 3));          TEST_EQUAL(-5, I32Min(3, -5));          TEST_EQUAL(-7, I32Min(-7, -7));
    TEST_EQUAL(3, I32Max(-5, 3));           TEST_EQUAL(3, I32Max(3, -5));
    TEST_EQUAL(I32_MIN, I32Min(I32_MIN, I32_MAX)); TEST_EQUAL(I32_MAX, I32Max(I32_MIN, I32_MAX));
    TEST_EQUAL(-2, I32Clamp(-9, -2, 4));    TEST_EQUAL(-2, I32Clamp(-2, -2, 4));    TEST_EQUAL(0, I32Clamp(0, -2, 4));
    TEST_EQUAL(4, I32Clamp(4, -2, 4));      TEST_EQUAL(4, I32Clamp(I32_MAX, -2, 4)); TEST_EQUAL(-2, I32Clamp(I32_MIN, -2, 4));

    TEST_EQUAL(-5ll, I64Min(-5, 3));        TEST_EQUAL(-5ll, I64Min(3, -5));        TEST_EQUAL(-7ll, I64Min(-7, -7));
    TEST_EQUAL(3ll, I64Max(-5, 3));         TEST_EQUAL(3ll, I64Max(3, -5));
    TEST_EQUAL(I64_MIN, I64Min(I64_MIN, I64_MAX)); TEST_EQUAL(I64_MAX, I64Max(I64_MIN, I64_MAX));
    TEST_EQUAL(-2ll, I64Clamp(-9, -2, 4));  TEST_EQUAL(-2ll, I64Clamp(-2, -2, 4));  TEST_EQUAL(0ll, I64Clamp(0, -2, 4));
    TEST_EQUAL(4ll, I64Clamp(4, -2, 4));    TEST_EQUAL(4ll, I64Clamp(I64_MAX, -2, 4)); TEST_EQUAL(-2ll, I64Clamp(I64_MIN, -2, 4));

	return output;
}

static struct test_Output TypesTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(I8_MIN == INT8_MIN && I16_MIN == INT16_MIN && I32_MIN == INT32_MIN && I64_MIN == INT64_MIN);
    TEST_TRUE(I8_MAX == INT8_MAX && I16_MAX == INT16_MAX && I32_MAX == INT32_MAX && I64_MAX == INT64_MAX);
    TEST_TRUE(U8_MAX == UINT8_MAX && U16_MAX == UINT16_MAX && U32_MAX == UINT32_MAX && U64_MAX == UINT64_MAX);
    TEST_TRUE(sizeof(I8_MIN) == 1 && sizeof(I16_MIN) == 2 && sizeof(I32_MIN) == 4 && sizeof(I64_MIN) == 8);
    TEST_TRUE(g_limits_min[0] == -128 && g_limits_min[1] == -32768 && g_limits_min[2] == -2147483647 - 1);
    TEST_TRUE(g_limits_min[3] == INT64_MIN);

    TEST_TRUE(sizeof(v2) == 8 && sizeof(v3) == 12 && sizeof(v4) == 16 && sizeof(q) == 16 && sizeof(v3f64) == 24);
    TEST_TRUE(sizeof(m2) == 16 && sizeof(m3) == 36 && sizeof(m4) == 64);
    const v3 v = V3(1.0f, 2.0f, 3.0f);
    TEST_TRUE(v.buf[0] == 1.0f && v.buf[1] == 2.0f && v.buf[2] == 3.0f);
    const m3 m = M3(1.0f, 2.0f, 3.0f,
                    4.0f, 5.0f, 6.0f,
                    7.0f, 8.0f, 9.0f);
    TEST_TRUE(m.a21 == 2.0f && m.a12 == 4.0f && m.col[2].z == 9.0f && m.buf[1*3 + 0] == m.a12);

	return output;
}

static f32 FloatTestBits(const u32 bits)
{
    const union ieee32 val = { .bits = bits };
    return val.f;
}

static u32 FloatTestBitsOf(const f32 f)
{
    const union ieee32 val = { .f = f };
    return val.bits;
}

static f64 FloatTestF64(const u64 bits)
{
    f64 x;
    memcpy(&x, &bits, sizeof(x));
    return x;
}

/* the next f32 above f by stepping its bits (f neither NaN nor +inf); independent of nextafterf */
static f32 FloatTestNextUp(const f32 f)
{
    const u32 bits = FloatTestBitsOf(f);
    if ((bits & ~F32_SIGN_MASK) == 0) { return FloatTestBits(1); }
    return FloatTestBits((bits & F32_SIGN_MASK) ? bits - 1 : bits + 1);
}

static f32 FloatTestNextDown(const f32 f)
{
    return -FloatTestNextUp(-f);
}

/* x not NaN: F64DemoteDownwards(x) is the largest f32 <= x, F64DemoteUpwards(x) the smallest f32 >= x */
static u32 FloatTestDemoteCheck(const f64 x)
{
    const f32 d = F64DemoteDownwards(x);
    const f32 u = F64DemoteUpwards(x);
    return (f64) d <= x && x < (f64) FloatTestNextUp(d)
        && (f64) FloatTestNextDown(u) < x && x <= (f64) u;
}

/*
 * ds_float.h: the constants against float.h; bit access and classification of every exponent (zero, low,
 * full and random significands, both signs) against comparisons; min, max, clamp and round, NaN included;
 * F64DemoteDownwards/Upwards on edges, random doubles over and beyond the f32 range, f32 values and the
 * midpoints between neighbouring f32 values (ties for the cast).
 */
static struct test_Output FloatTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    /* FLT_TRUE_MIN without C11's float.h: 2^-126 * 2^-23, exact */
    const f32 true_min = FLT_MIN * FLT_EPSILON;
    TEST_TRUE(F32_MAX_POSITIVE_NORMAL == FLT_MAX && F32_MIN_NEGATIVE_NORMAL == -FLT_MAX);
    TEST_TRUE(F32_MIN_POSITIVE_NORMAL == FLT_MIN && F32_MAX_NEGATIVE_NORMAL == -FLT_MIN);
    TEST_TRUE(F32_MIN_POSITIVE_SUBNORMAL == true_min && F32_MAX_NEGATIVE_SUBNORMAL == -true_min);
    TEST_TRUE(F32_MAX_POSITIVE_SUBNORMAL == FLT_MIN - true_min && F32_MIN_NEGATIVE_SUBNORMAL == -(FLT_MIN - true_min));
    TEST_TRUE(F32_EPSILON == FLT_EPSILON);
    TEST_TRUE(F32_SIGNIFICAND_LENGTH + 1 == FLT_MANT_DIG);
    TEST_TRUE(F32_BIAS == FLT_MAX_EXP - 1 && F32_MAX_EXPONENT == FLT_MAX_EXP - 1 && F32_MIN_EXPONENT == FLT_MIN_EXP - 1);
    TEST_TRUE(F32_PI == (f32) 3.14159265358979323846 && F32_PI2 == 2.0f * F32_PI);
    TEST_TRUE(F32_INFINITY > FLT_MAX && F32Inf(1) < -FLT_MAX);
    TEST_EQUAL(0, FloatTestBitsOf(F32Zero(0)));
    TEST_EQUAL(F32_SIGN_MASK, FloatTestBitsOf(F32Zero(1)));
    TEST_TRUE(F32TestNan(F32Nan()));

    struct rng rng;
    RngLocalInit(&rng, env->seed);

    for (u32 sign = 0; sign <= 1; ++sign)
    {
        for (u32 exponent = 0; exponent <= 255; ++exponent)
        {
            for (u32 k = 0; k < 4; ++k)
            {
                const u32 significand = (k == 0) ? 0
                    : (k == 1) ? 1
                    : (k == 2) ? F32_SIGNIFICAND_MASK
                    : (u32) RngLocalU64Range(&rng, 1, F32_SIGNIFICAND_MASK);
                const u32 bits = (sign << 31) | (exponent << 23) | significand;
                const f32 f = FloatTestBits(bits);

                const u32 nan = (f != f);
                const u32 inf = !nan && (f > FLT_MAX || f < -FLT_MAX);
                const u32 zero = (f == 0.0f);
                const u32 subnormal = !zero && -FLT_MIN < f && f < FLT_MIN;
                const u32 normal = !nan && !inf && !zero && !subnormal;
                const enum ieee_type type = nan ? IEEE_NAN
                    : inf ? IEEE_INF
                    : zero ? IEEE_ZERO
                    : subnormal ? IEEE_SUBNORMAL
                    : IEEE_NORMAL;

                TEST_EQUAL(bits, FloatTestBitsOf(F32Construct(sign, exponent, significand)));
                TEST_EQUAL(sign, F32SignBit(f));
                TEST_EQUAL(exponent, F32ExponentBits(f));
                TEST_EQUAL(significand, F32MantissaBits(f));
                TEST_EQUAL(nan, F32TestNan(f));
                TEST_EQUAL((u32) (!nan && !inf), F32FiniteCheck(f));
                TEST_EQUAL((u32) (inf && !sign), F32TestPositiveInf(f));
                TEST_EQUAL((u32) (inf && sign), F32TestNegativeInf(f));
                TEST_EQUAL((u32) (zero && !sign), F32TestPositiveZero(f));
                TEST_EQUAL((u32) (zero && sign), F32TestNegativeZero(f));
                TEST_EQUAL(normal, F32TestNormal(f));
                TEST_EQUAL(subnormal, F32TestSubnormal(f));
                TEST_EQUAL(type, F32Classify(f));
                TEST_EQUAL(bits & ~F32_SIGN_MASK, FloatTestBitsOf(F32Abs(f)));
                TEST_TRUE(F32Sign(f) == (sign ? -1.0f : 1.0f));
            }
        }
    }

    const f32 nan = F32Nan();
    TEST_TRUE(F32Max(1.0f, 2.0f) == 2.0f && F32Max(2.0f, 1.0f) == 2.0f);
    TEST_TRUE(F32Min(1.0f, 2.0f) == 1.0f && F32Min(2.0f, 1.0f) == 1.0f);
    TEST_TRUE(F32Clamp(-1.0f, 0.0f, 1.0f) == 0.0f && F32Clamp(2.0f, 0.0f, 1.0f) == 1.0f && F32Clamp(0.25f, 0.0f, 1.0f) == 0.25f);
    /* a NaN first argument gives the second, a NaN second argument is returned; Clamp gives min for NaN */
    TEST_TRUE(F32Max(nan, 1.0f) == 1.0f && F32TestNan(F32Max(1.0f, nan)));
    TEST_TRUE(F32Min(nan, 1.0f) == 1.0f && F32TestNan(F32Min(1.0f, nan)));
    TEST_TRUE(F32Clamp(nan, 0.0f, 1.0f) == 0.0f && F32Clamp(nan, -1.0f, 1.0f) == -1.0f);
    /* ties to even */
    TEST_TRUE(F32Round(0.5f) == 0.0f && F32Round(1.5f) == 2.0f && F32Round(2.5f) == 2.0f && F32Round(-2.5f) == -2.0f);
    TEST_EQUAL(F32_SIGN_MASK, FloatTestBitsOf(F32Round(-0.5f)));

    /* edges: zeros, below the subnormals, the subnormal/normal border, around FLT_MAX and its rounding to inf */
    const f64 edge[] =
    {
        0.0, -0.0, 0x1p-150, -0x1p-150, 0x1.8p-150, 0x1p-200, -0x1p-200, 0x1p-1074,
        (f64) FLT_MIN, (f64) FLT_MIN - 0x1p-151, (f64) FLT_MIN + 0x1p-151, (f64) true_min,
        (f64) FLT_MAX, (f64) FLT_MAX + 0x1p103, -((f64) FLT_MAX + 0x1p103), (f64) FLT_MAX + 0x1p102,
        0x1p128, -0x1p128, 1e300, -1e300, 1.0, -1.0, 0.1, -0.1, 1.0 + 0x1p-24, 1.0 - 0x1p-25,
    };
    for (u32 i = 0; i < sizeof(edge) / sizeof(edge[0]); ++i)
    {
        TEST_TRUE(FloatTestDemoteCheck(edge[i]));
    }
    TEST_EQUAL(F32_SIGN_MASK, FloatTestBitsOf(F64DemoteDownwards(-0.0)));
    TEST_EQUAL(F32_SIGN_MASK, FloatTestBitsOf(F64DemoteUpwards(-0.0)));
    TEST_EQUAL(F32_SIGN_MASK, FloatTestBitsOf(F64DemoteUpwards(-0x1p-200)));
    TEST_TRUE(F32TestPositiveInf(F64DemoteDownwards((f64) F32_INFINITY)) && F32TestPositiveInf(F64DemoteUpwards((f64) F32_INFINITY)));
    TEST_TRUE(F32TestNegativeInf(F64DemoteDownwards((f64) F32Inf(1))) && F32TestNegativeInf(F64DemoteUpwards((f64) F32Inf(1))));
    TEST_TRUE(F32TestNan(F64DemoteDownwards((f64) nan)) && F32TestNan(F64DemoteUpwards((f64) nan)));

    for (u32 i = 0; i < 100000; ++i)
    {
        /* |x| in [2^-160, 2^140): below the f32 subnormals, the f32 range and beyond FLT_MAX */
        const u64 x_sign = RngLocalU64(&rng) & ((u64) 1 << 63);
        const u64 x_exponent = RngLocalU64Range(&rng, 1023 - 160, 1023 + 139);
        const u64 x_significand = RngLocalU64(&rng) >> 12;
        TEST_TRUE(FloatTestDemoteCheck(FloatTestF64(x_sign | (x_exponent << 52) | x_significand)));

        /* a nonzero finite f32 f below FLT_MAX in magnitude: f is exact, the midpoint above it a tie */
        const u32 f_sign = (u32) RngLocalU64Range(&rng, 0, 1) << 31;
        const u32 f_magnitude = (u32) RngLocalU64Range(&rng, 1, 0x7f7ffffe);
        const f32 f = FloatTestBits(f_sign | f_magnitude);
        const f32 f_up = FloatTestNextUp(f);
        const f64 midpoint = ((f64) f + (f64) f_up) / 2.0;
        TEST_EQUAL(FloatTestBitsOf(f), FloatTestBitsOf(F64DemoteDownwards((f64) f)));
        TEST_EQUAL(FloatTestBitsOf(f), FloatTestBitsOf(F64DemoteUpwards((f64) f)));
        TEST_EQUAL(FloatTestBitsOf(f), FloatTestBitsOf(F64DemoteDownwards(midpoint)));
        TEST_EQUAL(FloatTestBitsOf(f_up), FloatTestBitsOf(F64DemoteUpwards(midpoint)));
    }

	return output;
}

/* 1 if out[i] has expected[i]'s bits for every i < count (count <= 8), NaNs included */
static u32 SimdTestSameBits(const f32 *out, const f32 *expected, const u32 count)
{
    u32 out_bits[8];
    u32 expected_bits[8];
    memcpy(out_bits, out, count*sizeof(f32));
    memcpy(expected_bits, expected, count*sizeof(f32));
    for (u32 i = 0; i < count; ++i)
    {
        if (out_bits[i] != expected_bits[i])
        {
            return 0;
        }
    }

    return 1;
}

/* 1 if out[i] has expected[i]'s bits for every i < count (count <= 8); where expected[i] is a NaN, any NaN will do */
static u32 SimdTestSame(const f32 *out, const f32 *expected, const u32 count)
{
    u32 out_bits[8];
    u32 expected_bits[8];
    memcpy(out_bits, out, count*sizeof(f32));
    memcpy(expected_bits, expected, count*sizeof(f32));
    for (u32 i = 0; i < count; ++i)
    {
        const u32 out_nan = (out_bits[i] & 0x7fffffff) > 0x7f800000;
        const u32 expected_nan = (expected_bits[i] & 0x7fffffff) > 0x7f800000;
        if (expected_nan && !out_nan)
        {
            return 0;
        }

        if (!expected_nan && out_bits[i] != expected_bits[i])
        {
            return 0;
        }
    }

    return 1;
}

/* F32Min over count lanes (4 or 8), lane i against lane i + n/2 while n lanes are left */
static f32 SimdTestScalarMin(const f32 *lanes, const u32 count)
{
    f32 m[8];
    memcpy(m, lanes, count*sizeof(f32));
    for (u32 n = count; n > 1; n /= 2)
    {
        for (u32 i = 0; i < n/2; ++i)
        {
            m[i] = F32Min(m[i], m[i + n/2]);
        }
    }

    return m[0];
}

/* SimdTestScalarMin with F32Max */
static f32 SimdTestScalarMax(const f32 *lanes, const u32 count)
{
    f32 m[8];
    memcpy(m, lanes, count*sizeof(f32));
    for (u32 n = count; n > 1; n /= 2)
    {
        for (u32 i = 0; i < n/2; ++i)
        {
            m[i] = F32Max(m[i], m[i + n/2]);
        }
    }

    return m[0];
}

/*
 * ds_simd.h, bit for bit against memory (memcpy reads the lanes; no float is copied as a value):
 *   F32W128Load, F32WLoad: lane i holds src[i] for every bit pattern (zeros, infinities, quiet and signalling NaNs
 *   with payloads, subnormals, the extremes, random bits), from addresses that are not multiples of the type's size.
 *   F32W128Store, F32WStore: dst[i] receives lane i, to such addresses too; the floats around dst keep their bits.
 *   F32W128Broadcast, F32WBroadcast: every lane holds the value's bits.
 * and against the scalar operators, lane by lane (a NaN result only has to be a NaN):
 *   F32W128Add / Sub / Mul, F32WAdd / Sub / Mul: a[i] + b[i], a[i] - b[i], a[i] * b[i].
 * and against the C expressions (a[i] < b[i]) ? a[i] : b[i] and (a[i] > b[i]) ? a[i] : b[i], every bit, NaN operands
 * and zeros of both signs in both argument orders included:
 *   F32W128Min / Max, F32WMin / Max.
 * and against the C comparison a[i] <= b[i]: every bit of the lane set or none (a NaN operand: none):
 *   F32W128LessEqual, F32WLessEqual.
 * and against the integer operations on the operands' bits:
 *   F32W128And, F32WAnd: a_bits[i] & b_bits[i].
 *   F32W128SignBitMask, F32WSignBitMask: bit i is bit 31 of lane i, the bits above the lanes are 0.
 * and against F32Min / F32Max over the lanes, lane i with lane i + n/2 while n lanes are left, every bit; also for
 * every assignment of +0, -0, 1, -1 and a NaN to the lanes (the zeros tie and the NaN lands in every pairing):
 *   F32W128ScalarMin / Max, F32WScalarMin / Max.
 */
static struct test_Output SimdTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct rng rng;
    RngLocalInit(&rng, env->seed);
    ds_StaticAssert(sizeof(f32w128) == 4*sizeof(f32), "f32w128 holds four lanes");
    ds_StaticAssert(sizeof(f32w) == F32W_LANES*sizeof(f32), "f32w holds F32W_LANES lanes");

    const u32 special[] =
    {
        0x00000000, 0x80000000,     /* zeros */
        0x7f800000, 0xff800000,     /* infinities */
        0x7fc00000, 0xffc00000,     /* quiet NaNs */
        0x7fc12345, 0x7fa00001,     /* a quiet and a signalling NaN with payloads */
        0x00000001, 0x807fffff,     /* subnormals */
        0x00800000, 0x7f7fffff,     /* smallest and largest normal */
        0x3f800000, 0xbf800000,     /* 1, -1 */
    };
    const u32 special_count = sizeof(special) / sizeof(special[0]);

    u32 ok = 1;
    for (u32 k = 0; k < 20000; ++k)
    {
        /* 3 lanes of slack in front: the load starts 0 to 3 floats into the buffer */
        u32 bits[3 + 8];
        f32 src[3 + 8];
        for (u32 i = 0; i < 3 + 8; ++i)
        {
            bits[i] = (u32) RngLocalU64(&rng);
            if (k < 4*special_count)
            {
                bits[i] = special[(k/4 + i) % special_count];
            }
        }
        memcpy(src, bits, sizeof(src));
        const u32 offset = k % 4;

        u32 lane_128[4];
        const f32w128 w128 = F32W128Load(src + offset);
        memcpy(lane_128, &w128, sizeof(lane_128));
        for (u32 i = 0; i < 4; ++i)
        {
            ok = ok && lane_128[i] == bits[offset + i];
        }

        u32 lane[F32W_LANES];
        const f32w w = F32WLoad(src + offset);
        memcpy(lane, &w, sizeof(lane));
        for (u32 i = 0; i < F32W_LANES; ++i)
        {
            ok = ok && lane[i] == bits[offset + i];
        }

        /* 3 floats of slack on both sides of the stored lanes, each with its own bits */
        const u32 store_offset = (k / 4) % 4;
        u32 dst_bits[3 + 8 + 3];
        f32 dst[3 + 8 + 3];
        for (u32 i = 0; i < 3 + 8 + 3; ++i)
        {
            dst_bits[i] = 0xa5a50000 + i;
        }
        memcpy(dst, dst_bits, sizeof(dst));
        F32W128Store(dst + store_offset, w128);
        memcpy(dst_bits, dst, sizeof(dst));
        for (u32 i = 0; i < 3 + 8 + 3; ++i)
        {
            u32 expected = 0xa5a50000 + i;
            if (store_offset <= i && i < store_offset + 4)
            {
                expected = bits[offset + i - store_offset];
            }

            ok = ok && dst_bits[i] == expected;
        }

        for (u32 i = 0; i < 3 + 8 + 3; ++i)
        {
            dst_bits[i] = 0x5a5a0000 + i;
        }
        memcpy(dst, dst_bits, sizeof(dst));
        F32WStore(dst + store_offset, w);
        memcpy(dst_bits, dst, sizeof(dst));
        for (u32 i = 0; i < 3 + 8 + 3; ++i)
        {
            u32 expected = 0x5a5a0000 + i;
            if (store_offset <= i && i < store_offset + F32W_LANES)
            {
                expected = bits[offset + i - store_offset];
            }

            ok = ok && dst_bits[i] == expected;
        }

        f32 value;
        f32 lanes[8];
        u32 lane_bits[8];
        memcpy(&value, bits, sizeof(value));
        F32W128Store(lanes, F32W128Broadcast(value));
        memcpy(lane_bits, lanes, 4*sizeof(f32));
        for (u32 i = 0; i < 4; ++i)
        {
            ok = ok && lane_bits[i] == bits[0];
        }

        F32WStore(lanes, F32WBroadcast(value));
        memcpy(lane_bits, lanes, F32W_LANES*sizeof(f32));
        for (u32 i = 0; i < F32W_LANES; ++i)
        {
            ok = ok && lane_bits[i] == bits[0];
        }

        /* operands: special values against each other, then values near 1 (the rounding cases), then random bits */
        u32 a_bits[8];
        u32 b_bits[8];
        f32 a[8];
        f32 b[8];
        for (u32 i = 0; i < 8; ++i)
        {
            a_bits[i] = (u32) RngLocalU64(&rng);
            b_bits[i] = (u32) RngLocalU64(&rng);
            if (k < special_count*special_count)
            {
                a_bits[i] = special[(k + i) % special_count];
                b_bits[i] = special[(k / special_count + 3*i) % special_count];
            }
            else if (k % 2)
            {
                a_bits[i] = (a_bits[i] & 0x807fffff) | ((120 + ((a_bits[i] >> 23) & 0xf)) << 23);
                b_bits[i] = (b_bits[i] & 0x807fffff) | ((120 + ((b_bits[i] >> 23) & 0xf)) << 23);
            }
        }
        memcpy(a, a_bits, sizeof(a));
        memcpy(b, b_bits, sizeof(b));

        f32 expected[8];
        f32 out[8];
        for (u32 i = 0; i < 8; ++i)
        {
            expected[i] = a[i] + b[i];
        }
        F32W128Store(out, F32W128Add(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSame(out, expected, 4);
        F32WStore(out, F32WAdd(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSame(out, expected, F32W_LANES);

        for (u32 i = 0; i < 8; ++i)
        {
            expected[i] = a[i] - b[i];
        }
        F32W128Store(out, F32W128Sub(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSame(out, expected, 4);
        F32WStore(out, F32WSub(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSame(out, expected, F32W_LANES);

        for (u32 i = 0; i < 8; ++i)
        {
            expected[i] = a[i] * b[i];
        }
        F32W128Store(out, F32W128Mul(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSame(out, expected, 4);
        F32WStore(out, F32WMul(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSame(out, expected, F32W_LANES);

        /* min and max pick an operand: the same bits as the C expression, NaNs and both zeros included */
        for (u32 i = 0; i < 8; ++i)
        {
            expected[i] = (a[i] < b[i]) ? a[i] : b[i];
        }
        F32W128Store(out, F32W128Min(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSameBits(out, expected, 4);
        F32WStore(out, F32WMin(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSameBits(out, expected, F32W_LANES);

        for (u32 i = 0; i < 8; ++i)
        {
            expected[i] = (a[i] > b[i]) ? a[i] : b[i];
        }
        F32W128Store(out, F32W128Max(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSameBits(out, expected, 4);
        F32WStore(out, F32WMax(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSameBits(out, expected, F32W_LANES);

        /* a compare result is bits, not a number: every bit of the lane or none */
        u32 expected_bits[8];
        for (u32 i = 0; i < 8; ++i)
        {
            expected_bits[i] = 0;
            if (a[i] <= b[i])
            {
                expected_bits[i] = U32_MAX;
            }
        }
        memcpy(expected, expected_bits, sizeof(expected));
        F32W128Store(out, F32W128LessEqual(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSameBits(out, expected, 4);
        F32WStore(out, F32WLessEqual(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSameBits(out, expected, F32W_LANES);

        /* the bitwise and of the operands' bits, and the sign bit of every lane of a */
        u32 sign_128 = 0;
        u32 sign = 0;
        for (u32 i = 0; i < 8; ++i)
        {
            expected_bits[i] = a_bits[i] & b_bits[i];
            if (i < 4)
            {
                sign_128 |= (a_bits[i] >> 31) << i;
            }

            if (i < F32W_LANES)
            {
                sign |= (a_bits[i] >> 31) << i;
            }
        }
        memcpy(expected, expected_bits, sizeof(expected));
        F32W128Store(out, F32W128And(F32W128Load(a), F32W128Load(b)));
        ok = ok && SimdTestSameBits(out, expected, 4);
        F32WStore(out, F32WAnd(F32WLoad(a), F32WLoad(b)));
        ok = ok && SimdTestSameBits(out, expected, F32W_LANES);
        ok = ok && F32W128SignBitMask(F32W128Load(a)) == sign_128;
        ok = ok && F32WSignBitMask(F32WLoad(a)) == sign;

        /* min and max across the lanes of a: one float with the bits of the scalar pairing */
        expected[0] = SimdTestScalarMin(a, 4);
        out[0] = F32W128ScalarMin(F32W128Load(a));
        ok = ok && SimdTestSameBits(out, expected, 1);
        expected[0] = SimdTestScalarMin(a, F32W_LANES);
        out[0] = F32WScalarMin(F32WLoad(a));
        ok = ok && SimdTestSameBits(out, expected, 1);
        expected[0] = SimdTestScalarMax(a, 4);
        out[0] = F32W128ScalarMax(F32W128Load(a));
        ok = ok && SimdTestSameBits(out, expected, 1);
        expected[0] = SimdTestScalarMax(a, F32W_LANES);
        out[0] = F32WScalarMax(F32WLoad(a));
        ok = ok && SimdTestSameBits(out, expected, 1);
    }
    TEST_TRUE(ok);

    /* across the lanes: every assignment of the five values to 8 lanes, one base 5 digit of k per lane */
    const u32 lane_special[] = { 0x00000000, 0x80000000, 0x3f800000, 0xbf800000, 0x7fc12345 };
    u32 lanes_ok = 1;
    for (u32 k = 0; k < 5*5*5*5*5*5*5*5; ++k)
    {
        u32 a_bits[8];
        f32 a[8];
        u32 digits = k;
        for (u32 i = 0; i < 8; ++i)
        {
            a_bits[i] = lane_special[digits % 5];
            digits /= 5;
        }
        memcpy(a, a_bits, sizeof(a));

        f32 expected;
        f32 out;
        expected = SimdTestScalarMin(a, 4);
        out = F32W128ScalarMin(F32W128Load(a));
        lanes_ok = lanes_ok && SimdTestSameBits(&out, &expected, 1);
        expected = SimdTestScalarMin(a, F32W_LANES);
        out = F32WScalarMin(F32WLoad(a));
        lanes_ok = lanes_ok && SimdTestSameBits(&out, &expected, 1);
        expected = SimdTestScalarMax(a, 4);
        out = F32W128ScalarMax(F32W128Load(a));
        lanes_ok = lanes_ok && SimdTestSameBits(&out, &expected, 1);
        expected = SimdTestScalarMax(a, F32W_LANES);
        out = F32WScalarMax(F32WLoad(a));
        lanes_ok = lanes_ok && SimdTestSameBits(&out, &expected, 1);
    }
    TEST_TRUE(lanes_ok);
    fprintf(stdout, "\tSimdTest: f32w has %u lanes\n", (u32) F32W_LANES);

	return output;
}

/* uniform in [min, max) from the top 24 bits: the same value on every compiler */
static f32 VectorTestF32(struct rng *rng, const f32 min, const f32 max)
{
    return min + (max - min) * ((f32) (RngLocalU64(rng) >> 40) * 0x1p-24f);
}

/* components drawn one statement at a time (argument evaluation order is unspecified) */
static v3 VectorTestV3(struct rng *rng, const f32 min, const f32 max)
{
    const f32 x = VectorTestF32(rng, min, max);
    const f32 y = VectorTestF32(rng, min, max);
    const f32 z = VectorTestF32(rng, min, max);
    return V3(x, y, z);
}

static u32 VectorTestNear(const v3 a, const v3 b, const f32 tol)
{
    return F32Abs(a.x - b.x) <= tol && F32Abs(a.y - b.y) <= tol && F32Abs(a.z - b.z) <= tol;
}

/*
 * ds_vector.h contracts: V3Dot sums left to right; V3Normalize gives unit length; V3CreateBasis gives an
 * orthonormal, left-handed (n1 x n2 = -n3) basis, on the axes, at both sides of its switch |n3.z| = 1/sqrt(2)
 * and for random normals; V3Support returns the lowest index among the maxima (ties made by repeated points,
 * dir = 0 included); V3Interpolate is exact at alpha 1 and 0; V3ParallelCheck around its threshold, antiparallel
 * and zero vectors; V3RotateY turns x toward -z; the V3F64 demotions bracket their input.
 */
static struct test_Output VectorTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct rng rng;
    RngLocalInit(&rng, env->seed);

    for (u32 i = 0; i < 10000; ++i)
    {
        const v3 a = VectorTestV3(&rng, -1000.0f, 1000.0f);
        const v3 b = VectorTestV3(&rng, -1000.0f, 1000.0f);
        TEST_EQUAL(FloatTestBitsOf((a.x*b.x + a.y*b.y) + a.z*b.z), FloatTestBitsOf(V3Dot(a, b)));

        TEST_TRUE(V3Interpolate(a, b, 1.0f).x == a.x && V3Interpolate(a, b, 1.0f).y == a.y && V3Interpolate(a, b, 1.0f).z == a.z);
        TEST_TRUE(V3Interpolate(a, b, 0.0f).x == b.x && V3Interpolate(a, b, 0.0f).y == b.y && V3Interpolate(a, b, 0.0f).z == b.z);

        if (V3Length(a) > 1e-3f)
        {
            TEST_TRUE(F32Abs(V3Length(V3Normalize(a)) - 1.0f) <= 1e-6f);
        }
    }

    /* the axes, both sides of the switch at |z| = 1/sqrt(2), then random normals */
    const f32 r = 1.0f / F32Sqrt(2.0f);
    const v3 normal[] =
    {
        V3(1.0f, 0.0f, 0.0f), V3(-1.0f, 0.0f, 0.0f), V3(0.0f, 1.0f, 0.0f), V3(0.0f, -1.0f, 0.0f),
        V3(0.0f, 0.0f, 1.0f), V3(0.0f, 0.0f, -1.0f),
        V3Normalize(V3(r, 0.0f, r * 0.999f)), V3Normalize(V3(r, 0.0f, r * 1.001f)),
        V3Normalize(V3(0.0f, -r, -r * 0.999f)), V3Normalize(V3(0.0f, -r, -r * 1.001f)),
    };
    const u32 normal_count = sizeof(normal) / sizeof(normal[0]);
    for (u32 i = 0; i < normal_count + 10000; ++i)
    {
        v3 n3;
        if (i < normal_count)
        {
            n3 = normal[i];
        }
        else
        {
            const v3 v = VectorTestV3(&rng, -1.0f, 1.0f);
            if (V3Length(v) < 0.1f) { continue; }
            n3 = V3Normalize(v);
        }

        v3 n1, n2;
        V3CreateBasis(&n1, &n2, n3);
        TEST_TRUE(F32Abs(V3Length(n1) - 1.0f) <= 1e-5f && F32Abs(V3Length(n2) - 1.0f) <= 1e-5f);
        TEST_TRUE(F32Abs(V3Dot(n1, n2)) <= 1e-5f && F32Abs(V3Dot(n1, n3)) <= 1e-5f && F32Abs(V3Dot(n2, n3)) <= 1e-5f);
        TEST_TRUE(VectorTestNear(V3Cross(n1, n2), V3Negate(n3), 1e-5f));
    }

    for (u32 i = 0; i < 1000; ++i)
    {
        v3 v[32];
        const u32 count = (u32) RngLocalU64Range(&rng, 1, 32);
        for (u32 k = 0; k < count; ++k)
        {
            v[k] = VectorTestV3(&rng, -1.0f, 1.0f);
        }
        /* a repeated point makes a tie, which the lower index wins */
        const u32 from = (u32) RngLocalU64Range(&rng, 0, count - 1);
        const u32 to = (u32) RngLocalU64Range(&rng, 0, count - 1);
        v[to] = v[from];

        const v3 dir = (i % 10 == 0) ? V3Zero() : VectorTestV3(&rng, -1.0f, 1.0f);
        const u32 best = V3Support(v, count, dir);
        TEST_TRUE(best < count);
        const f32 best_dot = V3Dot(v[best], dir);
        for (u32 k = 0; k < count; ++k)
        {
            TEST_TRUE(V3Dot(v[k], dir) <= best_dot);
            TEST_TRUE(k >= best || V3Dot(v[k], dir) < best_dot);
        }
    }

    /* b at angle theta from a, both lengths arbitrary; the threshold is 0.5 degrees */
    const f32 eps = V3ParallelCheckEpsilon(0.5f);
    const v3 a = V3Scale(V3Normalize(V3(1.0f, 2.0f, 3.0f)), 7.0f);
    const v3 p = V3Normalize(V3Cross(a, V3(0.0f, 0.0f, 1.0f)));
    const f32 degrees[] = { 0.0f, 0.25f, 0.45f, 0.55f, 1.0f, 90.0f };
    const u32 parallel[] = { 1, 1, 1, 0, 0, 0 };
    for (u32 i = 0; i < sizeof(degrees) / sizeof(degrees[0]); ++i)
    {
        const f32 theta = degrees[i] * F32_PI / 180.0f;
        const v3 b = V3Scale(V3Add(V3Scale(V3Normalize(a), F32Cos(theta)), V3Scale(p, F32Sin(theta))), 0.3f);
        TEST_EQUAL(parallel[i], V3ParallelCheck(a, b, eps));
        TEST_EQUAL(parallel[i], V3ParallelCheck(a, V3Negate(b), eps));
    }
    TEST_EQUAL(0, V3ParallelCheck(a, V3Zero(), eps));
    TEST_EQUAL(0, V3ParallelCheck(V3Zero(), V3Zero(), eps));

    TEST_TRUE(VectorTestNear(V3RotateY(V3(1.0f, 0.0f, 0.0f), F32_PI / 2.0f), V3(0.0f, 0.0f, -1.0f), 1e-6f));
    TEST_TRUE(VectorTestNear(V3RotateY(V3(0.0f, 0.0f, 1.0f), F32_PI / 2.0f), V3(1.0f, 0.0f, 0.0f), 1e-6f));

    const v3f64 w = V3F64(0.1, -1e-30, 3e9 + 0.3);
    const v3 w_down = V3F64DemoteDownwards(w);
    const v3 w_up = V3F64DemoteUpwards(w);
    const v3 w_near = V3F64Demote(w);
    for (u32 k = 0; k < 3; ++k)
    {
        TEST_TRUE((f64) w_down.buf[k] <= w.buf[k] && w.buf[k] <= (f64) w_up.buf[k]);
        TEST_TRUE(w_down.buf[k] <= w_near.buf[k] && w_near.buf[k] <= w_up.buf[k]);
    }

	return output;
}

static u32 QuaternionTestEqual(const q a, const q b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
}

static u32 QuaternionTestNear(const q a, const q b, const f32 tol)
{
    return F32Abs(a.x - b.x) <= tol && F32Abs(a.y - b.y) <= tol && F32Abs(a.z - b.z) <= tol && F32Abs(a.w - b.w) <= tol;
}

/* a random unit quaternion, components drawn one statement at a time */
static q QuaternionTestUnit(struct rng *rng)
{
    while (1)
    {
        const v3 v = VectorTestV3(rng, -1.0f, 1.0f);
        const f32 w = VectorTestF32(rng, -1.0f, 1.0f);
        const q a = Q(v.x, v.y, v.z, w);
        if (QNorm(a) >= 0.1f)
        {
            return QNormalize(a);
        }
    }
}

/*
 * ds_quaternion.h conventions: the Hamilton table (ij = k, ...); QUnitAxisAngle by the right-hand rule and against
 * Rodrigues' formula for random axes, angles and vectors; QAxisAngle normalizes its axis; QMul(a, b) rotates by b
 * first; QConj and QInverse invert; QYUnitRotate equals QUnitRotate on (0, y, 0); QNormalize and QNorm.
 */
static struct test_Output QuaternionTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const q one = QIdentity();
    const q i = Q(1.0f, 0.0f, 0.0f, 0.0f);
    const q j = Q(0.0f, 1.0f, 0.0f, 0.0f);
    const q k = Q(0.0f, 0.0f, 1.0f, 0.0f);
    const q minus_one = Q(0.0f, 0.0f, 0.0f, -1.0f);
    TEST_TRUE(QuaternionTestEqual(QMul(i, i), minus_one) && QuaternionTestEqual(QMul(j, j), minus_one) && QuaternionTestEqual(QMul(k, k), minus_one));
    TEST_TRUE(QuaternionTestEqual(QMul(i, j), k) && QuaternionTestEqual(QMul(j, i), QScale(k, -1.0f)));
    TEST_TRUE(QuaternionTestEqual(QMul(j, k), i) && QuaternionTestEqual(QMul(k, j), QScale(i, -1.0f)));
    TEST_TRUE(QuaternionTestEqual(QMul(k, i), j) && QuaternionTestEqual(QMul(i, k), QScale(j, -1.0f)));
    TEST_TRUE(QuaternionTestEqual(QMul(one, i), i) && QuaternionTestEqual(QMul(k, one), k));

    /* right-hand rule: a quarter turn about z takes x to y, about x takes y to z, about y takes z to x */
    const v3 x_axis = V3(1.0f, 0.0f, 0.0f);
    const v3 y_axis = V3(0.0f, 1.0f, 0.0f);
    const v3 z_axis = V3(0.0f, 0.0f, 1.0f);
    TEST_TRUE(VectorTestNear(QUnitRotate(QUnitAxisAngle(z_axis, F32_PI / 2.0f), x_axis), y_axis, 1e-6f));
    TEST_TRUE(VectorTestNear(QUnitRotate(QUnitAxisAngle(x_axis, F32_PI / 2.0f), y_axis), z_axis, 1e-6f));
    TEST_TRUE(VectorTestNear(QUnitRotate(QUnitAxisAngle(y_axis, F32_PI / 2.0f), z_axis), x_axis, 1e-6f));

    struct rng rng;
    RngLocalInit(&rng, env->seed);
    for (u32 n = 0; n < 10000; ++n)
    {
        const v3 axis = VectorTestV3(&rng, -1.0f, 1.0f);
        const f32 theta = VectorTestF32(&rng, -F32_PI, F32_PI);
        const v3 v = VectorTestV3(&rng, -1.0f, 1.0f);
        const f32 s = VectorTestF32(&rng, 0.1f, 10.0f);
        const f32 y = VectorTestF32(&rng, -10.0f, 10.0f);
        const q a = QuaternionTestUnit(&rng);
        const q b = QuaternionTestUnit(&rng);
        if (V3Length(axis) < 0.1f) { continue; }
        const v3 u = V3Normalize(axis);

        /* Rodrigues: v cos t + (u x v) sin t + u (u.v)(1 - cos t) */
        const f32 c = F32Cos(theta);
        const f32 sn = F32Sin(theta);
        const v3 rodrigues = V3Add(V3Add(V3Scale(v, c), V3Scale(V3Cross(u, v), sn)), V3Scale(u, V3Dot(u, v) * (1.0f - c)));
        const q r = QUnitAxisAngle(u, theta);
        TEST_TRUE(VectorTestNear(QUnitRotate(r, v), rodrigues, 1e-5f));
        TEST_TRUE(QuaternionTestNear(QAxisAngle(V3Scale(u, s), theta), r, 1e-6f));

        TEST_TRUE(VectorTestNear(QUnitRotate(QMul(a, b), v), QUnitRotate(a, QUnitRotate(b, v)), 1e-5f));
        TEST_TRUE(QuaternionTestNear(QMul(a, QConj(a)), one, 1e-6f));
        const q c3 = QScale(a, 3.0f);
        TEST_TRUE(QuaternionTestNear(QMul(c3, QInverse(c3)), one, 1e-6f));
        TEST_TRUE(F32Abs(QNorm(c3) - 3.0f) <= 1e-5f && F32Abs(QNorm(QNormalize(c3)) - 1.0f) <= 1e-6f);

        const v3 rotated = QUnitRotate(a, V3(0.0f, y, 0.0f));
        const v3 rotated_y = QYUnitRotate(a, y);
        TEST_TRUE(rotated.x == rotated_y.x && rotated.y == rotated_y.y && rotated.z == rotated_y.z);
    }

	return output;
}

/* determinant of the n x n column-major buf by Gaussian elimination with partial pivoting, in f64 */
static f64 MatrixTestDeterminant(const f32 *buf, const u32 n)
{
    f64 a[4][4];
    for (u32 i = 0; i < n; ++i)
    {
        for (u32 j = 0; j < n; ++j)
        {
            a[i][j] = (f64) buf[j*n + i];
        }
    }

    f64 det = 1.0;
    for (u32 c = 0; c < n; ++c)
    {
        u32 pivot = c;
        for (u32 r = c + 1; r < n; ++r)
        {
            const f64 m_r = (a[r][c] < 0.0) ? -a[r][c] : a[r][c];
            const f64 m_p = (a[pivot][c] < 0.0) ? -a[pivot][c] : a[pivot][c];
            if (m_r > m_p) { pivot = r; }
        }
        if (a[pivot][c] == 0.0) { return 0.0; }
        if (pivot != c)
        {
            for (u32 j = 0; j < n; ++j) { const f64 t = a[c][j]; a[c][j] = a[pivot][j]; a[pivot][j] = t; }
            det = -det;
        }
        det *= a[c][c];
        for (u32 r = c + 1; r < n; ++r)
        {
            const f64 f = a[r][c] / a[c][c];
            for (u32 j = c; j < n; ++j) { a[r][j] -= f * a[c][j]; }
        }
    }
    return det;
}

/* n x n column-major entries in [-1, 1), plus diag on the diagonal (diagonally dominant for diag > n) */
static void MatrixTestRandom(f32 *buf, struct rng *rng, const u32 n, const f32 diag)
{
    for (u32 j = 0; j < n; ++j)
    {
        for (u32 i = 0; i < n; ++i)
        {
            const f32 e = VectorTestF32(rng, -1.0f, 1.0f);
            buf[j*n + i] = (i == j) ? e + diag : e;
        }
    }
}

/* max |(a b)_ij - I_ij| for n x n column-major a, b */
static f32 MatrixTestIdentityError(const f32 *a, const f32 *b, const u32 n)
{
    f32 error = 0.0f;
    for (u32 i = 0; i < n; ++i)
    {
        for (u32 j = 0; j < n; ++j)
        {
            f32 sum = 0.0f;
            for (u32 k = 0; k < n; ++k) { sum += a[k*n + i] * b[j*n + k]; }
            error = F32Max(error, F32Abs(sum - ((i == j) ? 1.0f : 0.0f)));
        }
    }
    return error;
}

/*
 * ds_matrix.h/.c: Rows is the transpose of Columns; V3M3Mul(v, m) equals M3V3Mul(m^T, v) bit for bit; M3Mul and
 * M3V3Mul against f64 products; OuterProduct; M3QUnit against QUnitRotate and M4QUnit's 3x3 block; the 3x3 and
 * 4x4 inverses: determinant against f64 elimination, a inv = I, and exactly singular integer matrices returning
 * determinant 0.
 */
static struct test_Output MatrixTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct rng rng;
    RngLocalInit(&rng, env->seed);
    for (u32 n = 0; n < 2000; ++n)
    {
        m3 a, b;
        MatrixTestRandom(a.buf, &rng, 3, 0.0f);
        MatrixTestRandom(b.buf, &rng, 3, 0.0f);
        const v3 v = VectorTestV3(&rng, -1.0f, 1.0f);
        const v3 w = VectorTestV3(&rng, -1.0f, 1.0f);

        const m3 rows = M3Rows(a.col[0], a.col[1], a.col[2]);
        const m3 at = M3Transpose(a);
        for (u32 k = 0; k < 9; ++k) { TEST_TRUE(rows.buf[k] == at.buf[k]); }
        TEST_TRUE(rows.a12 == a.a21 && rows.a13 == a.a31 && rows.a23 == a.a32);

        const v3 row_product = V3M3Mul(v, a);
        const v3 column_product = M3V3Mul(at, v);
        TEST_EQUAL(FloatTestBitsOf(row_product.x), FloatTestBitsOf(column_product.x));
        TEST_EQUAL(FloatTestBitsOf(row_product.y), FloatTestBitsOf(column_product.y));
        TEST_EQUAL(FloatTestBitsOf(row_product.z), FloatTestBitsOf(column_product.z));

        const v3 av = M3V3Mul(a, v);
        const m3 ab = M3Mul(a, b);
        for (u32 i = 0; i < 3; ++i)
        {
            f64 ref_av = 0.0;
            for (u32 k = 0; k < 3; ++k) { ref_av += (f64) a.buf[k*3 + i] * (f64) v.buf[k]; }
            TEST_TRUE(F32Abs(av.buf[i] - (f32) ref_av) <= 1e-6f);
            for (u32 j = 0; j < 3; ++j)
            {
                f64 ref_ab = 0.0;
                for (u32 k = 0; k < 3; ++k) { ref_ab += (f64) a.buf[k*3 + i] * (f64) b.buf[j*3 + k]; }
                TEST_TRUE(F32Abs(ab.buf[j*3 + i] - (f32) ref_ab) <= 1e-6f);
            }
        }
        TEST_TRUE(VectorTestNear(M3V3Mul(M3OuterProduct(v, w), a.col[0]), V3Scale(v, V3Dot(w, a.col[0])), 4e-6f));

        const q r = QuaternionTestUnit(&rng);
        const m3 rot = M3QUnit(r);
        const m4 rot4 = M4QUnit(r);
        TEST_TRUE(VectorTestNear(M3V3Mul(rot, v), QUnitRotate(r, v), 4e-6f));
        for (u32 j = 0; j < 3; ++j)
        {
            TEST_TRUE(rot4.col[j].x == rot.col[j].x && rot4.col[j].y == rot.col[j].y && rot4.col[j].z == rot.col[j].z);
            TEST_TRUE(rot4.col[j].w == 0.0f && rot4.col[3].buf[j] == 0.0f);
        }
        TEST_TRUE(rot4.a44 == 1.0f);

        /* inverses of well-conditioned (diagonally dominant) matrices */
        m3 c3, inv3;
        m4 c4, inv4;
        MatrixTestRandom(c3.buf, &rng, 3, 4.0f);
        MatrixTestRandom(c4.buf, &rng, 4, 5.0f);
        const f32 det3 = M3Inverse(&inv3, c3);
        const f32 det4 = M4Inverse(&inv4, c4);
        const f64 ref3 = MatrixTestDeterminant(c3.buf, 3);
        const f64 ref4 = MatrixTestDeterminant(c4.buf, 4);
        TEST_TRUE(F32Abs(det3 - (f32) ref3) <= 1e-5f * F32Abs((f32) ref3));
        TEST_TRUE(F32Abs(det4 - (f32) ref4) <= 1e-5f * F32Abs((f32) ref4));
        TEST_TRUE(MatrixTestIdentityError(c3.buf, inv3.buf, 3) <= 1e-5f && MatrixTestIdentityError(inv3.buf, c3.buf, 3) <= 1e-5f);
        TEST_TRUE(MatrixTestIdentityError(c4.buf, inv4.buf, 4) <= 1e-5f && MatrixTestIdentityError(inv4.buf, c4.buf, 4) <= 1e-5f);
    }

    /* exactly singular: a column (or row) is a combination of others; small integers keep every product exact */
    m3 inv3;
    m4 inv4;
    TEST_TRUE(M3Inverse(&inv3, M3(1.0f, 2.0f, 3.0f,  4.0f, 5.0f, 6.0f,  5.0f, 7.0f, 9.0f)) == 0.0f);
    TEST_TRUE(M4Inverse(&inv4, M4(1.0f, 2.0f, 3.0f, 4.0f,  2.0f, 0.0f, 1.0f, 1.0f,  3.0f, 2.0f, 4.0f, 5.0f,  0.0f, 1.0f, 0.0f, 2.0f)) == 0.0f);

	return output;
}

/* m (p, 1) */
static v4 TransformTestApply(const m4 m, const v3 p)
{
    return M4V4Mul(m, V4(p.x, p.y, p.z, 1.0f));
}

/*
 * transform.h conventions: M4Perspective's near, far and side planes land on clip -1/+1; M4View takes position to
 * the origin and forward/up/left to -z/+y/-x; M3SequentialRotation is R(axis_1) R(axis_2); M3Rotation takes any
 * axis length; V3RotateCenter keeps the distance to the center.
 */
static struct test_Output TransformTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const f32 aspect = 16.0f / 9.0f;
    const f32 fov_x = F32_PI / 2.5f;
    const f32 z_near = 0.1f;
    const f32 z_far = 100.0f;
    const f32 t = F32Tan(fov_x / 2.0f);
    const m4 projection = M4Perspective(aspect, fov_x, z_near, z_far);
    const v4 p_near = TransformTestApply(projection, V3(0.0f, 0.0f, -z_near));
    const v4 p_far = TransformTestApply(projection, V3(0.0f, 0.0f, -z_far));
    const v4 p_side = TransformTestApply(projection, V3(t * 7.0f, 0.0f, -7.0f));
    const v4 p_top = TransformTestApply(projection, V3(0.0f, -t * 7.0f / aspect, -7.0f));
    TEST_TRUE(F32Abs(p_near.z / p_near.w + 1.0f) <= 1e-5f && F32Abs(p_far.z / p_far.w - 1.0f) <= 1e-5f);
    TEST_TRUE(F32Abs(p_side.x / p_side.w - 1.0f) <= 1e-5f && F32Abs(p_top.y / p_top.w + 1.0f) <= 1e-5f);

    struct rng rng;
    RngLocalInit(&rng, env->seed);
    for (u32 n = 0; n < 2000; ++n)
    {
        const v3 position = VectorTestV3(&rng, -100.0f, 100.0f);
        const v3 offset = VectorTestV3(&rng, -10.0f, 10.0f);
        const v3 axis_1 = VectorTestV3(&rng, -1.0f, 1.0f);
        const v3 axis_2 = VectorTestV3(&rng, -1.0f, 1.0f);
        const f32 angle_1 = VectorTestF32(&rng, -F32_PI, F32_PI);
        const f32 angle_2 = VectorTestF32(&rng, -F32_PI, F32_PI);
        const f32 scale = VectorTestF32(&rng, 0.5f, 4.0f);
        const q r = QuaternionTestUnit(&rng);
        if (V3Length(axis_1) < 0.1f || V3Length(axis_2) < 0.1f) { continue; }

        /* a right-handed camera frame: left = up x forward */
        const v3 forward = QUnitRotate(r, V3(1.0f, 0.0f, 0.0f));
        const v3 up = QUnitRotate(r, V3(0.0f, 1.0f, 0.0f));
        const v3 left = QUnitRotate(r, V3(0.0f, 0.0f, -1.0f));
        const m4 view = M4View(position, left, up, forward);
        const v4 o = TransformTestApply(view, position);
        const v4 f = TransformTestApply(view, V3Add(position, forward));
        const v4 u = TransformTestApply(view, V3Add(position, up));
        const v4 l = TransformTestApply(view, V3Add(position, left));
        TEST_TRUE(VectorTestNear(V3(o.x, o.y, o.z), V3Zero(), 1e-4f) && o.w == 1.0f);
        TEST_TRUE(VectorTestNear(V3(f.x, f.y, f.z), V3(0.0f, 0.0f, -1.0f), 1e-4f));
        TEST_TRUE(VectorTestNear(V3(u.x, u.y, u.z), V3(0.0f, 1.0f, 0.0f), 1e-4f));
        TEST_TRUE(VectorTestNear(V3(l.x, l.y, l.z), V3(-1.0f, 0.0f, 0.0f), 1e-4f));

        const m3 sequential = M3SequentialRotation(axis_1, angle_1, axis_2, angle_2);
        const m3 product = M3Mul(M3Rotation(axis_1, angle_1), M3Rotation(axis_2, angle_2));
        for (u32 k = 0; k < 9; ++k) { TEST_TRUE(F32Abs(sequential.buf[k] - product.buf[k]) <= 1e-5f); }
        const m3 rotation = M3Rotation(axis_1, angle_1);
        const m3 rotation_scaled = M3Rotation(V3Scale(axis_1, scale), angle_1);
        for (u32 k = 0; k < 9; ++k) { TEST_TRUE(F32Abs(rotation.buf[k] - rotation_scaled.buf[k]) <= 1e-6f); }
        const v3 rotated = V3RotateCenter(rotation, position, V3Add(position, offset));
        TEST_TRUE(F32Abs(V3Distance(rotated, position) - V3Length(offset)) <= 1e-4f);
    }

	return output;
}

/* a world position about 10^7 m from the origin on every axis (f32's spacing there is 1 m) */
static v3f64 PoseTestFar(struct rng *rng)
{
    const v3 r = VectorTestV3(rng, -1.0f, 1.0f);
    return V3F64(1.0e7 + 1000.0 * r.x, -2.0e7 + 1000.0 * r.y, 3.0e7 + 1000.0 * r.z);
}

/*
 * ds_math.h poses: world positions about 10^7 m from the origin keep f32 precision relative to the frames'
 * separation (a point 1 m from a frame maps back within 1e-6 m; f32 positions there would be off by up to 0.5 m);
 * a world relative pose composes back to the target and maps points as going through the world; the same for
 * local poses; ds_TransformPromote is exact; the identities map points to themselves.
 */
static struct test_Output PoseTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct rng rng;
    RngLocalInit(&rng, env->seed);
    for (u32 n = 0; n < 2000; ++n)
    {
        const q reference_rotation = QuaternionTestUnit(&rng);
        const v3f64 reference_position = PoseTestFar(&rng);
        const q target_rotation = QuaternionTestUnit(&rng);
        const v3 offset = VectorTestV3(&rng, -10.0f, 10.0f);
        const v3 p = VectorTestV3(&rng, -1.0f, 1.0f);
        const v3 local_position = VectorTestV3(&rng, -10.0f, 10.0f);

        const ds_TransformWorld reference = { .rotation = reference_rotation, .position = reference_position };
        const ds_TransformWorld target = { .rotation = target_rotation, .position = V3F64Add(reference_position, V3Promote(offset)) };

        const v3 back = V3F64InverseTransform(V3F64Transform(p, &reference), &reference);
        TEST_TRUE(VectorTestNear(back, p, 1e-6f));

        const ds_Transform relative = ds_TransformWorldRelative(&reference, &target);
        const ds_TransformWorld composed = ds_TransformWorldChild(&reference, &relative);
        TEST_TRUE(QuaternionTestNear(composed.rotation, target.rotation, 1e-6f));
        TEST_TRUE(VectorTestNear(V3F64Demote(V3F64Sub(composed.position, target.position)), V3Zero(), 1e-5f));

        const v3 via_world = V3F64InverseTransform(V3F64Transform(p, &target), &reference);
        const v3 via_relative = V3Transform(p, &relative);
        TEST_TRUE(VectorTestNear(via_world, via_relative, 1e-5f));

        const ds_Transform a = { .rotation = reference_rotation, .position = local_position };
        const ds_Transform b = { .rotation = target_rotation, .position = V3Add(local_position, offset) };
        const ds_Transform local_relative = ds_TransformRelative(&a, &b);
        const v3 local_via_parent = V3InverseTransform(V3Transform(p, &b), &a);
        TEST_TRUE(VectorTestNear(local_via_parent, V3Transform(p, &local_relative), 1e-5f));

        const ds_TransformWorld promoted = ds_TransformPromote(&a);
        TEST_TRUE(QuaternionTestEqual(promoted.rotation, a.rotation));
        TEST_TRUE(promoted.position.x == (f64) a.position.x && promoted.position.y == (f64) a.position.y && promoted.position.z == (f64) a.position.z);

        const ds_Transform identity = ds_TransformIdentity();
        const ds_TransformWorld world_identity = ds_TransformWorldIdentity();
        const v3 p_identity = V3InverseTransform(p, &identity);
        const v3 p_world_identity = V3F64InverseTransform(V3Promote(p), &world_identity);
        TEST_TRUE(p_identity.x == p.x && p_identity.y == p.y && p_identity.z == p.z);
        TEST_TRUE(p_world_identity.x == p.x && p_world_identity.y == p.y && p_world_identity.z == p.z);
    }

	return output;
}

/*
 * QNLerp and ds_TransformLerp: a' (a on b's side) at t = 0 and b at t = 1; unit results on the short arc from a' to b,
 * moving monotonically along it; t = 1/2 is the halfway turn; a pair with dot < 0 turns the short way; a 180 degree
 * turn (dot 0) and b = -a are not degenerate; positions exact at the ends and lerped between.
 */
static struct test_Output LerpTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const q one = QIdentity();
    const v3 x_axis = V3(1.0f, 0.0f, 0.0f);
    const v3 y_axis = V3(0.0f, 1.0f, 0.0f);

    /* -(0.2 rad about y) is the same rotation: halfway turns 0.1 rad, not the long way */
    const q flipped = QScale(QUnitAxisAngle(y_axis, 0.2f), -1.0f);
    TEST_TRUE(VectorTestNear(QUnitRotate(QNLerp(one, flipped, 0.5f), x_axis), QUnitRotate(QUnitAxisAngle(y_axis, 0.1f), x_axis), 1e-6f));

    /* 180 degrees about y: halfway is 90 degrees */
    const q half_turn = Q(0.0f, 1.0f, 0.0f, 0.0f);
    TEST_TRUE(VectorTestNear(QUnitRotate(QNLerp(one, half_turn, 0.5f), x_axis), QUnitRotate(QUnitAxisAngle(y_axis, F32_PI / 2.0f), x_axis), 1e-6f));

    struct rng rng;
    RngLocalInit(&rng, env->seed);
    for (u32 n = 0; n < 10000; ++n)
    {
        const q a = QuaternionTestUnit(&rng);
        const q b = QuaternionTestUnit(&rng);
        const v3 axis = VectorTestV3(&rng, -1.0f, 1.0f);
        const f32 theta = VectorTestF32(&rng, -0.9f * F32_PI, 0.9f * F32_PI);
        const f32 t = VectorTestF32(&rng, 0.0f, 1.0f);
        const v3 p0 = VectorTestV3(&rng, -10.0f, 10.0f);
        const v3 p1 = VectorTestV3(&rng, -10.0f, 10.0f);

        const f32 dot = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
        q a_near = a;
        if (dot < 0.0f)
        {
            a_near = QScale(a, -1.0f);
        }
        const f32 dot_near = F32Abs(dot);

        TEST_TRUE(QuaternionTestNear(QNLerp(a, b, 0.0f), a_near, 1e-6f));
        TEST_TRUE(QuaternionTestNear(QNLerp(a, b, 1.0f), b, 1e-6f));
        TEST_TRUE(QuaternionTestNear(QNLerp(a, QScale(a, -1.0f), t), QScale(a, -1.0f), 1e-6f));

        f32 dot_a_prev = 1.0f;
        f32 dot_b_prev = dot_near;
        for (u32 k = 0; k <= 16; ++k)
        {
            const q r = QNLerp(a, b, (f32) k / 16.0f);
            const f32 dot_a = r.x*a_near.x + r.y*a_near.y + r.z*a_near.z + r.w*a_near.w;
            const f32 dot_b = r.x*b.x + r.y*b.y + r.z*b.z + r.w*b.w;
            TEST_TRUE(F32Abs(QNorm(r) - 1.0f) <= 1e-6f);
            TEST_TRUE(dot_a >= dot_near - 1e-6f && dot_b >= dot_near - 1e-6f);
            TEST_TRUE(dot_a <= dot_a_prev + 1e-6f && dot_b >= dot_b_prev - 1e-6f);
            dot_a_prev = dot_a;
            dot_b_prev = dot_b;
        }

        if (V3Length(axis) >= 0.1f)
        {
            const v3 u = V3Normalize(axis);
            const q turned = QMul(QUnitAxisAngle(u, theta), a);
            TEST_TRUE(QuaternionTestNear(QNLerp(a, turned, 0.5f), QMul(QUnitAxisAngle(u, theta / 2.0f), a), 1e-5f));
        }

        const ds_Transform transform0 = { .rotation = a, .position = p0 };
        const ds_Transform transform1 = { .rotation = b, .position = p1 };
        const ds_Transform start = ds_TransformLerp(&transform0, &transform1, 0.0f);
        const ds_Transform end = ds_TransformLerp(&transform0, &transform1, 1.0f);
        const ds_Transform between = ds_TransformLerp(&transform0, &transform1, t);
        TEST_TRUE(start.position.x == p0.x && start.position.y == p0.y && start.position.z == p0.z);
        TEST_TRUE(end.position.x == p1.x && end.position.y == p1.y && end.position.z == p1.z);
        TEST_TRUE(QuaternionTestNear(start.rotation, a_near, 1e-6f) && QuaternionTestNear(end.rotation, b, 1e-6f));
        TEST_TRUE(VectorTestNear(between.position, V3Add(p0, V3Scale(V3Sub(p1, p0), t)), 1e-5f));
        TEST_TRUE(QuaternionTestEqual(between.rotation, QNLerp(a, b, t)));
    }

	return output;
}

/*
 * r_CameraInit: the camera looks along direction (pitch within r_CameraUpdateAngles' clamp), its frame is
 * orthonormal with left = up x forward, and r_CameraUpdateAxes on its angles gives the same frame (the frame and
 * the angles agree). Straight down: yaw 0, pitch clamped. yaw = pitch = 0 looks along +z.
 */
static struct test_Output CameraTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const f32 pitch_max = F32_PI / 2.0f - 0.50f;
    struct rng rng;
    RngLocalInit(&rng, env->seed);
    for (u32 n = 0; n < 2000; ++n)
    {
        const v3 d = VectorTestV3(&rng, -1.0f, 1.0f);
        const f32 len = V3Length(d);
        if (len < 0.1f || F32Abs(d.y) > len * F32Sin(pitch_max) * 0.999f) { continue; }

        struct r_Camera cam = r_CameraInit(V3F64(1.0, 2.0, 3.0), d, 0.1f, 100.0f, 1.5f, F32_PI / 2.0f);
        TEST_TRUE(VectorTestNear(cam.forward, V3Scale(d, 1.0f / len), 1e-5f));
        TEST_TRUE(VectorTestNear(cam.left, V3Cross(cam.up, cam.forward), 1e-5f));
        TEST_TRUE(F32Abs(V3Dot(cam.up, cam.forward)) <= 1e-5f && F32Abs(V3Length(cam.up) - 1.0f) <= 1e-5f);

        const v3 forward = cam.forward;
        const v3 left = cam.left;
        const v3 up = cam.up;
        r_CameraUpdateAxes(&cam);
        TEST_TRUE(VectorTestNear(cam.forward, forward, 1e-6f) && VectorTestNear(cam.left, left, 1e-6f) && VectorTestNear(cam.up, up, 1e-6f));
    }

    const struct r_Camera down = r_CameraInit(V3F64(0.0, 0.0, 0.0), V3(0.0f, -2.0f, 0.0f), 0.1f, 100.0f, 1.5f, F32_PI / 2.0f);
    TEST_TRUE(down.yaw == 0.0f && down.pitch == pitch_max);
    const struct r_Camera ahead = r_CameraInit(V3F64(0.0, 0.0, 0.0), V3(0.0f, 0.0f, 3.0f), 0.1f, 100.0f, 1.5f, F32_PI / 2.0f);
    TEST_TRUE(ahead.yaw == 0.0f && ahead.pitch == 0.0f && VectorTestNear(ahead.forward, V3(0.0f, 0.0f, 1.0f), 1e-6f));

	return output;
}

/*
 * CstrDsKeycode / CstrButton: the keys around the old misordering (springclean #135: PLUS and MINUS were listed
 * after ENTER) by name, and every key and button has a name of its own (no NULL from an entry left out).
 */
static struct test_Output InputNameTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const struct { enum dsKeycode key; const char *name; } pair[] =
    {
        { DS_ENTER, "DS_ENTER" }, { DS_F1, "DS_F1" }, { DS_F12, "DS_F12" }, { DS_TAB, "DS_TAB" },
        { DS_RIGHT, "DS_RIGHT" }, { DS_DELETE, "DS_DELETE" }, { DS_PLUS, "DS_PLUS" }, { DS_MINUS, "DS_MINUS" },
        { DS_HOME, "DS_HOME" }, { DS_0, "DS_0" }, { DS_A, "DS_A" }, { DS_Z, "DS_Z" }, { DS_NO_SYMBOL, "DS_NO_SYMBOL" },
    };
    for (u32 i = 0; i < sizeof(pair) / sizeof(pair[0]); ++i)
    {
        TEST_TRUE(CstrDsKeycode(pair[i].key) != NULL && strcmp(CstrDsKeycode(pair[i].key), pair[i].name) == 0);
    }

    for (u32 a = 0; a < DS_KEY_COUNT; ++a)
    {
        TEST_TRUE(CstrDsKeycode((enum dsKeycode) a) != NULL);
        for (u32 b = 0; b < a; ++b)
        {
            TEST_TRUE(strcmp(CstrDsKeycode((enum dsKeycode) a), CstrDsKeycode((enum dsKeycode) b)) != 0);
        }
    }
    for (u32 a = 0; a < MOUSE_BUTTON_COUNT; ++a)
    {
        TEST_TRUE(CstrButton((enum mouseButton) a) != NULL);
    }
    TEST_TRUE(strcmp(CstrButton(MOUSE_BUTTON_SCROLL), "MOUSE_BUTTON_SCROLL") == 0);

	return output;
}

#if __DS_PLATFORM__ == __DS_LINUX__

#include <unistd.h>
#include <fcntl.h>

#define FS_TEST_DIR "ds_filesystem_test"

/* remove what FilesystemTest creates (also the leftovers of an interrupted run); C library, test only */
static void FilesystemTestCleanup(void)
{
    const char *entry[] = { FS_TEST_DIR "/a.txt", FS_TEST_DIR "/dangling", FS_TEST_DIR "/link_file", FS_TEST_DIR "/link_dir",
        FS_TEST_DIR "/map.txt", FS_TEST_DIR "/sub" };
    for (u32 i = 0; i < sizeof(entry) / sizeof(entry[0]); ++i)
    {
        unlink(entry[i]);
        rmdir(entry[i]);
    }
    rmdir(FS_TEST_DIR);
}

/*
 * The file API in a scratch directory under the working directory: create (and refuse an existing name without
 * truncate), write, append, write at an offset, dump. Directories report FILE_DIRECTORY and refuse regular files
 * (FS_TYPE_INVALID, springclean #142); a listing with a dangling symbolic link succeeds and lists it as
 * FILE_UNRECOGNIZED (#141). A /sys file whose fstat size (a page) exceeds its contents dumps its contents (#140:
 * the read loop hung). CwdGet on an arena too small for the path returns the empty path (#143).
 */
static struct test_Output FilesystemTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };
    struct arena *mem = env->mem_1;

    FilesystemTestCleanup();
    struct file dir = FileNull();
    TEST_EQUAL(FS_SUCCESS, DirectoryTryCreateAtCwd(mem, &dir, FS_TEST_DIR));
    TEST_EQUAL(FILE_DIRECTORY, dir.type);

    struct file file = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryCreate(mem, &file, "a.txt", &dir, 0));
    TEST_EQUAL(FILE_REGULAR, file.type);
    TEST_EQUAL(5, FileWriteAppend(&file, (const u8 *) "hello", 5));
    TEST_EQUAL(6, FileWriteAppend(&file, (const u8 *) " world", 6));
    TEST_EQUAL(1, FileWriteOffset(&file, (const u8 *) "J", 1, 0));
    FileClose(&file);

    struct file again = FileNull();
    TEST_EQUAL(FS_ALREADY_EXISTS, FileTryCreate(mem, &again, "a.txt", &dir, 0));

    const struct dsBuffer dump = FileDump(mem, "a.txt", &dir);
    TEST_TRUE(dump.data != NULL && dump.size == 11 && memcmp(dump.data, "Jello world", 11) == 0);

    struct file not_dir = FileNull();
    TEST_EQUAL(FS_TYPE_INVALID, DirectoryTryOpen(mem, &not_dir, "a.txt", &dir));

    struct file sub = FileNull();
    TEST_EQUAL(FS_SUCCESS, DirectoryTryCreate(mem, &sub, "sub", &dir));
    TEST_EQUAL(FILE_DIRECTORY, sub.type);
    FileClose(&sub);

    /* springclean #173: FileTryOpen refuses a directory (DirectoryTryOpen opens those), read-only or writeable */
    struct file not_file = FileNull();
    TEST_EQUAL(FS_TYPE_INVALID, FileTryOpen(mem, &not_file, "sub", &dir, FILE_READ));
    TEST_EQUAL(FS_TYPE_INVALID, FileTryOpen(mem, &not_file, "sub", &dir, FILE_WRITE));
    TEST_EQUAL(FILE_HANDLE_INVALID, not_file.handle);

    TEST_EQUAL(0, symlinkat("does_not_exist", dir.handle, "dangling"));
    /* springclean #173: a link counts as its target */
    TEST_EQUAL(0, symlinkat("a.txt", dir.handle, "link_file"));
    TEST_EQUAL(0, symlinkat("sub", dir.handle, "link_dir"));

    ds_CPool(file) entries;
    ds_CPoolAlloc(NULL, entries, 8, GROWABLE);
    TEST_EQUAL(FS_SUCCESS, DirectoryPushEntries(mem, &entries, &dir));
    TEST_EQUAL(FILE_HANDLE_INVALID, dir.handle);
    u32 found = 0;
    for (u32 i = 0; i < entries.count; ++i)
    {
        const struct file *e = entries.buf + i;
        if (Utf8Equivalence(e->path, Utf8Inline("a.txt")))          { found |= 1; TEST_EQUAL(FILE_REGULAR, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("sub")))       { found |= 2; TEST_EQUAL(FILE_DIRECTORY, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("dangling")))  { found |= 4; TEST_EQUAL(FILE_UNRECOGNIZED, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("link_file"))) { found |= 8; TEST_EQUAL(FILE_REGULAR, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("link_dir")))  { found |= 16; TEST_EQUAL(FILE_DIRECTORY, e->type); }
    }
    ds_CPoolDealloc(entries);
    TEST_EQUAL(31, found);

    /* a pseudo-file: fstat says a page, read() ends after its few bytes */
    const char *pseudo = "/sys/devices/system/cpu/online";
    if (access(pseudo, R_OK) == 0)
    {
        const struct dsBuffer online = FileDumpAtCwd(mem, pseudo);
        TEST_TRUE(online.data != NULL && 0 < online.size && online.size < 4096);
    }

    struct arena small = ArenaAlloc(NULL, 64);
    TEST_TRUE(small.stack_ptr != NULL);
    const utf8 cwd_small = CwdGet(&small);
    ArenaFree(&small);
    TEST_EQUAL(0, cwd_small.size);
    const utf8 cwd = CwdGet(mem);
    TEST_TRUE(cwd.size > 0 && cwd.buf[0] == '/');

    /*
     * #209: a partial mapping at any offset, as on Windows (mmap itself needs a page-aligned one); a shared mapping
     * writes through, a private one does not; mapping past the end grows the file
     */
    TEST_EQUAL(FS_SUCCESS, DirectoryTryOpenAtCwd(mem, &dir, FS_TEST_DIR));
    struct file map_file = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryCreate(mem, &map_file, "map.txt", &dir, 0));
    TEST_EQUAL(10, FileWriteAppend(&map_file, (const u8 *) "0123456789", 10));
    u8 *shared = FileMemoryMapPartial(&map_file, 4, 3, FS_PROT_READ | FS_PROT_WRITE, FS_MAP_SHARED);
    TEST_TRUE(shared != NULL && memcmp(shared, "3456", 4) == 0);
    shared[0] = 'a';
    FileMemorySyncUnmap(shared, 4);
    u8 *copy = FileMemoryMapPartial(&map_file, 5, 5, FS_PROT_READ | FS_PROT_WRITE, FS_MAP_PRIVATE);
    TEST_TRUE(copy != NULL && memcmp(copy, "56789", 5) == 0);
    copy[0] = 'b';
    FileMemoryUnmap(copy, 5);
    const u8 *grown = FileMemoryMapPartial(&map_file, 8, 9, FS_PROT_READ, FS_MAP_PRIVATE);
    TEST_TRUE(grown != NULL && grown[0] == '9');
    FileMemoryUnmap((void *) grown, 8);
    FileClose(&map_file);
    const struct dsBuffer map_dump = FileDump(mem, "map.txt", &dir);
    TEST_TRUE(map_dump.size == 17 && memcmp(map_dump.data, "012a456789", 10) == 0);
    FileClose(&dir);

    FilesystemTestCleanup();

	return output;
}

#elif __DS_PLATFORM__ == __DS_WIN64__

#include <shlwapi.h>
#include <winioctl.h>

#define FS_TEST_DIR "ds_filesystem_test"
/* U+00E5 U+00E4 U+00F6 as UTF-8 and UTF-16, escaped: MSVC reads the source in the ANSI code page */
#define FS_TEST_NON_ASCII "\xc3\xa5\xc3\xa4\xc3\xb6"
#define FS_TEST_NON_ASCII_W L"\x00e5\x00e4\x00f6"
/* a file name longer than a 64-byte arena */
#define FS_TEST_LONG_NAME 150
/* an absolute path that fits MAX_PATH, while "\\?\" + it (GetFinalPathNameByHandleW's form) does not */
#define FS_TEST_LONG_PATH 257

/*
 * Write "\\?\" + the absolute path of a directory under FS_TEST_DIR whose absolute path is FS_TEST_LONG_PATH units
 * long and return the length of its name; 0 if the working directory is too long for one.
 */
static u32 FilesystemTestLongDir(WCHAR w_path[MAX_PATH + 8])
{
    WCHAR cwd[MAX_PATH];
    const u32 cwd_len = (u32) GetCurrentDirectoryW(MAX_PATH, cwd);
    const u32 used = cwd_len + (u32) sizeof("\\" FS_TEST_DIR "\\") - 1;
    if (cwd_len == 0 || MAX_PATH <= cwd_len || FS_TEST_LONG_PATH <= used || 255 < FS_TEST_LONG_PATH - used)
    {
        return 0;
    }

    const u32 name_len = FS_TEST_LONG_PATH - used;
    u32 n = 0;
    for (const WCHAR *c = L"\\\\?\\"; *c; ++c) { w_path[n++] = *c; }
    for (u32 i = 0; i < cwd_len; ++i) { w_path[n++] = cwd[i]; }
    for (const WCHAR *c = L"\\ds_filesystem_test\\"; *c; ++c) { w_path[n++] = *c; }
    for (u32 i = 0; i < name_len; ++i) { w_path[n++] = L'd'; }
    w_path[n] = L'\0';
    return name_len;
}

/*
 * A junction (a mount point, as mklink /J makes it) at link to the absolute directory target; no privilege needed.
 * The buffer is REPARSE_DATA_BUFFER's mount point form (a kernel header's): tag, data length, reserved, the names'
 * offsets and lengths in bytes, then the substitute name ("\??\" + target) and the print name, both terminated.
 */
static u32 FilesystemTestJunction(const WCHAR *link, const WCHAR *target)
{
    struct
    {
        DWORD tag;
        WORD data_length;
        WORD reserved;
        WORD substitute_offset;
        WORD substitute_length;
        WORD print_offset;
        WORD print_length;
        WCHAR names[2*MAX_PATH + 8];
    } r = { 0 };
    u32 target_len = 0;
    while (target[target_len]) { ++target_len; }
    if (MAX_PATH <= target_len)
    {
        return 0;
    }

    u32 n = 0;
    for (const WCHAR *c = L"\\??\\"; *c; ++c) { r.names[n++] = *c; }
    for (u32 i = 0; i < target_len; ++i) { r.names[n++] = target[i]; }
    const u32 substitute_len = n;
    r.names[n++] = L'\0';
    for (u32 i = 0; i < target_len; ++i) { r.names[n++] = target[i]; }
    r.names[n++] = L'\0';
    r.tag = IO_REPARSE_TAG_MOUNT_POINT;
    r.substitute_offset = 0;
    r.substitute_length = (WORD) (substitute_len * sizeof(WCHAR));
    r.print_offset = (WORD) ((substitute_len + 1) * sizeof(WCHAR));
    r.print_length = (WORD) (target_len * sizeof(WCHAR));
    r.data_length = (WORD) (4 * sizeof(WORD) + n * sizeof(WCHAR));

    if (!CreateDirectoryW(link, NULL))
    {
        return 0;
    }
    HANDLE h = CreateFileW(link, GENERIC_WRITE, 0, NULL, OPEN_EXISTING, FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT, NULL);
    if (h == INVALID_HANDLE_VALUE)
    {
        return 0;
    }
    DWORD returned;
    const BOOL ok = DeviceIoControl(h, FSCTL_SET_REPARSE_POINT, &r, 8 + r.data_length, NULL, 0, &returned, NULL);
    CloseHandle(h);
    return ok != 0;
}

/* remove what FilesystemTest creates (also the leftovers of an interrupted run); OS API, test only */
static void FilesystemTestCleanup(void)
{
    RemoveDirectoryW(L"ds_filesystem_test\\link_dir");
    RemoveDirectoryW(L"ds_filesystem_test\\link_gone");
    DeleteFileW(L"ds_filesystem_test\\link_file");

    WCHAR w_long_dir[MAX_PATH + 8];
    if (FilesystemTestLongDir(w_long_dir)) { RemoveDirectoryW(w_long_dir); }

    WCHAR long_file[sizeof("ds_filesystem_test\\sub\\") + FS_TEST_LONG_NAME];
    u32 n = 0;
    for (const WCHAR *c = L"ds_filesystem_test\\sub\\"; *c; ++c) { long_file[n++] = *c; }
    for (u32 i = 0; i < FS_TEST_LONG_NAME; ++i) { long_file[n++] = L'l'; }
    long_file[n] = L'\0';
    DeleteFileW(long_file);

    DeleteFileW(L"ds_filesystem_test\\a.txt");
    DeleteFileW(L"ds_filesystem_test\\empty.txt");
    DeleteFileW(L"ds_filesystem_test\\map.txt");
    RemoveDirectoryW(L"ds_filesystem_test\\dangling");
    DeleteFileW(L"ds_filesystem_test\\dangling");
    RemoveDirectoryW(L"ds_filesystem_test\\sub");
    RemoveDirectoryW(L"ds_filesystem_test\\" FS_TEST_NON_ASCII_W);
    RemoveDirectoryW(L"ds_filesystem_test");
}

/*
 * The Windows twin of the Linux FilesystemTest, plus UTF-8 names: a non-ASCII directory name round-trips through
 * DirectoryTryCreate and DirectoryPushEntries. A dangling symbolic link (only if this account may create one:
 * developer mode or admin) is listed as FILE_UNRECOGNIZED. Checks for a springclean finding name it.
 */
static struct test_Output FilesystemTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };
    struct arena *mem = env->mem_1;

    FilesystemTestCleanup();
    struct file dir = FileNull();
    TEST_EQUAL(FS_SUCCESS, DirectoryTryCreateAtCwd(mem, &dir, FS_TEST_DIR));
    TEST_EQUAL(FILE_DIRECTORY, dir.type);

    struct file file = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryCreate(mem, &file, "a.txt", &dir, 0));
    TEST_EQUAL(FILE_REGULAR, file.type);
    TEST_EQUAL(5, FileWriteAppend(&file, (const u8 *) "hello", 5));
    TEST_EQUAL(6, FileWriteAppend(&file, (const u8 *) " world", 6));
    TEST_EQUAL(1, FileWriteOffset(&file, (const u8 *) "J", 1, 0));
    FileClose(&file);

    struct file again = FileNull();
    TEST_EQUAL(FS_ALREADY_EXISTS, FileTryCreate(mem, &again, "a.txt", &dir, 0));

    const struct dsBuffer dump = FileDump(mem, "a.txt", &dir);
    TEST_TRUE(dump.data != NULL && dump.size == 11 && memcmp(dump.data, "Jello world", 11) == 0);

    /* #173: a closed file is FileNull: no handle, type or path */
    TEST_TRUE(file.handle == FILE_HANDLE_INVALID && file.type == FILE_NONE && file.path.size == 0);

    /* #166: an empty file dumps as the empty buffer, mem unchanged (no path copy left on it) */
    struct file empty = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryCreate(mem, &empty, "empty.txt", &dir, 0));
    FileClose(&empty);
    const u64 mem_left_empty = mem->mem_left;
    const struct dsBuffer dump_empty = FileDump(mem, "empty.txt", &dir);
    TEST_TRUE(dump_empty.data == NULL && dump_empty.size == 0 && mem->mem_left == mem_left_empty);

    /* #167: a file open for writing can be dumped and opened for writing again, as on Linux */
    struct file writer = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryOpen(mem, &writer, "a.txt", &dir, FILE_WRITE));
    const struct dsBuffer dump_open = FileDump(mem, "a.txt", &dir);
    struct file writer_2 = FileNull();
    const enum fsError writer_2_err = FileTryOpen(mem, &writer_2, "a.txt", &dir, FILE_WRITE);
    if (writer_2.handle != FILE_HANDLE_INVALID) { FileClose(&writer_2); }
    FileClose(&writer);
    TEST_TRUE(dump_open.size == 11 && memcmp(dump_open.data, "Jello world", 11) == 0);
    TEST_EQUAL(FS_SUCCESS, writer_2_err);

    /*
     * #172: a write-only shared mapping writes to the file, a private one does not (copy-on-write); an offset need
     * not be aligned; mapping past the end grows the file, also read-only and private; no execute, no none
     */
    struct file map_file = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryCreate(mem, &map_file, "map.txt", &dir, 0));
    TEST_EQUAL(10, FileWriteAppend(&map_file, (const u8 *) "0123456789", 10));
    u64 map_size = 0;
    u8 *shared = FileMemoryMap(&map_size, &map_file, FS_PROT_WRITE, FS_MAP_SHARED);
    TEST_TRUE(shared != NULL && map_size == 10);
    shared[0] = 'a';
    FileMemoryUnmap(shared, map_size);
    u8 *copy = FileMemoryMapPartial(&map_file, 10, 0, FS_PROT_READ | FS_PROT_WRITE, FS_MAP_PRIVATE);
    TEST_TRUE(copy != NULL && copy[0] == 'a');
    copy[1] = 'b';
    FileMemoryUnmap(copy, 10);
    const u8 *unaligned = FileMemoryMapPartial(&map_file, 4, 3, FS_PROT_READ, FS_MAP_SHARED);
    TEST_TRUE(unaligned != NULL && memcmp(unaligned, "3456", 4) == 0);
    FileMemoryUnmap((void *) unaligned, 4);
    const u8 *grown = FileMemoryMapPartial(&map_file, 16, 0, FS_PROT_READ, FS_MAP_PRIVATE);
    TEST_TRUE(grown != NULL);
    FileMemoryUnmap((void *) grown, 16);
    TEST_TRUE(FileMemoryMap(&map_size, &map_file, FS_PROT_READ | FS_PROT_EXECUTE, FS_MAP_SHARED) == NULL);
    TEST_TRUE(FileMemoryMap(&map_size, &map_file, FS_PROT_NONE, FS_MAP_SHARED) == NULL);
    FileClose(&map_file);
    const struct dsBuffer map_dump = FileDump(mem, "map.txt", &dir);
    TEST_TRUE(map_dump.size == 16 && memcmp(map_dump.data, "a123456789", 10) == 0);

    /* #163: a regular file is no directory */
    struct file not_dir = FileNull();
    const enum fsError not_dir_err = DirectoryTryOpen(mem, &not_dir, "a.txt", &dir);
    if (not_dir.handle != FILE_HANDLE_INVALID) { FileClose(&not_dir); }
    TEST_EQUAL(FS_TYPE_INVALID, not_dir_err);

    struct file sub = FileNull();
    TEST_EQUAL(FS_SUCCESS, DirectoryTryCreate(mem, &sub, "sub", &dir));
    TEST_EQUAL(FILE_DIRECTORY, sub.type);

    /* #168: a listing out of memory is FS_BUFFER_TO_SMALL, the directory closed, entries and mem as before */
    char long_name[FS_TEST_LONG_NAME + 1];
    memset(long_name, 'l', FS_TEST_LONG_NAME);
    long_name[FS_TEST_LONG_NAME] = '\0';
    struct file long_file = FileNull();
    TEST_EQUAL(FS_SUCCESS, FileTryCreate(mem, &long_file, long_name, &sub, 0));
    FileClose(&long_file);
    struct arena tiny_list = ArenaAlloc(NULL, 64);
    TEST_TRUE(tiny_list.stack_ptr != NULL);
    const u64 tiny_list_left = tiny_list.mem_left;
    ds_CPool(file) few;
    ds_CPoolAlloc(NULL, few, 8, GROWABLE);
    const enum fsError few_err = DirectoryPushEntries(&tiny_list, &few, &sub);
    const u32 few_count = few.count;
    const u64 tiny_list_after = tiny_list.mem_left;
    ds_CPoolDealloc(few);
    ArenaFree(&tiny_list);
    TEST_EQUAL(FS_BUFFER_TO_SMALL, few_err);
    TEST_TRUE(sub.handle == FILE_HANDLE_INVALID && few_count == 0 && tiny_list_after == tiny_list_left);

    /* #173: FileTryOpen refuses a directory (DirectoryTryOpen opens those), read-only or writeable */
    struct file not_file = FileNull();
    TEST_EQUAL(FS_TYPE_INVALID, FileTryOpen(mem, &not_file, "sub", &dir, FILE_READ));
    TEST_EQUAL(FS_TYPE_INVALID, FileTryOpen(mem, &not_file, "sub", &dir, FILE_WRITE));
    TEST_EQUAL(FILE_HANDLE_INVALID, not_file.handle);

    struct file non_ascii = FileNull();
    TEST_EQUAL(FS_SUCCESS, DirectoryTryCreate(mem, &non_ascii, FS_TEST_NON_ASCII, &dir));
    FileClose(&non_ascii);

    const u32 have_link = CreateSymbolicLinkW(L"ds_filesystem_test\\dangling", L"does_not_exist",
            SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE) != 0;

    /* #173 (4): a link counts as its target, a dangling link as FILE_UNRECOGNIZED (junctions need no privilege) */
    WCHAR w_sub[MAX_PATH];
    WCHAR w_gone[MAX_PATH];
    TEST_TRUE(GetFullPathNameW(L"ds_filesystem_test\\sub", MAX_PATH, w_sub, NULL) != 0);
    TEST_TRUE(GetFullPathNameW(L"ds_filesystem_test\\gone", MAX_PATH, w_gone, NULL) != 0);
    TEST_TRUE(FilesystemTestJunction(L"ds_filesystem_test\\link_dir", w_sub));
    TEST_TRUE(FilesystemTestJunction(L"ds_filesystem_test\\link_gone", w_gone));
    const u32 have_file_link = CreateSymbolicLinkW(L"ds_filesystem_test\\link_file", L"a.txt",
            SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE) != 0;

    const utf8 non_ascii_name = { .buf = (u8 *) FS_TEST_NON_ASCII, .size = sizeof(FS_TEST_NON_ASCII) - 1, .len = 3 };
    ds_CPool(file) entries;
    ds_CPoolAlloc(NULL, entries, 8, GROWABLE);
    TEST_EQUAL(FS_SUCCESS, DirectoryPushEntries(mem, &entries, &dir));
    TEST_EQUAL(FILE_HANDLE_INVALID, dir.handle);
    u32 found = 0;
    for (u32 i = 0; i < entries.count; ++i)
    {
        const struct file *e = entries.buf + i;
        if (Utf8Equivalence(e->path, Utf8Inline("a.txt")))                  { found |= 1; TEST_EQUAL(FILE_REGULAR, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("sub")))               { found |= 2; TEST_EQUAL(FILE_DIRECTORY, e->type); }
        else if (Utf8Equivalence(e->path, non_ascii_name))                 { found |= 4; TEST_EQUAL(FILE_DIRECTORY, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("dangling")))          { found |= 8; TEST_EQUAL(FILE_UNRECOGNIZED, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("link_dir")))          { found |= 16; TEST_EQUAL(FILE_DIRECTORY, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("link_gone")))         { found |= 32; TEST_EQUAL(FILE_UNRECOGNIZED, e->type); }
        else if (Utf8Equivalence(e->path, Utf8Inline("link_file")))         { found |= 64; TEST_EQUAL(FILE_REGULAR, e->type); }
    }
    ds_CPoolDealloc(entries);
    TEST_EQUAL(7u + 16u + 32u + ((have_link) ? 8u : 0u) + ((have_file_link) ? 64u : 0u), found);

    /* #173 (4): FileStatusPath follows a link, a dangling one fails; a directory opened through a link is the target */
    struct file dir_again = FileNull();
    TEST_EQUAL(FS_SUCCESS, DirectoryTryOpenAtCwd(mem, &dir_again, FS_TEST_DIR));
    file_status link_status;
    const enum fsError link_err = FileStatusPath(&link_status, "link_dir", &dir_again);
    const u32 link_is_dir = (link_err == FS_SUCCESS) && FileStatusGetType(&link_status) == FILE_DIRECTORY;
    const enum fsError gone_err = FileStatusPath(&link_status, "link_gone", &dir_again);
    struct file through = FileNull();
    const enum fsError through_err = DirectoryTryOpen(mem, &through, "link_dir", &dir_again);
    file_status through_status;
    const u32 through_is_dir = (through_err == FS_SUCCESS) && FileStatusFile(&through_status, &through) == FS_SUCCESS
            && FileStatusGetType(&through_status) == FILE_DIRECTORY;
    if (through.handle != FILE_HANDLE_INVALID) { FileClose(&through); }
    FileClose(&dir_again);
    TEST_TRUE(link_is_dir);
    TEST_EQUAL(FS_ERROR_UNSPECIFIED, gone_err);
    TEST_TRUE(through_is_dir);

    /*
     * #170: the final path of a directory doesn't fit MAX_PATH ("\\?\" + its 257 units): nothing is joined to it
     * (FS_PATH_INVALID); its status is read through its handle, no path needed (#173)
     */
    WCHAR w_long_dir[MAX_PATH + 8];
    const u32 long_dir_len = FilesystemTestLongDir(w_long_dir);
    if (long_dir_len)
    {
        TEST_TRUE(CreateDirectoryW(w_long_dir, NULL) != 0);
        char long_dir[MAX_PATH] = FS_TEST_DIR "\\";
        const u32 long_dir_prefix = sizeof(FS_TEST_DIR "\\") - 1;
        memset(long_dir + long_dir_prefix, 'd', long_dir_len);
        long_dir[long_dir_prefix + long_dir_len] = '\0';
        struct file deep = FileNull();
        TEST_EQUAL(FS_SUCCESS, DirectoryTryOpenAtCwd(mem, &deep, long_dir));
        struct file in_deep = FileNull();
        const enum fsError in_deep_err = FileTryCreate(mem, &in_deep, "x", &deep, 0);
        if (in_deep.handle != FILE_HANDLE_INVALID) { FileClose(&in_deep); }
        file_status deep_status;
        const enum fsError deep_status_err = FileStatusFile(&deep_status, &deep);
        FileClose(&deep);
        TEST_EQUAL(FS_PATH_INVALID, in_deep_err);
        TEST_TRUE(deep_status_err == FS_SUCCESS && FileStatusGetType(&deep_status) == FILE_DIRECTORY);
    }

    struct arena tiny = ArenaAlloc(NULL, 4);
    TEST_TRUE(tiny.stack_ptr != NULL);
    const utf8 cwd_small = CwdGet(&tiny);
    ArenaFree(&tiny);
    TEST_EQUAL(0, cwd_small.size);
    const utf8 cwd = CwdGet(mem);
    TEST_TRUE(cwd.size > 0 && !PathIsRelativeA(CstrUtf8(mem, cwd)));

    /* #164: the process cwd inside the non-ASCII directory, CwdGet returns it in UTF-8 */
    WCHAR w_cwd[MAX_PATH];
    TEST_TRUE(GetCurrentDirectoryW(MAX_PATH, w_cwd) != 0);
    TEST_TRUE(SetCurrentDirectoryW(L"ds_filesystem_test\\" FS_TEST_NON_ASCII_W) != 0);
    const utf8 cwd_non_ascii = CwdGet(mem);
    SetCurrentDirectoryW(w_cwd);
    const u32 suffix = sizeof(FS_TEST_NON_ASCII) - 1;
    TEST_TRUE(cwd_non_ascii.size >= suffix
            && memcmp(cwd_non_ascii.buf + cwd_non_ascii.size - suffix, FS_TEST_NON_ASCII, suffix) == 0);

    /* #165: CwdSet into the non-ASCII directory succeeds; on a regular file it fails and keeps the cwd */
    const struct file cwd_before = g_sys_env->cwd;
    const enum fsError cwd_dir_err = CwdSet(mem, FS_TEST_DIR "\\" FS_TEST_NON_ASCII);
    const struct file cwd_dir = g_sys_env->cwd;
    if (cwd_dir.handle != cwd_before.handle && cwd_dir.handle != FILE_HANDLE_INVALID) { CloseHandle(cwd_dir.handle); }
    g_sys_env->cwd = cwd_before;
    SetCurrentDirectoryW(w_cwd);
    TEST_EQUAL(FS_SUCCESS, cwd_dir_err);
    TEST_TRUE(cwd_dir.path.size >= suffix
            && memcmp(cwd_dir.path.buf + cwd_dir.path.size - suffix, FS_TEST_NON_ASCII, suffix) == 0);

    const enum fsError cwd_file_err = CwdSet(mem, FS_TEST_DIR "\\a.txt");
    const struct file cwd_file = g_sys_env->cwd;
    if (cwd_file.handle != cwd_before.handle && cwd_file.handle != FILE_HANDLE_INVALID) { CloseHandle(cwd_file.handle); }
    g_sys_env->cwd = cwd_before;
    SetCurrentDirectoryW(w_cwd);
    TEST_EQUAL(FS_PATH_INVALID, cwd_file_err);
    TEST_TRUE(cwd_file.handle == cwd_before.handle && cwd_file.type == FILE_DIRECTORY);

    /* #171: a path of exactly MAX_PATH units (its terminator went past the buffer) and the empty path are relative */
    u8 max_path[MAX_PATH];
    memset(max_path, 'a', MAX_PATH);
    TEST_EQUAL(1, Utf8PathRelativeCheck((utf8) { .buf = max_path, .size = MAX_PATH, .len = MAX_PATH }));
    TEST_EQUAL(1, Utf8PathRelativeCheck(Utf8Empty()));
    TEST_EQUAL(0, Utf8PathRelativeCheck(Utf8Inline("C:\\x")));

    FilesystemTestCleanup();

	return output;
}

#endif

/*
 * Without a root window, ds_WindowLookup finds nothing and ds_DeallocTaggedWindows frees nothing, neither
 * walking the hierarchy from HI_NULL. The editor's root window (if any) is hidden during the calls.
 */
static struct test_Output WindowNoRootTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const i32 root = g_process_root_window;
    g_process_root_window = HI_NULL;
    const struct slot slot = ds_WindowLookup(0);
    ds_DeallocTaggedWindows();
    const i32 root_after = g_process_root_window;
    g_process_root_window = root;

    TEST_EQUAL(U32_MAX, slot.index);
    TEST_TRUE(slot.address == NULL);
    TEST_EQUAL(HI_NULL, root_after);

	return output;
}

#ifdef DS_PERFORMANCE_MEASUREMENT_API
/*
PerfBegin / PerfEnd on a block of known cost: 1000 steps of x = x * x + c, a dependent chain of one
imul (3 cycles) and one add (1 cycle) per step, so ~4000 core cycles; the minimum over many samples, minus the
pair's overhead, must be 3-6 cycles per step on PerfCycles (an exact, user-only counter), and the wall clock's
ticks per cycle must lie in the core clock's range (TSC / core: 0.3 .. 3). Without PerfCycles only the wall
clock is checked, against the cycle range scaled by that ratio. Numbers printed for the record.
*/
static u64 g_perf_block_sink;

static struct test_Output PerfBlockTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

	const u32 steps = 1000;
	const u32 samples = 4096;
	u64 ticks = U64_MAX;
	u64 cycles = U64_MAX;
	for (u32 i = 0; i < samples; ++i)
	{
		/* input loaded and result stored inside the block: the pair only orders memory operations, so a
		 * register-only chain would be hoisted out of it (it was) */
		g_perf_block_sink = RngU64() | 1;
		const struct PerfStamp begin = PerfBegin();
		u64 x = g_perf_block_sink;
		for (u32 k = 0; k < steps; ++k)
		{
			x = x * x + 0x9E3779B97F4A7C15ull;
		}
		g_perf_block_sink = x;
		const struct PerfStamp d = PerfEnd(begin);
		ticks = (d.ticks < ticks) ? d.ticks : ticks;
		cycles = (d.cycles < cycles) ? d.cycles : cycles;
	}

	fprintf(stdout, "\t%s: empty pair %llu ticks, %llu cycles; %u-step chain min %llu ticks, %llu cycles, before subtracting (PerfCycles %s)\n", __func__,
		(unsigned long long) g_perf_overhead_ticks, (unsigned long long) g_perf_overhead_cycles,
		steps, (unsigned long long) ticks, (unsigned long long) cycles, PerfCyclesThreadAvailable() ? "available" : "unavailable");

	TEST_NOT_ZERO(g_perf_overhead_ticks);
	TEST_NOT_ZERO(ticks > g_perf_overhead_ticks);
	ticks -= g_perf_overhead_ticks;

	if (PerfCyclesThreadAvailable())
	{
		TEST_NOT_ZERO(g_perf_overhead_cycles);
		TEST_NOT_ZERO(cycles > g_perf_overhead_cycles);
		cycles -= g_perf_overhead_cycles;
		TEST_NOT_ZERO(3 * steps <= cycles && cycles <= 6 * steps);
		TEST_NOT_ZERO(3 * ticks >= cycles && ticks <= 3 * cycles);
	}
	else
	{
		TEST_NOT_ZERO(steps <= ticks && ticks <= 18 * steps);
	}

	return output;
}
#endif

/*
 * springclean windows_backlog #58: Utf8SystemErrorCodeStringBuffered gives valid UTF-8, len its codepoint count and
 * no trailing newline, for every code the system has a message for (Windows 0 .. 15999, Linux and web 0 .. 255);
 * a text that doesn't fit the buffer is empty. On an English-only Windows the messages are ASCII, so the encoding
 * part can only fail where other languages are installed.
 */
static struct test_Output SystemErrorStringTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

#if __DS_PLATFORM__ == __DS_WIN64__
    const u32 code_count = 16000;
#else
    const u32 code_count = 256;
#endif
    u8 buf[ERROR_BUFSIZE];
    u32 with_text = 0;
    for (u32 code = 0; code < code_count; ++code)
    {
        const utf8 str = Utf8SystemErrorCodeStringBuffered(buf, ERROR_BUFSIZE, code);
        if (str.size == 0)
        {
            continue;
        }

        with_text += 1;
        u32 len = 0;
        u32 valid = 1;
        for (u32 offset = 0; offset < str.size; ++len)
        {
            valid = valid && Utf8ReadCodepoint(&offset, &str, offset) != UTF8_BAD_CODEPOINT;
        }
        TEST_TRUE(valid && len == str.len && str.buf[str.size - 1] != '\n' && str.buf[str.size - 1] != '\r');
    }
    TEST_TRUE(with_text > 0);

    /* code 2 (ENOENT, ERROR_FILE_NOT_FOUND) has a text longer than 4 bytes */
    u8 tiny_buf[4];
    TEST_EQUAL(0, Utf8SystemErrorCodeStringBuffered(tiny_buf, sizeof(tiny_buf), 2).size);

	return output;
}

static struct test_Output (*base_tests[])(struct test_Environment *) =
{
#ifdef DS_PERFORMANCE_MEASUREMENT_API
    PerfBlockTest,
#endif
    TypesTest,
    IntegerMinMaxClampTest,
    FloatTest,
    SimdTest,
    VectorTest,
    QuaternionTest,
    MatrixTest,
    TransformTest,
    PoseTest,
    LerpTest,
    CameraTest,
    InputNameTest,
#if __DS_PLATFORM__ == __DS_LINUX__ || __DS_PLATFORM__ == __DS_WIN64__
    FilesystemTest,
#endif
    SystemErrorStringTest,
    BitCountTest,
    OverflowTest,
    AtomicSingleThreadTest,
    TicketFactoryTest,
    SemaphoreTest,
    WindowNoRootTest,
};

struct suite_Correctness m_base_suite =
{
	.id = "base",
	.unit_test = base_tests,
	.unit_test_count = sizeof(base_tests) / sizeof(base_tests[0]),
};

struct suite_Correctness *base_correctness_suite = &m_base_suite;
