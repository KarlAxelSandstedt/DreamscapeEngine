/*
==========================================================================
    Copyright (C) 2026 Axel Sandstedt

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
#include <errno.h>
#include "ds_test.h"
#include "ds_socket.h"
#include "ds_random.h"

static struct test_Output SocketOpenCloseTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    /* port 0: the system picks one, and the socket reports it */
    struct ds_Socket a;
    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_NOT_EQUAL(0, a.port);
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));
    TEST_NOT_EQUAL(0, b.port);
    TEST_NOT_EQUAL(a.port, b.port);

    ds_SocketClose(&a);
    ds_SocketClose(&b);

    return output;
}

static struct test_Output SocketPortInUseTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    const u16 port = a.port;

    TEST_EQUAL(DS_SOCKET_ADDRESS_IN_USE, ds_SocketTryOpen(&b, port));

    /* a closed socket gives its port back */
    ds_SocketClose(&a);
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, port));
    TEST_EQUAL(port, b.port);

    ds_SocketClose(&b);

    return output;
}

/* the OS takes a datagram for this machine's own address, of either IP version; arrival is not checked here */
static struct test_Output SocketSendTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));

    /* ::1 and ::ffff:127.0.0.1 */
    const struct ds_SocketAddress loopback_6 = { .ip = { [15] = 1 }, .port = b.port };
    const struct ds_SocketAddress loopback_4 =
    {
        .ip = { [10] = 0xff, [11] = 0xff, [12] = 127, [15] = 1 },
        .port = b.port,
    };

    u8 datagram[DS_DATAGRAM_SIZE_MAX] = { 0 };
    TEST_EQUAL(1, ds_SocketTrySend(&a, &loopback_6, datagram, 1));
    TEST_EQUAL(1, ds_SocketTrySend(&a, &loopback_4, datagram, 1));
    TEST_EQUAL(1, ds_SocketTrySend(&a, &loopback_6, datagram, DS_DATAGRAM_SIZE_MAX));
    TEST_EQUAL(1, ds_SocketTrySend(&a, &loopback_4, datagram, DS_DATAGRAM_SIZE_MAX));

    ds_SocketClose(&a);
    ds_SocketClose(&b);

    return output;
}

/* loopback delivery need not be finished when the send call returns: poll for a bounded while */
static enum ds_SocketError SocketTestReceive(struct ds_SocketAddress *src, u8 *buf, u32 *size, const struct ds_Socket *sock)
{
    enum ds_SocketError err = ds_SocketTryReceive(src, buf, size, sock);
    for (u32 i = 0; i < 100000 && err == DS_SOCKET_EMPTY; ++i)
    {
        ds_ThreadYield();
        err = ds_SocketTryReceive(src, buf, size, sock);
    }

    return err;
}

/* a datagram of 1 byte over IPv6 and one of the limit over mapped IPv4 arrive whole, with their sender */
static struct test_Output SocketReceiveTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));

    /* ::1 and ::ffff:127.0.0.1 */
    const struct ds_SocketAddress loopback_6 = { .ip = { [15] = 1 }, .port = b.port };
    const struct ds_SocketAddress loopback_4 =
    {
        .ip = { [10] = 0xff, [11] = 0xff, [12] = 127, [15] = 1 },
        .port = b.port,
    };

    u8 sent[DS_DATAGRAM_SIZE_MAX];
    for (u32 i = 0; i < DS_DATAGRAM_SIZE_MAX; ++i)
    {
        sent[i] = (u8) (7*i + 1);
    }

    u8 received[DS_DATAGRAM_SIZE_MAX] = { 0 };
    struct ds_SocketAddress src = { 0 };
    u32 size = U32_MAX;
    TEST_EQUAL(DS_SOCKET_EMPTY, ds_SocketTryReceive(&src, received, &size, &b));
    TEST_EQUAL(0, size);

    TEST_EQUAL(1, ds_SocketTrySend(&a, &loopback_6, sent, 1));
    TEST_EQUAL(DS_SOCKET_SUCCESS, SocketTestReceive(&src, received, &size, &b));
    TEST_EQUAL(1, size);
    TEST_EQUAL(sent[0], received[0]);
    TEST_EQUAL(a.port, src.port);
    TEST_EQUAL(0, memcmp(loopback_6.ip, src.ip, sizeof(src.ip)));

    TEST_EQUAL(1, ds_SocketTrySend(&a, &loopback_4, sent, DS_DATAGRAM_SIZE_MAX));
    TEST_EQUAL(DS_SOCKET_SUCCESS, SocketTestReceive(&src, received, &size, &b));
    TEST_EQUAL(DS_DATAGRAM_SIZE_MAX, size);
    TEST_EQUAL(0, memcmp(sent, received, DS_DATAGRAM_SIZE_MAX));
    TEST_EQUAL(a.port, src.port);
    TEST_EQUAL(0, memcmp(loopback_4.ip, src.ip, sizeof(src.ip)));

    TEST_EQUAL(DS_SOCKET_EMPTY, ds_SocketTryReceive(&src, received, &size, &b));
    TEST_EQUAL(0, size);

    ds_SocketClose(&a);
    ds_SocketClose(&b);

    return output;
}

struct socketTextCase
{
    utf8 text;
    utf8 canonical;
};

/* text to address and back: the forms taken, the one form written, and the text refused */
static struct test_Output SocketAddressTextTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const struct socketTextCase taken[] =
    {
        { .text = Utf8Inline("192.168.1.20:27015"), .canonical = Utf8Inline("192.168.1.20:27015") },
        { .text = Utf8Inline("0.0.0.0:0"), .canonical = Utf8Inline("0.0.0.0:0") },
        { .text = Utf8Inline("255.255.255.255:65535"), .canonical = Utf8Inline("255.255.255.255:65535") },
        { .text = Utf8Inline("[2001:db8::1]:27015"), .canonical = Utf8Inline("[2001:db8::1]:27015") },
        { .text = Utf8Inline("[::]:0"), .canonical = Utf8Inline("[::]:0") },
        { .text = Utf8Inline("[::1]:65535"), .canonical = Utf8Inline("[::1]:65535") },
        { .text = Utf8Inline("[1::]:1"), .canonical = Utf8Inline("[1::]:1") },
        { .text = Utf8Inline("[1:2:3:4:5:6:7:8]:80"), .canonical = Utf8Inline("[1:2:3:4:5:6:7:8]:80") },
        { .text = Utf8Inline("[2001:DB8::1]:80"), .canonical = Utf8Inline("[2001:db8::1]:80") },
        { .text = Utf8Inline("[0:0:0:0:0:0:0:1]:80"), .canonical = Utf8Inline("[::1]:80") },
        {
            .text = Utf8Inline("[0001:0002:0003:0004:0005:0006:0007:0008]:8"),
            .canonical = Utf8Inline("[1:2:3:4:5:6:7:8]:8"),
        },
        /* a single zero group is written out; the longest run is shortened, the first one on a tie */
        { .text = Utf8Inline("[1:0:2:3:4:5:6:7]:80"), .canonical = Utf8Inline("[1:0:2:3:4:5:6:7]:80") },
        { .text = Utf8Inline("[1:0:0:2:0:0:0:3]:80"), .canonical = Utf8Inline("[1:0:0:2::3]:80") },
        { .text = Utf8Inline("[1:0:0:2:3:0:0:4]:1"), .canonical = Utf8Inline("[1::2:3:0:0:4]:1") },
        /* "::" may stand for one group when read */
        { .text = Utf8Inline("[1:2:3:4:5:6:7::]:9"), .canonical = Utf8Inline("[1:2:3:4:5:6:7:0]:9") },
        { .text = Utf8Inline("[::2:3:4:5:6:7:8]:9"), .canonical = Utf8Inline("[0:2:3:4:5:6:7:8]:9") },
        /* a mapped address is written as IPv4 */
        { .text = Utf8Inline("[::ffff:c0a8:114]:27015"), .canonical = Utf8Inline("192.168.1.20:27015") },
        {
            .text = Utf8Inline("[ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff]:65535"),
            .canonical = Utf8Inline("[ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff]:65535"),
        },
    };

    for (u32 i = 0; i < sizeof(taken) / sizeof(taken[0]); ++i)
    {
        struct ds_SocketAddress address = { 0 };
        TEST_EQUAL(1, ds_SocketAddressTryParse(&address, taken[i].text));

        u8 buf[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX];
        const utf8 written = ds_SocketAddressUtf8Buffered(buf, &address);
        TEST_EQUAL(1, Utf8Equivalence(taken[i].canonical, written));

        struct ds_SocketAddress again = { 0 };
        TEST_EQUAL(1, ds_SocketAddressTryParse(&again, written));
        TEST_EQUAL(0, memcmp(address.ip, again.ip, sizeof(address.ip)));
        TEST_EQUAL(address.port, again.port);
    }

    struct ds_SocketAddress address = { 0 };
    const u8 mapped[16] = { [10] = 0xff, [11] = 0xff, [12] = 192, [13] = 168, [14] = 1, [15] = 20 };
    TEST_EQUAL(1, ds_SocketAddressTryParse(&address, Utf8Inline("192.168.1.20:27015")));
    TEST_EQUAL(0, memcmp(mapped, address.ip, sizeof(mapped)));
    TEST_EQUAL(27015, address.port);

    const u8 documentation[16] = { [0] = 0x20, [1] = 0x01, [2] = 0x0d, [3] = 0xb8, [15] = 0x01 };
    TEST_EQUAL(1, ds_SocketAddressTryParse(&address, Utf8Inline("[2001:db8::1]:27015")));
    TEST_EQUAL(0, memcmp(documentation, address.ip, sizeof(documentation)));
    TEST_EQUAL(27015, address.port);

    /* the longest text fills the buffer exactly */
    u8 buf[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX];
    TEST_EQUAL(1, ds_SocketAddressTryParse(&address, Utf8Inline("[ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff]:65535")));
    TEST_EQUAL(DS_SOCKET_ADDRESS_UTF8_SIZE_MAX, ds_SocketAddressUtf8Buffered(buf, &address).size);

    const utf8 refused[] =
    {
        Utf8Inline(""), Utf8Inline(":"), Utf8Inline("1.2.3.4"), Utf8Inline("1.2.3.4:"), Utf8Inline("1.2.3:80"),
        Utf8Inline("1.2.3.4.5:80"), Utf8Inline("256.1.1.1:80"), Utf8Inline("01.2.3.4:80"), Utf8Inline("1..3.4:80"),
        Utf8Inline("a.b.c.d:80"), Utf8Inline("-1.2.3.4:80"), Utf8Inline(" 1.2.3.4:80"), Utf8Inline("1.2.3.4:80 "),
        Utf8Inline("1.2.3.4:80x"), Utf8Inline("1.2.3.4:080"), Utf8Inline("1.2.3.4:65536"), Utf8Inline("1.2.3.4:123456"),
        Utf8Inline("[::1]"), Utf8Inline("[::1]80"), Utf8Inline("[::1]:"), Utf8Inline("[::1"), Utf8Inline("::1:80"),
        Utf8Inline("[]:80"), Utf8Inline("[:::]:80"), Utf8Inline("[1::2::3]:80"), Utf8Inline("[1:]:80"),
        Utf8Inline("[:1]:80"), Utf8Inline("[1:2:3:4:5:6:7]:80"), Utf8Inline("[1:2:3:4:5:6:7:8:9]:80"),
        Utf8Inline("[1:2:3:4:5:6:7:8::]:80"), Utf8Inline("[::1:2:3:4:5:6:7:8]:80"), Utf8Inline("[12345::]:80"),
        Utf8Inline("[g::]:80"), Utf8Inline("[::ffff:1.2.3.4]:80"), Utf8Inline("[::1%eth0]:80"), Utf8Inline("[::1] :80"),
        Utf8Inline("[::1]:080"), Utf8Inline("[::1]:65536"),
    };

    /* refused text leaves the address as it was */
    for (u32 i = 0; i < sizeof(refused) / sizeof(refused[0]); ++i)
    {
        struct ds_SocketAddress untouched = { .ip = { [0] = 0xaa, [15] = 0xbb }, .port = 0xcccc };
        TEST_EQUAL(0, ds_SocketAddressTryParse(&untouched, refused[i]));
        TEST_EQUAL(0xaa, untouched.ip[0]);
        TEST_EQUAL(0xbb, untouched.ip[15]);
        TEST_EQUAL(0xcccc, untouched.port);
    }

    return output;
}

/*
 * Address text fuzz (fixed seed): a random address written and read back is the same address. The text with one
 * byte replaced, a byte inserted or its end cut off never asserts; if it is taken, the address it gives is
 * written and read back as itself, and if it is refused the address is as before.
 */
static struct test_Output SocketAddressTextFuzzTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const char *alphabet = "0123456789abcdefABCDEF:.[]% g";
    const u64 alphabet_last = 28;

    struct rng rng;
    RngLocalInit(&rng, 0x50c4e7add7e55);
    for (u32 n = 0; n < 20000; ++n)
    {
        /* zero groups are common, so "::" is written often; one address in four is a mapped IPv4 address */
        struct ds_SocketAddress address = { 0 };
        for (u32 g = 0; g < 8; ++g)
        {
            if (RngLocalU64Range(&rng, 0, 1))
            {
                const u64 group = RngLocalU64Range(&rng, 0, 0xffff);
                address.ip[2*g] = (u8) (group >> 8);
                address.ip[2*g + 1] = (u8) group;
            }
        }

        if (RngLocalU64Range(&rng, 0, 3) == 0)
        {
            memset(address.ip, 0, 10);
            address.ip[10] = 0xff;
            address.ip[11] = 0xff;
        }

        address.port = (u16) RngLocalU64Range(&rng, 0, U16_MAX);

        u8 buf[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX];
        const utf8 text = ds_SocketAddressUtf8Buffered(buf, &address);
        TEST_TRUE(1 <= text.size && text.size <= DS_SOCKET_ADDRESS_UTF8_SIZE_MAX);

        struct ds_SocketAddress read = { 0 };
        TEST_EQUAL(1, ds_SocketAddressTryParse(&read, text));
        TEST_EQUAL(0, memcmp(address.ip, read.ip, sizeof(address.ip)));
        TEST_EQUAL(address.port, read.port);

        u8 mutated[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX + 1];
        u32 size = text.size;
        memcpy(mutated, buf, size);
        const u64 index = RngLocalU64Range(&rng, 0, size - 1);
        const u64 letter = RngLocalU64Range(&rng, 0, alphabet_last);
        switch (RngLocalU64Range(&rng, 0, 2))
        {
            case 0: { mutated[index] = (u8) alphabet[letter]; } break;
            case 1: { size = (u32) index; } break;
            default:
            {
                for (u32 i = size; i > index; --i)
                {
                    mutated[i] = mutated[i - 1];
                }

                mutated[index] = (u8) alphabet[letter];
                size += 1;
            } break;
        }

        const utf8 mutated_text = { .buf = mutated, .size = size, .len = size };
        struct ds_SocketAddress taken = { .ip = { [0] = 0xaa, [15] = 0xbb }, .port = 0xcccc };
        if (ds_SocketAddressTryParse(&taken, mutated_text))
        {
            u8 buf_again[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX];
            const utf8 text_again = ds_SocketAddressUtf8Buffered(buf_again, &taken);
            struct ds_SocketAddress read_again = { 0 };
            TEST_EQUAL(1, ds_SocketAddressTryParse(&read_again, text_again));
            TEST_EQUAL(0, memcmp(taken.ip, read_again.ip, sizeof(taken.ip)));
            TEST_EQUAL(taken.port, read_again.port);
        }
        else
        {
            TEST_EQUAL(0xaa, taken.ip[0]);
            TEST_EQUAL(0xbb, taken.ip[15]);
            TEST_EQUAL(0xcccc, taken.port);
        }
    }

    return output;
}

static struct test_Output (*socket_tests[])(struct test_Environment *) =
{
    SocketOpenCloseTest,
    SocketPortInUseTest,
    SocketSendTest,
    SocketReceiveTest,
    SocketAddressTextTest,
    SocketAddressTextFuzzTest,
};

struct suite_Correctness m_socket_suite =
{
    .id = "socket",
    .unit_test = socket_tests,
    .unit_test_count = sizeof(socket_tests) / sizeof(socket_tests[0]),
};

struct suite_Correctness *socket_correctness_suite = &m_socket_suite;
