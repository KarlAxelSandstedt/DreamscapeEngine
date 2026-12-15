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
/*
 * The OS's sockets are used directly for what ds_Socket cannot do: send an empty or an oversized datagram, and
 * act as another program (a plain IPv4 peer, a second bind of a held port). On Windows winsock2.h must come
 * before every include of windows.h.
 */
#if defined(_WIN64)
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET rawSocket;
#define RAW_SOCKET_INVALID  INVALID_SOCKET
#else
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
typedef int rawSocket;
#define RAW_SOCKET_INVALID  (-1)
#endif

#include <errno.h>
#include "ds_test.h"
#include "ds_socket.h"
#include "ds_random.h"

static int SocketTestRawError(void)
{
#if defined(_WIN64)
    return WSAGetLastError();
#else
    return errno;
#endif
}

static void SocketTestRawClose(const rawSocket handle)
{
#if defined(_WIN64)
    closesocket(handle);
#else
    close(handle);
#endif
}

/* storage: the loopback address of family (AF_INET or AF_INET6), or its any address if wildcard. Returns its size. */
static socklen_t SocketTestRawAddress(struct sockaddr_storage *storage, const int family, const u16 port, const u32 wildcard)
{
    memset(storage, 0, sizeof(*storage));
    if (family == AF_INET)
    {
        struct sockaddr_in *addr = (struct sockaddr_in *) storage;
        addr->sin_family = AF_INET;
        addr->sin_port = htons(port);
        addr->sin_addr.s_addr = htonl((wildcard) ? INADDR_ANY : INADDR_LOOPBACK);
        return (socklen_t) sizeof(*addr);
    }

    struct sockaddr_in6 *addr = (struct sockaddr_in6 *) storage;
    addr->sin6_family = AF_INET6;
    addr->sin6_port = htons(port);
    addr->sin6_addr = (wildcard) ? in6addr_any : in6addr_loopback;
    return (socklen_t) sizeof(*addr);
}

static u16 SocketTestRawPort(const struct sockaddr_storage *storage)
{
    if (storage->ss_family == AF_INET)
    {
        return ntohs(((const struct sockaddr_in *) storage)->sin_port);
    }

    return ntohs(((const struct sockaddr_in6 *) storage)->sin6_port);
}

/*
 * A non-blocking OS UDP socket of family, bound to port (0: any free port) on the loopback address, or on the
 * any address if wildcard. reuse asks for a port that another socket may hold (SO_REUSEADDR, on Linux also
 * SO_REUSEPORT). An IPv6 socket also takes IPv4, as ds_Socket does. Returns RAW_SOCKET_INVALID if the OS
 * refuses, with its error code in os_error.
 */
static rawSocket SocketTestRawOpen(u16 *port_bound, int *os_error, const int family, const u16 port, const u32 wildcard, const u32 reuse)
{
    *port_bound = 0;
    *os_error = 0;
    const rawSocket handle = socket(family, SOCK_DGRAM, IPPROTO_UDP);
    if (handle == RAW_SOCKET_INVALID)
    {
        *os_error = SocketTestRawError();
        return RAW_SOCKET_INVALID;
    }

    const int on = 1;
    const int off = 0;
#if defined(_WIN64)
    u_long non_blocking = 1;
    ioctlsocket(handle, FIONBIO, &non_blocking);
#else
    fcntl(handle, F_SETFL, O_NONBLOCK);
#endif
    if (family == AF_INET6)
    {
        setsockopt(handle, IPPROTO_IPV6, IPV6_V6ONLY, (const char *) &off, sizeof(off));
    }

    if (reuse)
    {
        setsockopt(handle, SOL_SOCKET, SO_REUSEADDR, (const char *) &on, sizeof(on));
#if !defined(_WIN64)
        setsockopt(handle, SOL_SOCKET, SO_REUSEPORT, (const char *) &on, sizeof(on));
#endif
    }

    struct sockaddr_storage storage;
    socklen_t size = SocketTestRawAddress(&storage, family, port, wildcard);
    if (bind(handle, (const struct sockaddr *) &storage, size) != 0)
    {
        *os_error = SocketTestRawError();
        SocketTestRawClose(handle);
        return RAW_SOCKET_INVALID;
    }

    getsockname(handle, (struct sockaddr *) &storage, &size);
    *port_bound = SocketTestRawPort(&storage);
    return handle;
}

/*
 * One datagram of size bytes (0: an empty one) to port on the loopback address of family. Returns 1 if the OS
 * took it.
 */
static u32 SocketTestRawSend(const rawSocket handle, const int family, const u16 port, const u8 *buf, const u32 size)
{
    struct sockaddr_storage storage;
    const socklen_t addr_size = SocketTestRawAddress(&storage, family, port, 0);
    const struct sockaddr *to = (const struct sockaddr *) &storage;
    const i64 sent = sendto(handle, (const char *) buf, (int) size, 0, to, addr_size);
    return sent == (i64) size;
}

/*
 * The next datagram on handle, polled for a bounded while. Returns 1 with its size and its sender's port, 0 if
 * none came.
 */
static u32 SocketTestRawReceive(u16 *port_from, u8 *buf, u32 *size, const rawSocket handle, const u32 bufsize)
{
    *port_from = 0;
    *size = 0;
    for (u32 i = 0; i < 100000; ++i)
    {
        struct sockaddr_storage storage;
        socklen_t addr_size = (socklen_t) sizeof(storage);
        struct sockaddr *from = (struct sockaddr *) &storage;
        const i64 received = recvfrom(handle, (char *) buf, (int) bufsize, 0, from, &addr_size);
        if (received >= 0)
        {
            *port_from = SocketTestRawPort(&storage);
            *size = (u32) received;
            return 1;
        }

        ds_ThreadYield();
    }

    return 0;
}

/* this machine's own address as ds_Socket writes it: ::ffff:127.0.0.1 for AF_INET, ::1 for AF_INET6 */
static struct ds_SocketAddress SocketTestLoopback(const int family, const u16 port)
{
    struct ds_SocketAddress address = { .ip = { [15] = 1 }, .port = port };
    if (family == AF_INET)
    {
        address.ip[10] = 0xff;
        address.ip[11] = 0xff;
        address.ip[12] = 127;
    }

    return address;
}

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

/* a failed open leaves sock closed, and a closed sock may be closed again */
static struct test_Output SocketCloseTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b = { .platform_handle = 7, .port = 7 };
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_ADDRESS_IN_USE, ds_SocketTryOpen(&b, a.port));
    TEST_EQUAL(U64_MAX, b.platform_handle);
    TEST_EQUAL(0, b.port);
    ds_SocketClose(&b);
    TEST_EQUAL(U64_MAX, b.platform_handle);
    TEST_EQUAL(0, b.port);

    ds_SocketClose(&a);
    TEST_EQUAL(U64_MAX, a.platform_handle);
    TEST_EQUAL(0, a.port);
    ds_SocketClose(&a);
    TEST_EQUAL(U64_MAX, a.platform_handle);
    TEST_EQUAL(0, a.port);

    return output;
}

/*
 * Sockets are opened until the OS refuses one (Linux: the limit of open files per process) or the count is
 * reached (Windows has no limit this low). The refused open leaves its sock closed, and once everything is
 * closed the same number opens again: no handle was lost on the way.
 */
#define SOCKET_TEST_OPEN_COUNT_MAX  8192
static struct test_Output SocketOpenUntilRefusedTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    ArenaPushRecord(env->mem_1);
    struct ds_Socket *sockets = ArenaPush(env->mem_1, SOCKET_TEST_OPEN_COUNT_MAX * sizeof(struct ds_Socket));
    struct ds_Socket refused = { .platform_handle = 7, .port = 7 };
    enum ds_SocketError err = DS_SOCKET_SUCCESS;
    u32 count = 0;
    while (count < SOCKET_TEST_OPEN_COUNT_MAX)
    {
        err = ds_SocketTryOpen(&refused, 0);
        if (err != DS_SOCKET_SUCCESS)
        {
            break;
        }

        sockets[count] = refused;
        count += 1;
    }

    for (u32 i = 0; i < count; ++i)
    {
        ds_SocketClose(&sockets[i]);
    }

    u32 count_again = 0;
    for (u32 i = 0; i < count; ++i)
    {
        count_again += ds_SocketTryOpen(&sockets[i], 0) == DS_SOCKET_SUCCESS;
    }

    for (u32 i = 0; i < count; ++i)
    {
        ds_SocketClose(&sockets[i]);
    }

    ArenaPopRecord(env->mem_1);

    TEST_TRUE(count > 0);
    TEST_EQUAL(count, count_again);
    if (err != DS_SOCKET_SUCCESS)
    {
        TEST_EQUAL(DS_SOCKET_ERROR_UNSPECIFIED, err);
        TEST_EQUAL(U64_MAX, refused.platform_handle);
        TEST_EQUAL(0, refused.port);
    }

    return output;
}

/*
 * Linux: port 1 is below the ports an unprivileged user may bind. What the OS answers a plain socket for it
 * (refused for the user, held by another program, or granted to a privileged user) is what ds_SocketTryOpen
 * reports. Windows has no such ports; there DS_SOCKET_PERMISSION_DENIED comes from port ranges the system
 * has excluded, which a test cannot set up.
 */
static struct test_Output SocketPermissionTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

#if !defined(_WIN64)
    u16 port_bound;
    int os_error;
    const rawSocket probe = SocketTestRawOpen(&port_bound, &os_error, AF_INET6, 1, 1, 0);
    enum ds_SocketError expected = DS_SOCKET_ERROR_UNSPECIFIED;
    if (probe != RAW_SOCKET_INVALID)
    {
        SocketTestRawClose(probe);
        expected = DS_SOCKET_SUCCESS;
    }
    else if (os_error == EACCES)
    {
        expected = DS_SOCKET_PERMISSION_DENIED;
    }
    else if (os_error == EADDRINUSE)
    {
        expected = DS_SOCKET_ADDRESS_IN_USE;
    }

    struct ds_Socket sock = { .platform_handle = 7, .port = 7 };
    const enum ds_SocketError err = ds_SocketTryOpen(&sock, 1);
    const u32 closed = sock.platform_handle == U64_MAX && sock.port == 0;
    ds_SocketClose(&sock);
    TEST_EQUAL(expected, err);
    TEST_EQUAL(err != DS_SOCKET_SUCCESS, closed);
#endif

    return output;
}

/*
 * Datagrams ds_SocketTryReceive must skip, sent by an OS socket of each IP version: an empty one, one byte
 * above the limit, and one far above it. Each is DS_SOCKET_SUCCESS with size 0, nothing is written past the
 * buffer, and the datagram sent after it arrives whole.
 */
#define SOCKET_TEST_OVERSIZED   32768
static struct test_Output SocketReceiveSkippedTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    static u8 oversized[SOCKET_TEST_OVERSIZED];
    for (u32 i = 0; i < SOCKET_TEST_OVERSIZED; ++i)
    {
        oversized[i] = (u8) (13*i + 5);
    }

    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));

    const int family[2] = { AF_INET, AF_INET6 };
    const u32 skipped_size[3] = { 0, DS_DATAGRAM_SIZE_MAX + 1, SOCKET_TEST_OVERSIZED };
    u32 failures = 0;
    for (u32 f = 0; f < 2; ++f)
    {
        u16 raw_port;
        int os_error;
        const rawSocket raw = SocketTestRawOpen(&raw_port, &os_error, family[f], 0, 0, 0);
        if (raw == RAW_SOCKET_INVALID)
        {
            failures += 1;
            continue;
        }

        const struct ds_SocketAddress raw_address = SocketTestLoopback(family[f], raw_port);
        for (u32 k = 0; k < 3; ++k)
        {
            /* the receive buffer is the first DS_DATAGRAM_SIZE_MAX bytes; the rest must stay as filled */
            u8 area[DS_DATAGRAM_SIZE_MAX + 64];
            memset(area, 0xa5, sizeof(area));
            struct ds_SocketAddress src = { 0 };
            u32 size = U32_MAX;
            failures += !SocketTestRawSend(raw, family[f], b.port, oversized, skipped_size[k]);
            failures += SocketTestReceive(&src, area, &size, &b) != DS_SOCKET_SUCCESS;
            failures += size != 0;
            for (u32 i = DS_DATAGRAM_SIZE_MAX; i < sizeof(area); ++i)
            {
                failures += area[i] != 0xa5;
            }

            failures += !SocketTestRawSend(raw, family[f], b.port, oversized, 3);
            failures += SocketTestReceive(&src, area, &size, &b) != DS_SOCKET_SUCCESS;
            failures += size != 3;
            failures += memcmp(area, oversized, 3) != 0;
            failures += memcmp(src.ip, raw_address.ip, sizeof(src.ip)) != 0;
            failures += src.port != raw_address.port;
            failures += ds_SocketTryReceive(&src, area, &size, &b) != DS_SOCKET_EMPTY;
        }

        SocketTestRawClose(raw);
    }

    ds_SocketClose(&b);
    TEST_EQUAL(0, failures);

    return output;
}

/*
 * A datagram sent to a port nobody holds: the send succeeds, and the notice the OS may get back never turns
 * into an error or a datagram on the sending socket (Windows reports it as a failed receive unless told not
 * to). The socket sends and receives as before afterwards.
 */
static struct test_Output SocketUnreachableTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b;
    struct ds_Socket gone;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&gone, 0));
    const u16 port_gone = gone.port;
    ds_SocketClose(&gone);

    const int family[2] = { AF_INET, AF_INET6 };
    u8 datagram[DS_DATAGRAM_SIZE_MAX] = { 42 };
    u32 failures = 0;
    for (u32 round = 0; round < 8; ++round)
    {
        const struct ds_SocketAddress nobody = SocketTestLoopback(family[round % 2], port_gone);
        failures += !ds_SocketTrySend(&a, &nobody, datagram, 1);
        for (u32 i = 0; i < 2000; ++i)
        {
            struct ds_SocketAddress src;
            u32 size = U32_MAX;
            const enum ds_SocketError err = ds_SocketTryReceive(&src, datagram, &size, &a);
            failures += err != DS_SOCKET_EMPTY && err != DS_SOCKET_SUCCESS;
            failures += size != 0;
            ds_ThreadYield();
        }
    }

    const struct ds_SocketAddress to_a = SocketTestLoopback(AF_INET, a.port);
    struct ds_SocketAddress src = { 0 };
    u32 size = U32_MAX;
    datagram[0] = 42;
    failures += !ds_SocketTrySend(&b, &to_a, datagram, 1);
    failures += SocketTestReceive(&src, datagram, &size, &a) != DS_SOCKET_SUCCESS;
    failures += size != 1;
    failures += src.port != b.port;

    ds_SocketClose(&a);
    ds_SocketClose(&b);
    TEST_EQUAL(0, failures);

    return output;
}

/*
 * Destinations the OS refuses: port 0, and the IPv4 broadcast address (the socket has not asked to
 * broadcast). ds_SocketTrySend returns 0 and the socket sends as before afterwards.
 */
static struct test_Output SocketSendRefusedTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));

    const struct ds_SocketAddress port_zero_4 = SocketTestLoopback(AF_INET, 0);
    const struct ds_SocketAddress port_zero_6 = SocketTestLoopback(AF_INET6, 0);
    const struct ds_SocketAddress broadcast =
    {
        .ip = { [10] = 0xff, [11] = 0xff, [12] = 255, [13] = 255, [14] = 255, [15] = 255 },
        .port = b.port,
    };
    const struct ds_SocketAddress to_b = SocketTestLoopback(AF_INET6, b.port);

    u8 datagram[DS_DATAGRAM_SIZE_MAX] = { 0 };
    const u32 sent_port_zero_4 = ds_SocketTrySend(&a, &port_zero_4, datagram, 1);
    const u32 sent_port_zero_6 = ds_SocketTrySend(&a, &port_zero_6, datagram, 1);
    const u32 sent_broadcast = ds_SocketTrySend(&a, &broadcast, datagram, 1);
    const u32 sent_after = ds_SocketTrySend(&a, &to_b, datagram, 1);

    ds_SocketClose(&a);
    ds_SocketClose(&b);
    TEST_EQUAL(0, sent_port_zero_4);
    TEST_EQUAL(0, sent_port_zero_6);
    TEST_EQUAL(0, sent_broadcast);
    TEST_EQUAL(1, sent_after);

    return output;
}

/*
 * Both directions against sockets that are not ours: a plain IPv4 socket and an IPv6 socket of the OS each
 * send to a ds_Socket, which sees them as ::ffff:127.0.0.1 and ::1 with their ports, and the address
 * ds_SocketTryReceive returned, handed to ds_SocketTrySend, brings the reply back to them.
 */
static struct test_Output SocketReplyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));

    const int family[2] = { AF_INET, AF_INET6 };
    const u8 question[5] = { 'h', 'e', 'l', 'l', 'o' };
    const u8 answer[3] = { 'y', 'e', 's' };
    u32 failures = 0;
    for (u32 f = 0; f < 2; ++f)
    {
        u16 raw_port;
        int os_error;
        const rawSocket raw = SocketTestRawOpen(&raw_port, &os_error, family[f], 0, 0, 0);
        if (raw == RAW_SOCKET_INVALID)
        {
            failures += 1;
            continue;
        }

        const struct ds_SocketAddress raw_address = SocketTestLoopback(family[f], raw_port);
        u8 received[DS_DATAGRAM_SIZE_MAX] = { 0 };
        struct ds_SocketAddress src = { 0 };
        u32 size = U32_MAX;
        failures += !SocketTestRawSend(raw, family[f], b.port, question, sizeof(question));
        failures += SocketTestReceive(&src, received, &size, &b) != DS_SOCKET_SUCCESS;
        failures += size != sizeof(question);
        failures += memcmp(received, question, sizeof(question)) != 0;
        failures += memcmp(src.ip, raw_address.ip, sizeof(src.ip)) != 0;
        failures += src.port != raw_address.port;

        u16 port_from = 0;
        failures += !ds_SocketTrySend(&b, &src, answer, sizeof(answer));
        failures += !SocketTestRawReceive(&port_from, received, &size, raw, sizeof(received));
        failures += size != sizeof(answer);
        failures += memcmp(received, answer, sizeof(answer)) != 0;
        failures += port_from != b.port;

        SocketTestRawClose(raw);
    }

    ds_SocketClose(&b);
    TEST_EQUAL(0, failures);

    return output;
}

/*
 * A port a ds_Socket holds cannot be bound by another socket of this machine: neither IP version, on the any
 * address or on the loopback address, with or without asking the OS to share the port. Otherwise another
 * program could take the datagrams meant for us. The ds_Socket receives as before afterwards, and the port
 * is free again once it is closed.
 */
static struct test_Output SocketPortHeldTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_Socket a;
    struct ds_Socket b;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));

    const int family[2] = { AF_INET, AF_INET6 };
    u32 taken = 0;
    for (u32 variant = 0; variant < 8; ++variant)
    {
        const int variant_family = family[variant & 1];
        const u32 wildcard = (variant >> 1) & 1;
        const u32 reuse = (variant >> 2) & 1;
        u16 raw_port;
        int os_error;
        const rawSocket raw = SocketTestRawOpen(&raw_port, &os_error, variant_family, a.port, wildcard, reuse);
        if (raw != RAW_SOCKET_INVALID)
        {
            fprintf(stderr, "SocketPortHeldTest: the held port was bound again (%s, %s address, reuse %u)\n",
                    (variant_family == AF_INET) ? "IPv4" : "IPv6", (wildcard) ? "any" : "loopback", reuse);
            SocketTestRawClose(raw);
            taken += 1;
        }
    }

    u32 failures = 0;
    for (u32 f = 0; f < 2; ++f)
    {
        const struct ds_SocketAddress to_a = SocketTestLoopback(family[f], a.port);
        u8 datagram[DS_DATAGRAM_SIZE_MAX] = { 42 };
        struct ds_SocketAddress src = { 0 };
        u32 size = U32_MAX;
        failures += !ds_SocketTrySend(&b, &to_a, datagram, 1);
        failures += SocketTestReceive(&src, datagram, &size, &a) != DS_SOCKET_SUCCESS;
        failures += size != 1;
        failures += src.port != b.port;
    }

    /* once the ds_Socket is closed the same bind succeeds: the refusals above were its doing */
    const u16 port = a.port;
    u16 raw_port;
    int os_error;
    ds_SocketClose(&a);
    const rawSocket raw = SocketTestRawOpen(&raw_port, &os_error, AF_INET6, port, 1, 0);
    failures += raw == RAW_SOCKET_INVALID;
    if (raw != RAW_SOCKET_INVALID)
    {
        SocketTestRawClose(raw);
    }

    ds_SocketClose(&b);
    TEST_EQUAL(0, taken);
    TEST_EQUAL(0, failures);

    return output;
}

/*
 * The other order: a port an OS socket of this machine holds first (either IP version, on the any address or
 * on the loopback address, with or without asking the OS to share the port) cannot be opened by a ds_Socket.
 * The open is DS_SOCKET_ADDRESS_IN_USE and leaves sock closed; otherwise we would share the port with a
 * program that was there before us. Once the OS socket is closed the same open succeeds.
 */
static struct test_Output SocketPortTakenTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const int family[2] = { AF_INET, AF_INET6 };
    u32 opened = 0;
    u32 failures = 0;
    for (u32 variant = 0; variant < 8; ++variant)
    {
        const int variant_family = family[variant & 1];
        const u32 wildcard = (variant >> 1) & 1;
        const u32 reuse = (variant >> 2) & 1;
        u16 raw_port;
        int os_error;
        const rawSocket raw = SocketTestRawOpen(&raw_port, &os_error, variant_family, 0, wildcard, reuse);
        if (raw == RAW_SOCKET_INVALID)
        {
            failures += 1;
            continue;
        }

        struct ds_Socket sock = { .platform_handle = 7, .port = 7 };
        const enum ds_SocketError err = ds_SocketTryOpen(&sock, raw_port);
        if (err == DS_SOCKET_SUCCESS)
        {
            fprintf(stderr, "SocketPortTakenTest: a held port was opened (%s, %s address, reuse %u)\n",
                    (variant_family == AF_INET) ? "IPv4" : "IPv6", (wildcard) ? "any" : "loopback", reuse);
            opened += 1;
        }
        else
        {
            failures += err != DS_SOCKET_ADDRESS_IN_USE;
            failures += sock.platform_handle != U64_MAX;
            failures += sock.port != 0;
        }

        ds_SocketClose(&sock);

        /* once the OS socket is closed the same open succeeds: the refusal above was its doing */
        SocketTestRawClose(raw);
        failures += ds_SocketTryOpen(&sock, raw_port) != DS_SOCKET_SUCCESS;
        failures += sock.port != raw_port;
        ds_SocketClose(&sock);
    }

    TEST_EQUAL(0, opened);
    TEST_EQUAL(0, failures);

    return output;
}

/*
 * A stream of datagrams (fixed seed) into one ds_Socket: datagrams of random size and bytes from a second
 * ds_Socket over either IP version, mixed with empty and oversized ones from an OS socket. Each valid one
 * arrives whole with its sender, each of the others is skipped, and nothing is written past the buffer.
 */
static struct test_Output SocketDatagramStreamTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    static u8 oversized[SOCKET_TEST_OVERSIZED];
    struct ds_Socket a;
    struct ds_Socket b;
    u16 raw_port;
    int os_error;
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&a, 0));
    TEST_EQUAL(DS_SOCKET_SUCCESS, ds_SocketTryOpen(&b, 0));
    const rawSocket raw = SocketTestRawOpen(&raw_port, &os_error, AF_INET, 0, 0, 0);

    const int family[2] = { AF_INET, AF_INET6 };
    struct rng rng;
    RngLocalInit(&rng, 0xda7a67a45);
    u32 failures = raw == RAW_SOCKET_INVALID;
    for (u32 n = 0; n < 4000 && failures == 0; ++n)
    {
        u8 sent[DS_DATAGRAM_SIZE_MAX];
        u8 area[DS_DATAGRAM_SIZE_MAX + 64];
        memset(area, 0xa5, sizeof(area));
        struct ds_SocketAddress src = { 0 };
        u32 size = U32_MAX;

        const u64 kind = RngLocalU64Range(&rng, 0, 9);
        const u64 f = RngLocalU64Range(&rng, 0, 1);
        if (kind == 0)
        {
            failures += !SocketTestRawSend(raw, AF_INET, b.port, oversized, 0);
            failures += SocketTestReceive(&src, area, &size, &b) != DS_SOCKET_SUCCESS;
            failures += size != 0;
        }
        else if (kind == 1)
        {
            const u32 size_sent = (u32) RngLocalU64Range(&rng, DS_DATAGRAM_SIZE_MAX + 1, SOCKET_TEST_OVERSIZED);
            failures += !SocketTestRawSend(raw, AF_INET, b.port, oversized, size_sent);
            failures += SocketTestReceive(&src, area, &size, &b) != DS_SOCKET_SUCCESS;
            failures += size != 0;
        }
        else
        {
            const u32 size_sent = (u32) RngLocalU64Range(&rng, 1, DS_DATAGRAM_SIZE_MAX);
            for (u32 i = 0; i < size_sent; ++i)
            {
                sent[i] = (u8) RngLocalU64(&rng);
            }

            const struct ds_SocketAddress to_b = SocketTestLoopback(family[f], b.port);
            const struct ds_SocketAddress from_a = SocketTestLoopback(family[f], a.port);
            failures += !ds_SocketTrySend(&a, &to_b, sent, size_sent);
            failures += SocketTestReceive(&src, area, &size, &b) != DS_SOCKET_SUCCESS;
            failures += size != size_sent;
            failures += memcmp(area, sent, size_sent) != 0;
            failures += memcmp(src.ip, from_a.ip, sizeof(src.ip)) != 0;
            failures += src.port != from_a.port;
        }

        for (u32 i = DS_DATAGRAM_SIZE_MAX; i < sizeof(area); ++i)
        {
            failures += area[i] != 0xa5;
        }

        failures += ds_SocketTryReceive(&src, area, &size, &b) != DS_SOCKET_EMPTY;
    }

    if (raw != RAW_SOCKET_INVALID)
    {
        SocketTestRawClose(raw);
    }

    ds_SocketClose(&a);
    ds_SocketClose(&b);
    TEST_EQUAL(0, failures);

    return output;
}

static struct test_Output (*socket_tests[])(struct test_Environment *) =
{
    SocketOpenCloseTest,
    SocketPortInUseTest,
    SocketCloseTest,
    SocketOpenUntilRefusedTest,
    SocketPermissionTest,
    SocketSendTest,
    SocketSendRefusedTest,
    SocketReceiveTest,
    SocketReceiveSkippedTest,
    SocketUnreachableTest,
    SocketReplyTest,
    SocketPortHeldTest,
    SocketPortTakenTest,
    SocketDatagramStreamTest,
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
