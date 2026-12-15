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
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mstcpip.h>
#include <string.h>

#include "ds_base.h"
#include "ds_socket.h"

void ds_SocketApiInit(void)
{
    WSADATA data;
    const int code = WSAStartup(MAKEWORD(2, 2), &data);
    if (code != 0)
    {
        LogSystemErrorCode(S_FATAL, code);
        FatalCleanupAndExit();
    }
}

void ds_SocketApiShutdown(void)
{
    WSACleanup();
}

enum ds_SocketError ds_SocketTryOpen(struct ds_Socket *sock, const u16 port)
{
    sock->platform_handle = U64_MAX;
    sock->port = 0;

    const SOCKET handle = socket(AF_INET6, SOCK_DGRAM, IPPROTO_UDP);
    if (handle == INVALID_SOCKET)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
        return DS_SOCKET_ERROR_UNSPECIFIED;
    }

    enum ds_SocketError err = DS_SOCKET_SUCCESS;
    /* IPV6_V6ONLY off: the socket also takes IPv4, as ::ffff:a.b.c.d */
    const DWORD v6_only = 0;
    u_long non_blocking = 1;
    /* SIO_UDP_CONNRESET off: a datagram sent to a closed port must not fail a later receive */
    BOOL reset = FALSE;
    DWORD ignored = 0;
    /* SO_EXCLUSIVEADDRUSE: no other socket may bind this port, on any address */
    const BOOL exclusive = TRUE;
    const char *exclusive_value = (const char *) &exclusive;
    int addr_size = sizeof(struct sockaddr_in6);
    struct sockaddr_in6 addr = { 0 };
    addr.sin6_family = AF_INET6;
    addr.sin6_port = htons(port);
    addr.sin6_addr = in6addr_any;

    if (setsockopt(handle, IPPROTO_IPV6, IPV6_V6ONLY, (const char *) &v6_only, sizeof(v6_only)) != 0)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }
    else if (ioctlsocket(handle, FIONBIO, &non_blocking) != 0)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }
    else if (WSAIoctl(handle, SIO_UDP_CONNRESET, &reset, sizeof(reset), NULL, 0, &ignored, NULL, NULL) != 0)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }
    else if (setsockopt(handle, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, exclusive_value, sizeof(exclusive)) != 0)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }
    else if (bind(handle, (const struct sockaddr *) &addr, sizeof(addr)) != 0)
    {
        const int code = WSAGetLastError();
        switch (code)
        {
            case WSAEADDRINUSE: { err = DS_SOCKET_ADDRESS_IN_USE; } break;
            case WSAEACCES: { err = DS_SOCKET_PERMISSION_DENIED; } break;
            default: { err = DS_SOCKET_ERROR_UNSPECIFIED; } break;
        }
        LogSystemErrorCode(S_ERROR, code);
    }
    else if (getsockname(handle, (struct sockaddr *) &addr, &addr_size) != 0)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }

    if (err != DS_SOCKET_SUCCESS)
    {
        closesocket(handle);
        return err;
    }

    sock->platform_handle = (u64) handle;
    sock->port = ntohs(addr.sin6_port);
    return DS_SOCKET_SUCCESS;
}

void ds_SocketClose(struct ds_Socket *sock)
{
    if (sock->platform_handle != U64_MAX && closesocket((SOCKET) sock->platform_handle) != 0)
    {
        LogSystemErrorCode(S_ERROR, WSAGetLastError());
    }

    sock->platform_handle = U64_MAX;
    sock->port = 0;
}

u32 ds_SocketTrySend(const struct ds_Socket *sock, const struct ds_SocketAddress *dst, const u8 *buf, const u32 bufsize)
{
    ds_Assert(sock->platform_handle != U64_MAX);
    ds_Assert(1 <= bufsize && bufsize <= DS_DATAGRAM_SIZE_MAX);

    struct sockaddr_in6 addr = { 0 };
    addr.sin6_family = AF_INET6;
    addr.sin6_port = htons(dst->port);
    memcpy(&addr.sin6_addr, dst->ip, sizeof(dst->ip));

    const SOCKET handle = (SOCKET) sock->platform_handle;
    const struct sockaddr *to = (const struct sockaddr *) &addr;
    const int sent = sendto(handle, (const char *) buf, (int) bufsize, 0, to, sizeof(addr));
    return sent != SOCKET_ERROR;
}

enum ds_SocketError ds_SocketTryReceive(struct ds_SocketAddress *src, u8 buf[DS_DATAGRAM_SIZE_MAX], u32 *size, const struct ds_Socket *sock)
{
    ds_Assert(sock->platform_handle != U64_MAX);
    *size = 0;

    struct sockaddr_in6 addr;
    int addr_size = sizeof(addr);
    const SOCKET handle = (SOCKET) sock->platform_handle;
    struct sockaddr *from = (struct sockaddr *) &addr;
    const int received = recvfrom(handle, (char *) buf, DS_DATAGRAM_SIZE_MAX, 0, from, &addr_size);
    if (received == SOCKET_ERROR)
    {
        const int code = WSAGetLastError();
        if (code == WSAEWOULDBLOCK)
        {
            return DS_SOCKET_EMPTY;
        }

        /* a datagram longer than buf, or the notice of an earlier send to a closed port */
        if (code == WSAEMSGSIZE || code == WSAECONNRESET || code == WSAENETRESET)
        {
            return DS_SOCKET_SUCCESS;
        }

        LogSystemErrorCode(S_ERROR, code);
        return DS_SOCKET_ERROR_UNSPECIFIED;
    }

    if (1 <= received)
    {
        memcpy(src->ip, &addr.sin6_addr, sizeof(src->ip));
        src->port = ntohs(addr.sin6_port);
        *size = (u32) received;
    }

    return DS_SOCKET_SUCCESS;
}
