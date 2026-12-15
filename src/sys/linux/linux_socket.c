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
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>

#include "ds_base.h"
#include "ds_socket.h"

void ds_SocketApiInit(void)
{
}

void ds_SocketApiShutdown(void)
{
}

enum ds_SocketError ds_SocketTryOpen(struct ds_Socket *sock, const u16 port)
{
    sock->platform_handle = U64_MAX;
    sock->port = 0;

    const int fd = socket(AF_INET6, SOCK_DGRAM | SOCK_NONBLOCK, IPPROTO_UDP);
    if (fd == -1)
    {
        LogSystemError(S_ERROR);
        return DS_SOCKET_ERROR_UNSPECIFIED;
    }

    enum ds_SocketError err = DS_SOCKET_SUCCESS;
    /* IPV6_V6ONLY off: the socket also takes IPv4, as ::ffff:a.b.c.d */
    const int v6_only = 0;
    socklen_t addr_size = sizeof(struct sockaddr_in6);
    struct sockaddr_in6 addr = { 0 };
    addr.sin6_family = AF_INET6;
    addr.sin6_port = htons(port);
    addr.sin6_addr = in6addr_any;

    if (setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &v6_only, sizeof(v6_only)) == -1)
    {
        LogSystemError(S_ERROR);
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }
    else if (bind(fd, (const struct sockaddr *) &addr, sizeof(addr)) == -1)
    {
        const int code = errno;
        switch (code)
        {
            case EADDRINUSE: { err = DS_SOCKET_ADDRESS_IN_USE; } break;
            case EACCES: { err = DS_SOCKET_PERMISSION_DENIED; } break;
            default: { err = DS_SOCKET_ERROR_UNSPECIFIED; } break;
        }
        LogSystemErrorCode(S_ERROR, code);
    }
    else if (getsockname(fd, (struct sockaddr *) &addr, &addr_size) == -1)
    {
        LogSystemError(S_ERROR);
        err = DS_SOCKET_ERROR_UNSPECIFIED;
    }

    if (err != DS_SOCKET_SUCCESS)
    {
        close(fd);
        return err;
    }

    sock->platform_handle = (u64) fd;
    sock->port = ntohs(addr.sin6_port);
    return DS_SOCKET_SUCCESS;
}

void ds_SocketClose(struct ds_Socket *sock)
{
    if (sock->platform_handle != U64_MAX && close((int) sock->platform_handle) == -1)
    {
        LogSystemError(S_ERROR);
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

    const int fd = (int) sock->platform_handle;
    const ssize_t sent = sendto(fd, buf, bufsize, 0, (const struct sockaddr *) &addr, sizeof(addr));
    return sent != -1;
}

enum ds_SocketError ds_SocketTryReceive(struct ds_SocketAddress *src, u8 buf[DS_DATAGRAM_SIZE_MAX], u32 *size, const struct ds_Socket *sock)
{
    ds_Assert(sock->platform_handle != U64_MAX);
    *size = 0;

    struct sockaddr_in6 addr;
    socklen_t addr_size = sizeof(addr);
    const int fd = (int) sock->platform_handle;
    struct sockaddr *from = (struct sockaddr *) &addr;
    /* MSG_TRUNC: the datagram's whole length is returned, also when it is longer than buf */
    const ssize_t received = recvfrom(fd, buf, DS_DATAGRAM_SIZE_MAX, MSG_TRUNC, from, &addr_size);
    if (received == -1)
    {
        const int code = errno;
        if (code == EAGAIN)
        {
            return DS_SOCKET_EMPTY;
        }

        if (code == EINTR)
        {
            return DS_SOCKET_SUCCESS;
        }

        LogSystemErrorCode(S_ERROR, code);
        return DS_SOCKET_ERROR_UNSPECIFIED;
    }

    if (1 <= received && received <= DS_DATAGRAM_SIZE_MAX)
    {
        memcpy(src->ip, &addr.sin6_addr, sizeof(src->ip));
        src->port = ntohs(addr.sin6_port);
        *size = (u32) received;
    }

    return DS_SOCKET_SUCCESS;
}
