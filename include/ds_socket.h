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

#ifndef __DS_SOCKET_H__
#define __DS_SOCKET_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ds_types.h"
#include "ds_string.h"

/*
ds_socket.h
===========
Basic cross-platform sockets API for sending and receiving UDP datagrams.

TODO(Limitations):
    - IPv6 link-local peers (fe80::...): the scope id (network interface) is not kept.
      On a machine with several interfaces a reply may leave by the wrong one and be lost.
      LAN play over IPv4 is not affected.
    - A machine without IPv6 in the OS (Linux booted with ipv6.disable=1) cannot open a
      socket, not even for IPv4 peers. IPv6 switched off by a setting is fine: IPv4 works.
    - Receive and send buffer sizes are the OS defaults, which differ per platform (Linux
      keeps about 92 waiting datagrams of 1200 bytes, the rest are dropped). Set with N3.
    - Destinations are not checked: a send to port 0, to the all-zero address (:: or
      0.0.0.0) or to 255.255.255.255 does what the OS chooses. Linux refuses port 0 and
      255.255.255.255 and delivers the all-zero address to this machine; Windows refuses
      the all-zero address, takes port 0 (nothing arrives) and broadcasts 255.255.255.255
      on the LAN. To be checked once per peer where an address enters the transport (N3).
    Details: agent_notes/net_sockets_closing_check.txt
*/

/* 
 * Engine's datagram limit; conservative, but anything larger would probably require some
 * smart querying of network path. Number of bytes we may hand the OS per sent datagram.
 *
 * TODO: Investigate this querying process, most likely worthwhile lessons to be learned here..
 */
#define DS_DATAGRAM_SIZE_MAX                1200

/* Longest possible string: [xxxx:xxxx:xxxx:xxxx:xxxx:xxxx:xxxx:xxxx]:65535 */
#define DS_SOCKET_ADDRESS_UTF8_SIZE_MAX     47

struct ds_SocketAddress
{
    u8  ip[16]; /* For ipv4, ::ffff:a.b.c.d */
    u16 port;
};

enum ds_SocketError
{
    DS_SOCKET_SUCCESS,
    DS_SOCKET_ADDRESS_IN_USE,
    DS_SOCKET_PERMISSION_DENIED,
    DS_SOCKET_EMPTY,
    DS_SOCKET_ERROR_UNSPECIFIED,
    DS_SOCKET_COUNT
};

struct ds_Socket
{
    u64 platform_handle;
    u16 port;
};

/* Initialize, if applicable, platform API */
void                ds_SocketApiInit(void);
/* Shutdown, if applicable, platform API */
void                ds_SocketApiShutdown(void);

/* 
 * Open socket and set sock. On error, set sock = { U64_MAX, 0 } and return error enum. 
 * 
 * port  = 0: OS uses a free port
 * port != 0: Custom chosen port
 */
enum ds_SocketError ds_SocketTryOpen(struct ds_Socket *sock, const u16 port);
/* Close socket. Safe on a closed socket. */
void                ds_SocketClose(struct ds_Socket *sock);
/* 
 * Send datagram over network. Returns 1 on successful platform syscall; 0 otherwise. 
 *
 * ASSUMPTIONS: sock is open, and 1 <= bufsize <= DS_DATAGRAM_SIZE_MAX
 */
u32                 ds_SocketTrySend(const struct ds_Socket *sock, const struct ds_SocketAddress *dst, const u8 *buf, const u32 bufsize);
/*
 * Receive datagram from socket. 
 *
 * RETURNS: DS_SOCKET_SUCCESS for a successfully received datagram, call got interrupted,
 *                            or Windows reset notice. Interrupts, Windows reset notices 
 *                            and datagrams outside the valid range[1, DS_DATAGRAM_SIZE_MAX]
 *                            size is set to 0 and the result should be skipped. 
 *          DS_SOCKET_EMPTY if no datagrams are waiting to be processed.
 *          DS_SOCKET_ERROR_UNSPECIFIED if unexpected error occurred.
 *
 * ASSUMPTIONS: sock is open
 */
enum ds_SocketError ds_SocketTryReceive(struct ds_SocketAddress *src, u8 buf[DS_DATAGRAM_SIZE_MAX], u32 *size, const struct ds_Socket *sock);
/* 
 * Translate utf8-based address and address src. Return 1 on success, 0 on failure. 
 *
 * Forms: IPv4: "a.b.c.d:port"
 *        IPv6: "[ipv6]:port"
 */
u32                 ds_SocketAddressTryParse(struct ds_SocketAddress *address, const utf8 text);
/* 
 * Return human-readable utf8 address. Also readable by ds_SocketAddressTryParse.
 *
 * WARNING: NOT null-terminated. 
 */
utf8                ds_SocketAddressUtf8Buffered(u8 buf[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX], const struct ds_SocketAddress *address);


#ifdef __cplusplus
}
#endif

#endif
