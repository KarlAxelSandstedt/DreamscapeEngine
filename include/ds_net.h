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

#ifndef __DS_NET_H__
#define __DS_NET_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ds_types.h"

/*
ds_net.h
========
ds_net include APIs for handling and using connections, and allows for a generalized
multi-client-single--server loop:

    MainLoop:
    {
        for client in clients:
            client: build packets, send to connected server (local or external does not matter)
        
        if (server)
            server: receive packets, state-management and send packets to clients

        for clint in clients: 
            client: receive packets.
    }

It is worth to emphasize that the API works with UDP packets; it is up to the layer 
above, the packet layer, to manage packet state, including spliting larger buffers into
datagrams for the transport layer to handle, dropping packets, and so on.
*/


/*
 * Every ds_Connection has one and only one of the following flags set as its type.
 * Every ds_Net at least one of the following flags set as its connection options.
 */
#define DS_NET_LOOPBACK (1u << 0) 
#define DS_NET_UDP      (1u << 1)
#define DS_NET_STEAM    (1u << 2)


/*
ds_Connection
=============
Every ds_Client <-> ds_Server connection is represented using a ds_Connection. The process
then handles each connection differently depending on its type.

Loopback connections deserve some special attention. Packets sent through loopback connections
should not and will not leave the process; instead, every loopback connection would store a
client and server packet queue, and the client and server would ping-pong responses between
each other:

    client: send fills server_queue

    server: responds to server_queue packets by filling client_queue

    client: responds to client_queue packets
*/
struct ds_Connection
{
    u32 type;       /* LOOPBACK, UDP, or STEAM */
};


/*
ds_Net
======
The ds_Net struct is responsible for abstracting away and managing a client or server's
connection state, receiving and sending UDP packets. Regardless if the process is running
singleplayer, through steam, or a self-hosted, there will always be a client-server
connection from the process' perspective.
*/
struct ds_Net
{
    u32 flags;
};

#ifdef __cplusplus
}
#endif

#endif
