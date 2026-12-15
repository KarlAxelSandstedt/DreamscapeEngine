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
#include "ds_base.h"
#include "ds_socket.h"

/*
 * Consume the decimal number the stream begins with: no leading zero, at most value_max. Returns 0 if there
 * is no such number.
 */
static u32 SocketTextConsumeNumber(u32 *value, utf8 *stream, const u32 value_max)
{
    const utf8 digits = Utf8StreamConsumeDigits(stream);
    const u32 leading_zero = digits.size > 1 && digits.buf[0] == '0';
    const struct parseRetval number = U64Utf8(digits);
    if (number.op_result != PARSE_SUCCESS || leading_zero || number.u64 > value_max)
    {
        return 0;
    }

    *value = (u32) number.u64;
    return 1;
}

/*
 * Consume the hex groups the stream begins with into group[0, count_max): 1-4 digits each, separated by
 * single ':' (possibly no group at all). A "::" is left in the stream. Returns the number of groups, U32_MAX
 * for a bad group.
 */
static u32 SocketTextConsumeGroups(u32 *group, utf8 *stream, const u32 count_max)
{
    u32 count = 0;
    for (;;)
    {
        const utf8 digits = Utf8StreamConsumeHexDigits(stream);
        if (digits.size == 0 && count == 0)
        {
            return 0;
        }

        if (digits.size == 0 || digits.size > 4 || count == count_max)
        {
            return U32_MAX;
        }

        group[count] = (u32) U64Utf8Hex(digits).u64;
        count += 1;

        /* a single ':' goes on to the next group */
        utf8 ahead = *stream;
        if (Utf8StreamConsumeCodepoint(&ahead) != ':' || (ahead.size > 0 && ahead.buf[0] == ':'))
        {
            return count;
        }

        *stream = ahead;
    }
}

u32 ds_SocketAddressTryParse(struct ds_SocketAddress *address, const utf8 text)
{
    struct ds_SocketAddress parsed = { 0 };
    utf8 stream = text;
    if (stream.size > 0 && stream.buf[0] == '[')
    {
        Utf8StreamConsumeCodepoint(&stream);

        /* group[0, head): the groups before "::", group[head, head + tail): the groups after it */
        u32 group[8];
        const u32 head = SocketTextConsumeGroups(group, &stream, 8);
        if (head == U32_MAX)
        {
            return 0;
        }

        u32 tail = 0;
        utf8 ahead = stream;
        if (Utf8StreamConsumeCodepoint(&ahead) == ':' && Utf8StreamConsumeCodepoint(&ahead) == ':')
        {
            stream = ahead;
            tail = SocketTextConsumeGroups(group + head, &stream, 8 - head);

            /* "::" stands for at least one group */
            if (tail == U32_MAX || head + tail == 8)
            {
                return 0;
            }
        }
        else if (head != 8)
        {
            return 0;
        }

        if (Utf8StreamConsumeCodepoint(&stream) != ']')
        {
            return 0;
        }

        const u32 count = head + tail;
        for (u32 k = 0; k < count; ++k)
        {
            const u32 index = (k < head) ? k : 8 - count + k;
            parsed.ip[2*index] = (u8) (group[k] >> 8);
            parsed.ip[2*index + 1] = (u8) group[k];
        }
    }
    else
    {
        parsed.ip[10] = 0xff;
        parsed.ip[11] = 0xff;
        for (u32 k = 0; k < 4; ++k)
        {
            if (k > 0 && Utf8StreamConsumeCodepoint(&stream) != '.')
            {
                return 0;
            }

            u32 octet;
            if (!SocketTextConsumeNumber(&octet, &stream, 255))
            {
                return 0;
            }

            parsed.ip[12 + k] = (u8) octet;
        }
    }

    if (Utf8StreamConsumeCodepoint(&stream) != ':')
    {
        return 0;
    }

    u32 port;
    if (!SocketTextConsumeNumber(&port, &stream, U16_MAX) || stream.size != 0)
    {
        return 0;
    }

    parsed.port = (u16) port;
    *address = parsed;
    return 1;
}

utf8 ds_SocketAddressUtf8Buffered(u8 buf[DS_SOCKET_ADDRESS_UTF8_SIZE_MAX], const struct ds_SocketAddress *address)
{
    const u8 *ip = address->ip;
    u32 mapped = ip[10] == 0xff && ip[11] == 0xff;
    for (u32 i = 0; i < 10; ++i)
    {
        mapped = mapped && ip[i] == 0;
    }

    const u32 bufsize = DS_SOCKET_ADDRESS_UTF8_SIZE_MAX;
    if (mapped)
    {
        return Utf8FormatBuffered(buf, bufsize, "%u.%u.%u.%u:%u", ip[12], ip[13], ip[14], ip[15], address->port);
    }

    u32 group[8];
    for (u32 i = 0; i < 8; ++i)
    {
        group[i] = ((u32) ip[2*i] << 8) | ip[2*i + 1];
    }

    /* the run written as "::": the longest run of two or more zero groups, the first one on a tie */
    u32 run_start = 8;
    u32 run_length = 0;
    for (u32 i = 0; i < 8; ++i)
    {
        u32 length = 0;
        while (i + length < 8 && group[i + length] == 0)
        {
            length += 1;
        }

        if (length >= 2 && length > run_length)
        {
            run_start = i;
            run_length = length;
        }
    }

    u32 size = 0;
    buf[size] = '[';
    size += 1;
    u32 i = 0;
    while (i < 8)
    {
        if (i == run_start)
        {
            buf[size] = ':';
            buf[size + 1] = ':';
            size += 2;
            i += run_length;
            continue;
        }

        if (i > 0 && i != run_start + run_length)
        {
            buf[size] = ':';
            size += 1;
        }

        size += Utf8FormatBuffered(buf + size, bufsize - size, "%x", group[i]).size;
        i += 1;
    }

    size += Utf8FormatBuffered(buf + size, bufsize - size, "]:%u", address->port).size;
    return (utf8) { .buf = buf, .size = size, .len = size };
}
