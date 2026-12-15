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

/*
ds_string.h
===========
UTF-8 and UTF-32 strings in caller memory (buffers or arenas): codepoint decoding and encoding, conversion
to and from numbers, a printf-like formatter and substring search.

Contents (in this order):
    Types       utf8 (bytes, not null-terminated), utf32 (codepoints); Utf8Inline for ASCII literals.
    Helpers     struct parseRetval (parser results), WordbreakCheck, Utf32Stream whitespace splitting,
                Utf8Stream digit and codepoint splitting.
    C strings   CstrHash, CstrUtf8, F32Cstr/F64Cstr.
    UTF-8       Utf8ReadCodepoint/Utf8WriteCodepoint, constructors, copies and conversions, parsers.
    Substring   Utf8LookupSubstringInit/Utf8LookupSubstring (Knuth-Morris-Pratt).
    Formatting  Utf8Format family (%s %k %i %u %x %li %lu %lx %(d)f %p %%).
    UTF-32      the same constructors, conversions and parsers for utf32.

Strings
-------
- utf8: buf[0, size) holds exactly the len codepoints; size is the string's bytes, never a capacity (the
  owner of a buffer keeps that). Decoding never reads past size, and hashing, comparing and copying use
  size directly.
- Bad UTF-8 (cut off by size, a bad lead or continuation byte, overlong, a surrogate, > U+10FFFF) decodes
  as UTF8_BAD_CODEPOINT, one byte at a time. Lengths count it as one codepoint, so a string's len and its
  size always agree, and text from files can't make a reader run past its data. Encoding writes a bad
  codepoint as U+FFFD, so utf32 -> utf8 never fails on content, only on a full buffer.
- A utf8 built by hand must keep that: size = the bytes of exactly len codepoints.
- utf32: len codepoints in buf[max_len].
- Sizes, lengths and buffer lengths are u32: a string holds at most U32_MAX bytes or codepoints, and so
  does a C string passed in (cstr).

Results
-------
- ...Buffered(buf, bufsize, ...): writes at most bufsize bytes; size is the bytes written (for utf32,
  max_len is the buffer's length). Too small: an empty string. The formatter instead keeps the tokens
  before the first one that does not fit.
- Arena versions take exactly the bytes they need (writing into at most U32_MAX of the arena's free
  bytes); on failure an empty string.
- Utf8Alloc / Utf8Buffered return an empty string over a buffer; the caller keeps its capacity.
- Integer parsers return a struct parseRetval: PARSE_SUCCESS and the value, or a failure and 0. F32/F64
  parsers return the correctly rounded value, 0 for empty input.
- Formatting F32/F64 with decimals > 0 rounds correctly (ties to even); decimals 0 gives the shortest
  digits that read back to the same value.
*/

#ifndef __DS_STRING_H__
#define __DS_STRING_H__

#include <stdarg.h>
#include "ds_define.h"
#include "ds_allocator.h"

#ifdef __cplusplus
extern "C" { 
#endif

/* string literal to utf8; len counts bytes, so ASCII literals only */
#define Utf8Inline(cstr) (utf8)  		\
	{					\
		.buf =  (u8 *) cstr,		\
		.size = sizeof(cstr)-1,	\
		.len =	sizeof(cstr)-1,		\
	}

typedef struct utf8 utf8;
struct utf8 
{
	u8 *	buf;
	u32 	size;		/* bytes of the len codepoints: buf[0, size) holds exactly the string; no capacity */
	u32 	len;		/* codepoints (a possible trailing '\0' not included) */
};
DEFINE_CPOOL_STRUCT(utf8);

typedef struct utf32 utf32;
struct utf32
{
	u32 *	buf;		/* buf[max_len] */
	u32 	len;		/* number of codepoints in buf */
	u32 	max_len;	/* buffer length in (u32) */
};
DEFINE_CPOOL_STRUCT(utf32);

/************************************** Helpers ***************************************/

enum parseRetvalType
{
	PARSE_SUCCESS = 0,
	PARSE_UNDERFLOW,
	PARSE_OVERFLOW,
	PARSE_STRING_INVALID,
	PARSE_NO_OP,
	PARSE_COUNT
};

struct parseRetval
{
	enum parseRetvalType 	op_result;	/* 0 on success, >= 1 on failure */
	union 
	{
		u8	u8;
		u16	u16;
		u32	u32;
		u64	u64;
		i8	i8;
		i16	i16;
		i32	i32;
		i64	i64;
		f32	f32;
	};
};

/* return true if codepoint is whitespace (' ', '\t' or \n') or any of ('=', '-', ':', ';'. '\\', '/') */
u32	    WordbreakCheck(const u32 codepoint);

/* 
 * Return utf32 (Possibly of length 0) with any initial whitespace, and adjust stream (Possibly with new 
 * length 0) * to point just after initial whitespace: 
 *
 * 	stream(Whitespace | Non-Whitespace | Rest)  => return(Whitespace) | stream_adjusted(Non-Whitespace | rest)
 */
utf32 	Utf32StreamConsumeWhitespace(utf32 *stream);
/* 
 * Return utf32 (Possibly of length 0) with any initial non-whitespace, and adjust stream (Possibly with new 
 * length 0) * to point just after initial non-whitespace: 
 *
 * 	stream(Non-Whitespace | Whitespace | Rest)  => return(Non-Whitespace) | stream_adjusted(Whitespace | rest)
 */
utf32 	Utf32StreamConsumeNonWhitespace(utf32 *stream);
/* 
 * Return utf8 (Possibly of length 0) with any initial decimal digits ('0'-'9'), and adjust stream (Possibly
 * with new length 0) to point just after initial decimal digits: 
 *
 * 	stream(Digits | Non-Digits | Rest)  => return(Digits) | stream_adjusted(Non-Digits | Rest)
 */
utf8 	Utf8StreamConsumeDigits(utf8 *stream);
/* 
 * Return utf8 (Possibly of length 0) with any initial hex digits ('0'-'9', 'a'-'f', 'A'-'F'), and adjust
 * stream (Possibly with new length 0) to point just after initial hex digits: 
 *
 * 	stream(Hex-Digits | Non-Hex-Digits | Rest)  => return(Hex-Digits) | stream_adjusted(Non-Hex-Digits | Rest)
 */
utf8 	Utf8StreamConsumeHexDigits(utf8 *stream);
/* 
 * Return the initial codepoint, and adjust stream (Possibly with new length 0) to point just after it: 
 *
 * 	stream(Codepoint | Rest)  => return(Codepoint) | stream_adjusted(Rest)
 *
 * Returns UTF8_BAD_CODEPOINT for an empty stream (stream not adjusted) and for bad UTF-8 (stream adjusted
 * past one byte).
 */
u32 	Utf8StreamConsumeCodepoint(utf8 *stream);

/************************************** C-Strings ***************************************/

/* Hash null-terminated C string */
u32     CstrHash(const char *cstr);

/* Convert utf8 to null-terminated C string */
char *	CstrUtf8(struct arena *mem, const utf8 utf8);

/* Convert null-terminated C string to f32/f64. new_offset is set to be just past the end of str. */
f32		F32Cstr(char **new_offset, const char *str);
f64		F64Cstr(char **new_offset, const char *str);

/************************************** UTF8 ***************************************/

/* the bytes of the string (utf8.size) */
u32                 Utf8SizeRequired(const utf8 utf8);
/* Hash utf8 string */
u32	                Utf8Hash(const utf8 utf8);
/* return 1 if utf8 contents are equivalent, 0 otherwise */
u32		            Utf8Equivalence(const utf8 str1, const utf8 str2);	

#define			UTF8_BAD_CODEPOINT	U32_MAX
/*
 * Decode the codepoint at byte offset and set new_offset past it. UTF8_BAD_CODEPOINT for offset >= size, a
 * sequence cut off by size, a bad lead or continuation byte, overlong forms, surrogates and > U+10FFFF; a
 * bad sequence advances new_offset by one byte.
 */
u32 	            Utf8ReadCodepoint(u32 *new_offset, const utf8 *str, const u32 offset);
/* return length written into buf, or 0 if buf is too small. A codepoint without a UTF-8 form (a surrogate, > U+10FFFF, UTF8_BAD_CODEPOINT) is written as U+FFFD. */
u32		            Utf8WriteCodepoint(u8 *buf, const u32 bufsize, const u32 codepoint);

void 	            Utf8DebugPrint(const utf8 str);

utf8 	            Utf8Empty(void);
/* an empty string over bufsize bytes (pushed on mem, or buf); the caller keeps the capacity */
utf8 	            Utf8Alloc(struct arena *mem, const u32 bufsize);
utf8 	            Utf8Buffered(u8 buf[], const u32 bufsize);

utf8 	            Utf8CopyBuffered(u8 buf[], const u32 bufsize, const utf8 str);
utf8 	            Utf8CopyBufferedAndReturnRequiredSize(u32 *reqsize, u8 buf[], const u32 bufsize, const utf8 str);
utf8 	            Utf8CstrBuffered(u8 buf[], const u32 bufsize, const char *cstr);
utf8 	            Utf8F32Buffered(u8 buf[], const u32 bufsize, const u32 decimals, const f32 val);
utf8 	            Utf8F64Buffered(u8 buf[], const u32 bufsize, const u32 decimals, const f64 val);
utf8 	            Utf8U64Buffered(u8 buf[], const u32 bufsize, const u64 val);
utf8 	            Utf8I64Buffered(u8 buf[], const u32 bufsize, const i64 val);
utf8 	            Utf8Utf32Buffered(u8 buf[], const u32 bufsize, const utf32 str);
utf8 	            Utf8Utf32BufferedNullTerminated(u8 buf[], const u32 bufsize, const utf32 str);
utf8 	            Utf8Utf32BufferedAndReturnRequiredSize(u32 *reqsize, u8 buf[], const u32 bufsize, const utf32 str);
utf8 	            Utf8Utf32BufferedNullTerminatedAndReturnRequiredSize(u32 *reqsize, u8 buf[], const u32 bufsize, const utf32 str);

utf8	            Utf8Copy(struct arena *mem, const utf8 str);
utf8	            Utf8Cstr(struct arena *mem, const char *cstr);
utf8	            Utf8F32(struct arena *mem, const u32 decimals, const f32 val);
utf8	            Utf8F64(struct arena *mem, const u32 decimals, const f64 val);
utf8	            Utf8U64(struct arena *mem, const u64 val);
utf8	            Utf8I64(struct arena *mem, const i64 val);
utf8	            Utf8Utf32(struct arena *mem, const utf32 str);
utf8	            Utf8Utf32NullTerminated(struct arena *mem, const utf32 str);

f32		            F32Utf8(struct arena *tmp, const utf8 str);
f64		            F64Utf8(struct arena *tmp, const utf8 str);
/* decimal digits ('-' first for I64); "" and "-" are PARSE_STRING_INVALID; on any failure the value is 0 */
struct parseRetval 	U64Utf8(const utf8 str);
struct parseRetval 	I64Utf8(const utf8 str);
/* hex digits in either case, no "0x"; "" is PARSE_STRING_INVALID; on any failure the value is 0 */
struct parseRetval 	U64Utf8Hex(const utf8 str);

/******************************** UTF8 substring lookup *******************************/

struct kmpSubstring
{
	utf32	substring;
	u32 *	backtrack;	/* backtrack[substring.len] : KMP backtracking indices  */
	u32	start;		/* codepoint index of the first match in str; U32_MAX for an empty substring (always found) */
};
/* initialize substring helper for substring matching using Knuth-Morris-Pratt algorithm (KMP) */
struct kmpSubstring	Utf8LookupSubstringInit(struct arena *mem, const utf8 str);
/* KMP algorithm: return true on substring found, false otherwise. If true, set kmp_substring to first encounter of substring  */
u32			Utf8LookupSubstring(struct kmpSubstring *kmp_substring, const utf8 str);

/*********************************** UTF8 Formatting ***********************************/

/*
 * Utf8Format - takes format string and applies the following rules to generate a utf8. The final generated
 * 		 string will have its length set in len, which will be 0 on failure.
 *
 * Format follow the utf8 formatting rules:
 * 	%s   	- C string 
 * 	%k 	- utf8 ptr
 * 	%i	- i32
 * 	%u	- u32
 * 	%x	- u32 in hex: lower case, no "0x", no leading zeros
 * 	%(d)f  	- f64, rounded to (d) decimals, defaults to 7; %0f: shortest digits that read back exactly
 * 	%li 	- i64
 * 	%lu 	- u64
 * 	%lx 	- u64 in hex, as %x
 * 	%p	- Pointer
 * 	%%	- '%'
 * Other characters of the format are copied as UTF-8 (a bad byte as one bad codepoint). Output stops at
 * the first token that does not fit, or an unknown % token.
 * Note:
 * 	As variadic arguments will promote themselves (or self-promote), dangers arise when the function expects 64 bit values and the user gives 32 bit values or less.
 * 	The smaller values such as char, unsigned int, floats, will be promoted to some type (perhaps self-promotions) and generate storage for that type. Thus, formatting
 * 	chars or perhaps ints as %lli will result in undefined behaviour as the function will grab 64 bits from a 32 bit storage, generating garbage. Explicit casting removes this error.
 */
utf8 			Utf8Format(struct arena *mem, const char *format, ...); 
utf8 			Utf8FormatVariadic(struct arena *mem, const char *format, va_list args); 
utf8 			Utf8FormatBuffered(u8 *buf, const u32 bufsize, const char *format, ...);
utf8 			Utf8FormatBufferedVariadic(u32 *reqsize, u8 *buf, const u32 bufsize, const char *format, va_list args);

/************************************** UTF32 ***************************************/

void			Utf32DebugPrint(const utf32 str);

utf32 			Utf32Empty(void);
utf32			Utf32Alloc(struct arena *mem, const u32 len);
utf32			Utf32Buffered(u32 buf[], const u32 len);

utf32			Utf32CopyBuffered(u32 buf[], const u32 buflen, const utf32 str);
utf32			Utf32CstrBuffered(u32 buf[], const u32 buflen, const char *cstr);
utf32			Utf32F32Buffered(u32 buf[], const u32 buflen, const u32 decimals, const f32 val);
utf32			Utf32F64Buffered(u32 buf[], const u32 buflen, const u32 decimals, const f64 val);
utf32			Utf32U64Buffered(u32 buf[], const u32 buflen, const u64 val);
utf32			Utf32I64Buffered(u32 buf[], const u32 buflen, const i64 val);
utf32			Utf32Utf8Buffered(u32 buf[], const u32 buflen, const utf8 str);

utf32			Utf32Copy(struct arena *mem, const utf32 str);
utf32			Utf32Cstr(struct arena *mem, const char *cstr);
utf32			Utf32F32(struct arena *mem, const u32 decimals, const f32 val);
utf32			Utf32F64(struct arena *mem, const u32 decimals, const f64 val);
utf32			Utf32U64(struct arena *mem, const u64 val);
utf32			Utf32I64(struct arena *mem, const i64 val);
utf32			Utf32Utf8(struct arena *mem, const utf8 str);

f32			F32Utf32(struct arena *tmp, const utf32 str);
f64			F64Utf32(struct arena *tmp, const utf32 str);
/* as U64Utf8 / I64Utf8 */
struct parseRetval	U64Utf32(const utf32 str);
struct parseRetval	I64Utf32(const utf32 str);

#ifdef __cplusplus
} 
#endif

#endif
