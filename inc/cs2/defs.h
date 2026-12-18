/**
 * Copyright (c) 2015-2026 Przemysław Dobrowolski
 *
 * This file is part of the Configuration Space Library (libcs2), a library
 * for creating configuration spaces of various motion planning problems.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef CS2_DEFS_H
#define CS2_DEFS_H

/* visibility and noreturn */
#if defined(_WIN32) && !defined(CS2_STATIC)
#  if defined(CS2_BUILD_SHARED)
#    define CS2_EXPORT __declspec(dllexport)
#  else
#    define CS2_EXPORT __declspec(dllimport)
#  endif
#elif defined(__GNUC__) || defined(__clang__)
#  define CS2_EXPORT __attribute__((visibility("default")))
#else
#  define CS2_EXPORT
#endif

/* api */
#ifdef __cplusplus

#define CS2_API_BEGIN extern "C" {
#define CS2_API_END }
#define CS2_API extern "C" CS2_EXPORT

#else /* __cplusplus */

#define CS2_API_BEGIN
#define CS2_API_END
#define CS2_API extern CS2_EXPORT

#endif /* __cplusplus */

#if defined(_MSC_VER)
#  define CS2_NORETURN __declspec(noreturn)
#elif defined(__GNUC__) || defined(__clang__)
#  define CS2_NORETURN __attribute__((noreturn))
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#  define CS2_NORETURN _Noreturn
#else
#  define CS2_NORETURN
#endif

#if defined(__GNUC__) || defined(__clang__)
#  define CS2_PRINTF(fmt, args) __attribute__((format(printf, fmt, args)))
#else
#  define CS2_PRINTF(fmt, args)
#endif

#endif /* CS2_DEFS_H */
