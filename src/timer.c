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
#include "cs2/timer.h"
#include "cs2/arch.h"
#include "cs2/assert.h"
#include <stdint.h>
#include <time.h>
#if defined(CS2_ARCH_WINDOWS)
#include <windows.h>
#endif /* defined(CS2_ARCH_WINDOWS) */

#if defined(CS2_ARCH_UNIX)

uint64_t cs2_timer_sec(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec;
}

uint64_t cs2_timer_msec(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

uint64_t cs2_timer_usec(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + (uint64_t)ts.tv_nsec / 1000;
}

uint64_t cs2_timer_nsec(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000000 + (uint64_t)ts.tv_nsec;
}

#elif defined(CS2_ARCH_WINDOWS)

static LARGE_INTEGER _cs2_timer_freq = { 0 };

static void _cs2_timer_init(void)
{
    if (_cs2_timer_freq.QuadPart > 0)
        return;

    if (!QueryPerformanceFrequency(&_cs2_timer_freq))
        CS2_PANIC_MSG("failed to get performance counter frequency");
}

static uint64_t _cs2_timer_scale(uint64_t scale)
{
    LARGE_INTEGER counter = { 0 };
    uint64_t q, f;

    _cs2_timer_init();

    if (!QueryPerformanceCounter(&counter))
        CS2_PANIC_MSG("failed to get performance counter value");

    q = (uint64_t)counter.QuadPart;
    f = (uint64_t)_cs2_timer_freq.QuadPart;

    return (q / f) * scale + ((q % f) * scale) / f;
}

uint64_t cs2_timer_sec(void)
{
    return _cs2_timer_scale(1ULL);
}

uint64_t cs2_timer_msec(void)
{
    return _cs2_timer_scale(1000ULL);
}

uint64_t cs2_timer_usec(void)
{
    return _cs2_timer_scale(1000000ULL);
}

uint64_t cs2_timer_nsec(void)
{
    return _cs2_timer_scale(1000000000ULL);
}

#else /* fallback: standard C time() */

uint64_t cs2_timer_sec(void)
{
    return (uint64_t)time(NULL);
}

uint64_t cs2_timer_msec(void)
{
    return (uint64_t)time(NULL) * 1000ULL;
}

uint64_t cs2_timer_usec(void)
{
    return (uint64_t)time(NULL) * 1000000ULL;
}

uint64_t cs2_timer_nsec(void)
{
    return (uint64_t)time(NULL) * 1000000000ULL;
}

#endif /* defined(CS2_ARCH_UNIX) */
