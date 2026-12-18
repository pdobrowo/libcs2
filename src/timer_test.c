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
#include "test/test.h"

TEST_SUITE(timer)

TEST_CASE(timer, monotonic_and_units)
{
    uint64_t t1, t2, s1, s2;

    t1 = cs2_timer_nsec();
    t2 = cs2_timer_nsec();
    TEST_ASSERT_TRUE(t2 >= t1);

    TEST_ASSERT_TRUE(cs2_timer_usec() >= cs2_timer_msec() * 1000ULL - 1000000ULL);
    s1 = cs2_timer_sec();
    s2 = cs2_timer_sec();
    TEST_ASSERT_TRUE(s2 >= s1);
}
