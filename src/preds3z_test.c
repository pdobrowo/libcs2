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
#include "cs2/preds3z.h"
#include "cs2/vec3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(preds3z)

TEST_CASE(preds3z, init_and_clear)
{
    struct cs2_preds3z_s ps;
    cs2_preds3z_init(&ps);
    cs2_vec3z_set_si(&ps.k, 1, 2, 3);
    cs2_vec3z_set_si(&ps.l, 4, 5, 6);
    cs2_vec3z_set_si(&ps.a, -1, -2, -3);
    cs2_vec3z_set_si(&ps.b, 7, 8, 9);
    TEST_ASSERT_TRUE(mpz_cmp_si(ps.k.x, 1) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(ps.l.y, 5) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(ps.a.z, -3) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(ps.b.x, 7) == 0);
    cs2_preds3z_clear(&ps);
}
