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
#include "cs2/plane4z.h"
#include "cs2/vec4z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(plane4z)

TEST_CASE(plane4z, set_copy_pops)
{
    struct cs2_plane4z_s p, q;
    struct cs2_vec4z_s n, pt;
    mpz_t d, res;

    cs2_plane4z_init(&p);
    cs2_plane4z_init(&q);
    cs2_vec4z_init(&n);
    cs2_vec4z_init(&pt);
    mpz_init_set_si(d, -30);
    mpz_init(res);

    cs2_vec4z_set_si(&n, 1, 2, 3, 4);
    cs2_plane4z_set(&p, &n, d);
    cs2_plane4z_copy(&q, &p);

    cs2_vec4z_set_si(&pt, 1, 2, 3, 4);
    cs2_plane4z_pops(res, &q, &pt);
    TEST_ASSERT_TRUE(mpz_cmp_si(res, 0) == 0);

    cs2_vec4z_set_si(&pt, 2, 3, 4, 5);
    cs2_plane4z_pops(res, &q, &pt);
    TEST_ASSERT_TRUE(mpz_cmp_si(res, 10) == 0);

    cs2_plane4z_clear(&p);
    cs2_plane4z_clear(&q);
    cs2_vec4z_clear(&n);
    cs2_vec4z_clear(&pt);
    mpz_clear(d);
    mpz_clear(res);
}
