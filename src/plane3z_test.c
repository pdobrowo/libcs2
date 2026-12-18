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
#include "cs2/plane3z.h"
#include "cs2/vec3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(plane3z)

TEST_CASE(plane3z, pops)
{
    struct cs2_plane3z_s p;
    struct cs2_vec3z_s pt;
    mpz_t res;

    cs2_plane3z_init(&p);
    cs2_vec3z_init(&pt);
    mpz_init(res);

    cs2_vec3z_set_si(&p.n, 1, 2, 3);
    mpz_set_si(p.d, -14);

    cs2_vec3z_set_si(&pt, 1, 2, 3);
    cs2_plane3z_pops(res, &p, &pt);
    TEST_ASSERT_TRUE(mpz_cmp_si(res, 0) == 0);

    cs2_vec3z_set_si(&pt, 2, 3, 4);
    cs2_plane3z_pops(res, &p, &pt);
    TEST_ASSERT_TRUE(mpz_cmp_si(res, 6) == 0);

    cs2_plane3z_clear(&p);
    cs2_vec3z_clear(&pt);
    mpz_clear(res);
}
