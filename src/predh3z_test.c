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
#include "cs2/predh3z.h"
#include "cs2/vec3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(predh3z)

TEST_CASE(predh3z, init_and_clear)
{
    struct cs2_predh3z_s ph;
    cs2_predh3z_init(&ph);
    cs2_vec3z_set_si(&ph.b, 1, 2, 3);
    cs2_vec3z_set_si(&ph.p.n, 0, 1, 0);
    mpz_set_si(ph.p.d, -5);
    TEST_ASSERT_TRUE(mpz_cmp_si(ph.b.z, 3) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(ph.p.n.y, 1) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(ph.p.d, -5) == 0);
    cs2_predh3z_clear(&ph);
}
