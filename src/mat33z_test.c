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
#include "cs2/mat33z.h"
#include "cs2/vec3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(mat33z)

TEST_CASE(mat33z, zero_identity_transform_and_alias)
{
    struct cs2_mat33z_s m;
    struct cs2_vec3z_s v, r;

    cs2_mat33z_init(&m);
    cs2_vec3z_init(&v);
    cs2_vec3z_init(&r);

    cs2_vec3z_set_si(&v, 1, 2, 3);

    cs2_mat33z_zero(&m);
    cs2_mat33z_transform(&r, &m, &v);
    TEST_ASSERT_TRUE(cs2_vec3z_is_zero(&r));

    cs2_mat33z_identity(&m);
    cs2_mat33z_transform(&r, &m, &v);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 1) == 0 && mpz_cmp_si(r.y, 2) == 0 && mpz_cmp_si(r.z, 3) == 0);

    mpz_set_si(m.e00, 1); mpz_set_si(m.e01, 2); mpz_set_si(m.e02, 3);
    mpz_set_si(m.e10, 4); mpz_set_si(m.e11, 5); mpz_set_si(m.e12, 6);
    mpz_set_si(m.e20, 7); mpz_set_si(m.e21, 8); mpz_set_si(m.e22, 9);

    cs2_mat33z_transform(&v, &m, &v);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.x, 14) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.y, 32) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.z, 50) == 0);

    cs2_mat33z_clear(&m);
    cs2_vec3z_clear(&v);
    cs2_vec3z_clear(&r);
}
