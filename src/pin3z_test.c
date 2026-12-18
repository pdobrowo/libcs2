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
#include "cs2/pin3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(pin3z)

TEST_CASE(pin3z, basic_and_mad)
{
    struct cs2_pin3z_s a, b, c, d, r;
    mpz_t s2, s3, sm1, sq;

    cs2_pin3z_init(&a); cs2_pin3z_init(&b);
    cs2_pin3z_init(&c); cs2_pin3z_init(&d); cs2_pin3z_init(&r);
    mpz_init_set_si(s2, 2); mpz_init_set_si(s3, 3); mpz_init_set_si(sm1, -1); mpz_init(sq);

    cs2_pin3z_zero(&a);
    TEST_ASSERT_TRUE(mpz_sgn(a.p12) == 0 && mpz_sgn(a.p23) == 0 && mpz_sgn(a.p31) == 0 && mpz_sgn(a.p0) == 0);

    cs2_pin3z_set_si(&a, 1, 2, 3, 4);
    cs2_pin3z_set_si(&b, 2, 3, 4, 5);
    cs2_pin3z_set_si(&c, 1, -1, 1, -1);
    cs2_pin3z_set_si(&d, 3, 0, -2, 1);

    cs2_pin3z_copy(&r, &a);
    cs2_pin3z_set(&r, a.p0, a.p31, a.p23, a.p12);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.p12, 4) == 0 && mpz_cmp_si(r.p23, 3) == 0 && mpz_cmp_si(r.p31, 2) == 0 && mpz_cmp_si(r.p0, 1) == 0);

    cs2_pin3z_mul(&r, &a, s3);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.p12, 3) == 0 && mpz_cmp_si(r.p23, 6) == 0 && mpz_cmp_si(r.p31, 9) == 0 && mpz_cmp_si(r.p0, 12) == 0);

    cs2_pin3z_mad2(&r, &a, s2, &b, s3);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.p12, 8) == 0 && mpz_cmp_si(r.p23, 13) == 0 && mpz_cmp_si(r.p31, 18) == 0 && mpz_cmp_si(r.p0, 23) == 0);

    cs2_pin3z_mad3(&r, &a, s2, &b, s3, &c, sm1);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.p12, 7) == 0 && mpz_cmp_si(r.p23, 14) == 0 && mpz_cmp_si(r.p31, 17) == 0 && mpz_cmp_si(r.p0, 24) == 0);

    cs2_pin3z_mad4(&r, &a, s2, &b, s3, &c, sm1, &d, s2);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.p12, 13) == 0 && mpz_cmp_si(r.p23, 14) == 0 && mpz_cmp_si(r.p31, 13) == 0 && mpz_cmp_si(r.p0, 26) == 0);

    cs2_pin3z_sqlen(sq, &a);
    TEST_ASSERT_TRUE(mpz_cmp_si(sq, 30) == 0);

    cs2_pin3z_clear(&a); cs2_pin3z_clear(&b);
    cs2_pin3z_clear(&c); cs2_pin3z_clear(&d); cs2_pin3z_clear(&r);
    mpz_clear(s2); mpz_clear(s3); mpz_clear(sm1); mpz_clear(sq);
}
