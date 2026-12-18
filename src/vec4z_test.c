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
#include "cs2/vec4z.h"
#include "cs2/pin3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(vec4z)

TEST_CASE(vec4z, set_zero_is_zero_copy)
{
    struct cs2_vec4z_s a, b;
    cs2_vec4z_init(&a);
    cs2_vec4z_init(&b);

    cs2_vec4z_zero(&a);
    TEST_ASSERT_TRUE(cs2_vec4z_is_zero(&a));

    cs2_vec4z_set_si(&a, 1, -2, 3, -4);
    TEST_ASSERT_TRUE(!cs2_vec4z_is_zero(&a));
    cs2_vec4z_copy(&b, &a);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.x, 1) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.y, -2) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.z, 3) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.w, -4) == 0);

    cs2_vec4z_set(&b, a.w, a.z, a.y, a.x);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.x, -4) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.y, 3) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.z, -2) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(b.w, 1) == 0);

    cs2_vec4z_clear(&a);
    cs2_vec4z_clear(&b);
}

TEST_CASE(vec4z, arith_and_mad)
{
    struct cs2_vec4z_s a, b, c, d, e, r;
    mpz_t s2, s3, sm1, s4, out;

    cs2_vec4z_init(&a); cs2_vec4z_init(&b); cs2_vec4z_init(&c);
    cs2_vec4z_init(&d); cs2_vec4z_init(&e); cs2_vec4z_init(&r);
    mpz_init_set_si(s2, 2); mpz_init_set_si(s3, 3);
    mpz_init_set_si(sm1, -1); mpz_init_set_si(s4, 4); mpz_init(out);

    cs2_vec4z_set_si(&a, 1, 2, 3, 4);
    cs2_vec4z_set_si(&b, 3, 5, 7, 9);
    cs2_vec4z_set_si(&c, 2, 4, 6, 8);
    cs2_vec4z_set_si(&d, 1, 3, 5, 7);
    cs2_vec4z_set_si(&e, 2, 1, 0, -1);

    cs2_vec4z_add(&r, &a, &b);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 4) == 0 && mpz_cmp_si(r.y, 7) == 0 && mpz_cmp_si(r.z, 10) == 0 && mpz_cmp_si(r.w, 13) == 0);

    cs2_vec4z_sub(&r, &b, &a);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 2) == 0 && mpz_cmp_si(r.y, 3) == 0 && mpz_cmp_si(r.z, 4) == 0 && mpz_cmp_si(r.w, 5) == 0);

    cs2_vec4z_neg(&r, &a);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, -1) == 0 && mpz_cmp_si(r.y, -2) == 0 && mpz_cmp_si(r.z, -3) == 0 && mpz_cmp_si(r.w, -4) == 0);

    cs2_vec4z_mul(&r, &a, s3);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 3) == 0 && mpz_cmp_si(r.y, 6) == 0 && mpz_cmp_si(r.z, 9) == 0 && mpz_cmp_si(r.w, 12) == 0);

    cs2_vec4z_mad2(&r, &a, s2, &b, s3);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 11) == 0 && mpz_cmp_si(r.y, 19) == 0 && mpz_cmp_si(r.z, 27) == 0 && mpz_cmp_si(r.w, 35) == 0);

    cs2_vec4z_mad3(&r, &a, s2, &b, s3, &c, sm1);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 9) == 0 && mpz_cmp_si(r.y, 15) == 0 && mpz_cmp_si(r.z, 21) == 0 && mpz_cmp_si(r.w, 27) == 0);

    cs2_vec4z_mad4(&r, &a, s2, &b, s3, &c, sm1, &d, s2);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 11) == 0 && mpz_cmp_si(r.y, 21) == 0 && mpz_cmp_si(r.z, 31) == 0 && mpz_cmp_si(r.w, 41) == 0);

    cs2_vec4z_mad5(&r, &a, s2, &b, s3, &c, sm1, &d, s2, &e, s4);
    TEST_ASSERT_TRUE(mpz_cmp_si(r.x, 19) == 0 && mpz_cmp_si(r.y, 25) == 0 && mpz_cmp_si(r.z, 31) == 0 && mpz_cmp_si(r.w, 37) == 0);

    cs2_vec4z_dot(out, &a, &b);
    TEST_ASSERT_TRUE(mpz_cmp_si(out, 70) == 0);

    cs2_vec4z_sqlen(out, &a);
    TEST_ASSERT_TRUE(mpz_cmp_si(out, 30) == 0);

    cs2_vec4z_tr(out, &a);
    TEST_ASSERT_TRUE(mpz_cmp_si(out, 10) == 0);

    cs2_vec4z_clear(&a); cs2_vec4z_clear(&b); cs2_vec4z_clear(&c);
    cs2_vec4z_clear(&d); cs2_vec4z_clear(&e); cs2_vec4z_clear(&r);
    mpz_clear(s2); mpz_clear(s3); mpz_clear(sm1); mpz_clear(s4); mpz_clear(out);
}

TEST_CASE(vec4z, from_pin3z)
{
    struct cs2_pin3z_s p;
    struct cs2_vec4z_s v;
    cs2_pin3z_init(&p);
    cs2_vec4z_init(&v);

    cs2_pin3z_set_si(&p, 5, -6, 7, -8);
    cs2_vec4z_from_pin3z(&v, &p);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.x, 5) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.y, -6) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.z, 7) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(v.w, -8) == 0);

    cs2_pin3z_clear(&p);
    cs2_vec4z_clear(&v);
}
