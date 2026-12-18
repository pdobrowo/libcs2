/**
 * Copyright (c) 2015-2019 Przemysław Dobrowolski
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
#include "cs2/spin3z.h"
#include "cs2/pin3z.h"
#include "cs2/spin3f.h"
#include "test/test.h"
#include <gmp.h>
#include <math.h>

#define EPS (10e-12)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(spin3z)

TEST_CASE(spin3z, from_pin3z_copy_and_convert)
{
    struct cs2_pin3z_s p;
    struct cs2_spin3z_s s, sc;
    struct cs2_spin3f_s sf;
    mpf_t s12, s23, s31, s0;
    double inv = 1.0 / sqrt(14.0);

    cs2_pin3z_init(&p);
    cs2_spin3z_init(&s);
    cs2_spin3z_init(&sc);
    mpf_init2(s12, 128); mpf_init2(s23, 128); mpf_init2(s31, 128); mpf_init2(s0, 128);

    cs2_pin3z_set_si(&p, 1, -2, 0, 3);
    cs2_spin3z_from_pin3z(&s, &p);
    cs2_spin3z_copy(&sc, &s);

    TEST_ASSERT_TRUE(mpz_cmp_si(sc.s12_sq, 1) == 0 && sc.s12_sgn == 1);
    TEST_ASSERT_TRUE(mpz_cmp_si(sc.s23_sq, 4) == 0 && sc.s23_sgn == -1);
    TEST_ASSERT_TRUE(mpz_cmp_si(sc.s31_sq, 0) == 0 && sc.s31_sgn == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(sc.s0_sq, 9) == 0 && sc.s0_sgn == 1);
    TEST_ASSERT_TRUE(mpz_cmp_si(sc.sqlen, 14) == 0);

    cs2_spin3z_to_mpf(s12, s23, s31, s0, &sc, 128);
    test_almost_equal(mpf_get_d(s12), 1.0 * inv);
    test_almost_equal(mpf_get_d(s23), -2.0 * inv);
    test_almost_equal(mpf_get_d(s31), 0.0);
    test_almost_equal(mpf_get_d(s0), 3.0 * inv);

    cs2_spin3z_to_spin3f(&sf, &sc);
    test_almost_equal(sf.s12, 1.0 * inv);
    test_almost_equal(sf.s23, -2.0 * inv);
    test_almost_equal(sf.s31, 0.0);
    test_almost_equal(sf.s0, 3.0 * inv);

    mpf_clear(s12); mpf_clear(s23); mpf_clear(s31); mpf_clear(s0);
    cs2_spin3z_clear(&sc);
    cs2_spin3z_clear(&s);
    cs2_pin3z_clear(&p);
}
