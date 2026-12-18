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
#include "cs2/predtt3f.h"
#include "cs2/vec3f.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)
#define test_vec_equal(a, b) do { \
    test_almost_equal((a).x, (b).x); \
    test_almost_equal((a).y, (b).y); \
    test_almost_equal((a).z, (b).z); \
} while (0)

TEST_SUITE(predtt3f)

TEST_CASE(predtt3f, decomp)
{
    struct cs2_predtt3f_s tt;
    struct cs2_predttdecomp3f_s d;

    cs2_vec3f_set(&tt.k, 1.0, 0.0, 0.0);
    cs2_vec3f_set(&tt.l, 0.0, 1.0, 0.0);
    cs2_vec3f_set(&tt.m, 0.0, 0.0, 1.0);
    cs2_vec3f_set(&tt.a, 2.0, 0.0, 0.0);
    cs2_vec3f_set(&tt.b, 0.0, 2.0, 0.0);
    cs2_vec3f_set(&tt.c, 0.0, 0.0, 2.0);

    cs2_predtt3f_decomp(&d, &tt);

    /* [kl/ab], [lm/bc], [mk/ca] */
    test_vec_equal(d.s[0][0].k, tt.k);
    test_vec_equal(d.s[0][0].l, tt.l);
    test_vec_equal(d.s[0][0].a, tt.a);
    test_vec_equal(d.s[0][0].b, tt.b);

    test_vec_equal(d.s[1][1].k, tt.l);
    test_vec_equal(d.s[1][1].l, tt.m);
    test_vec_equal(d.s[1][1].a, tt.b);
    test_vec_equal(d.s[1][1].b, tt.c);

    test_vec_equal(d.s[2][2].k, tt.m);
    test_vec_equal(d.s[2][2].l, tt.k);
    test_vec_equal(d.s[2][2].a, tt.c);
    test_vec_equal(d.s[2][2].b, tt.a);
}
