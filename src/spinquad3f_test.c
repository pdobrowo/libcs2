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
#include "cs2/spinquad3f.h"
#include "cs2/predg3f.h"
#include "cs2/predh3f.h"
#include "cs2/preds3f.h"
#include "cs2/spin3f.h"
#include "cs2/vec3f.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(spinquad3f)

TEST_CASE(spinquad3f, from_predh3f_and_preds3f)
{
    struct cs2_predh3f_s ph;
    struct cs2_preds3f_s ps;
    struct cs2_predg3f_s g;
    struct cs2_spinquad3f_s sq1, sq2;
    struct cs2_spin3f_s s;

    cs2_vec3f_set(&ph.p.n, 0.0, 0.0, 1.0);
    ph.p.d = 1.0;
    cs2_vec3f_set(&ph.b, 1.0, 2.0, 3.0);

    cs2_spinquad3f_from_predh3f(&sq1, &ph);
    cs2_predg3f_from_predh3f(&g, &ph);
    cs2_spinquad3f_from_predg3f(&sq2, &g);

    cs2_spin3f_set(&s, 0.5, 0.5, 0.5, 0.5);
    test_almost_equal(cs2_spinquad3f_eval(&sq1, &s), cs2_spinquad3f_eval(&sq2, &s));

    cs2_vec3f_set(&ps.k, 1.0, 2.0, 3.0);
    cs2_vec3f_set(&ps.l, -1.0, 0.0, 2.0);
    cs2_vec3f_set(&ps.a, 4.0, 2.0, -2.0);
    cs2_vec3f_set(&ps.b, 0.0, -2.0, 3.0);

    cs2_spinquad3f_from_preds3f(&sq1, &ps);
    cs2_predg3f_from_preds3f(&g, &ps);
    cs2_spinquad3f_from_predg3f(&sq2, &g);
    test_almost_equal(cs2_spinquad3f_eval(&sq1, &s), cs2_spinquad3f_eval(&sq2, &s));
}

TEST_CASE(spinquad3f, len_sqlen_mul_unit)
{
    struct cs2_spinquad3f_s sq = { 1.0, 2.0, 3.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    struct cs2_spinquad3f_s r;

    test_almost_equal(cs2_spinquad3f_sqlen(&sq), 30.0);
    test_almost_equal(cs2_spinquad3f_len(&sq), sqrt(30.0));

    cs2_spinquad3f_mul(&r, &sq, 2.0);
    test_almost_equal(r.a11, 2.0);
    test_almost_equal(r.a44, 8.0);

    cs2_spinquad3f_unit(&r, &sq);
    test_almost_equal(cs2_spinquad3f_len(&r), 1.0);
}
