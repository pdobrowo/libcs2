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
#include "cs2/preds3f.h"
#include "cs2/vec3f.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(preds3f)

TEST_CASE(preds3f, set_and_copy)
{
    struct cs2_vec3f_s k, l, a, b;
    struct cs2_preds3f_s ps, pc;

    cs2_vec3f_set(&k, 1.0, 2.0, 3.0);
    cs2_vec3f_set(&l, 4.0, 5.0, 6.0);
    cs2_vec3f_set(&a, -1.0, -2.0, -3.0);
    cs2_vec3f_set(&b, 7.0, 8.0, 9.0);

    cs2_preds3f_set(&ps, &k, &l, &a, &b);
    cs2_preds3f_copy(&pc, &ps);

    test_almost_equal(pc.k.x, 1.0);
    test_almost_equal(pc.l.y, 5.0);
    test_almost_equal(pc.a.z, -3.0);
    test_almost_equal(pc.b.x, 7.0);
}
