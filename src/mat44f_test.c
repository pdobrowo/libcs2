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
#include "cs2/mat44f.h"
#include "cs2/vec4f.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(mat44f)

TEST_CASE(mat44f, zero_and_identity)
{
    struct cs2_mat44f_s m;
    struct cs2_vec4f_s v, r;

    cs2_vec4f_set(&v, 2.0, -3.0, 5.0, -7.0);

    cs2_mat44f_zero(&m);
    cs2_mat44f_transform(&r, &m, &v);
    test_almost_equal(r.x, 0.0);
    test_almost_equal(r.y, 0.0);
    test_almost_equal(r.z, 0.0);
    test_almost_equal(r.w, 0.0);

    cs2_mat44f_identity(&m);
    cs2_mat44f_transform(&r, &m, &v);
    test_almost_equal(r.x, 2.0);
    test_almost_equal(r.y, -3.0);
    test_almost_equal(r.z, 5.0);
    test_almost_equal(r.w, -7.0);
}

TEST_CASE(mat44f, transform_and_alias)
{
    struct cs2_mat44f_s m = {
        1.0,  2.0,  3.0,  4.0,
        5.0,  6.0,  7.0,  8.0,
        9.0, 10.0, 11.0, 12.0,
       13.0, 14.0, 15.0, 16.0
    };
    struct cs2_vec4f_s v, r;

    cs2_vec4f_set(&v, 1.0, 2.0, 3.0, 4.0);
    cs2_mat44f_transform(&r, &m, &v);
    test_almost_equal(r.x, 30.0);
    test_almost_equal(r.y, 70.0);
    test_almost_equal(r.z, 110.0);
    test_almost_equal(r.w, 150.0);
}
