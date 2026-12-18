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
#include "cs2/bezierqq4f.h"
#include "cs2/vec4f.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-7)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

static void fill_patch(struct cs2_bezierqq4f_coeff_s *c, double offset)
{
    int i, j;
    struct cs2_vec4f_s *arr[3][3] = {
        { &c->c00, &c->c01, &c->c02 },
        { &c->c10, &c->c11, &c->c12 },
        { &c->c20, &c->c21, &c->c22 }
    };

    for (i = 0; i < 3; ++i)
        for (j = 0; j < 3; ++j)
            cs2_vec4f_set(arr[i][j],
                          i * 0.5 + offset,
                          j * 0.5 + ((i == 1 && j == 1) ? 0.3 : 0.0),
                          (i + j) * 0.25 + ((i * j) * 0.4),
                          offset + (i - j) * 0.3 + ((i + j == 2) ? 0.5 : 0.0));
}

TEST_SUITE(bezierqq4f)

TEST_CASE(bezierqq4f, from_qq_and_eval)
{
    struct cs2_bezierqq4f_coeff_s c;
    struct cs2_bezierqq4f_s b;
    struct cs2_vec4f_s r;

    fill_patch(&c, 0.0);
    cs2_bezierqq4f_init(&b);
    cs2_bezierqq4f_from_qq(&b, &c);

    cs2_bezierqq4f_eval(&r, &b, 0.0, 0.0);
    test_almost_equal(r.x, c.c00.x);
    test_almost_equal(r.y, c.c00.y);
    test_almost_equal(r.z, c.c00.z);
    test_almost_equal(r.w, c.c00.w);

    cs2_bezierqq4f_eval(&r, &b, 0.5, 0.5);
    test_almost_equal(r.x, c.c11.x);
    test_almost_equal(r.y, c.c11.y);
    test_almost_equal(r.z, c.c11.z);
    test_almost_equal(r.w, c.c11.w);

    cs2_bezierqq4f_eval(&r, &b, 1.0, 1.0);
    test_almost_equal(r.x, c.c22.x);
    test_almost_equal(r.y, c.c22.y);
    test_almost_equal(r.z, c.c22.z);
    test_almost_equal(r.w, c.c22.w);

    cs2_bezierqq4f_clear(&b);
}

TEST_CASE(bezierqq4f, inter)
{
    struct cs2_bezierqq4f_coeff_s c1, c2;
    struct cs2_bezierqq4f_s b1, b2;

    fill_patch(&c1, 0.0);
    fill_patch(&c2, 10.0);
    cs2_bezierqq4f_init(&b1);
    cs2_bezierqq4f_init(&b2);
    cs2_bezierqq4f_from_qq(&b1, &c1);
    cs2_bezierqq4f_from_qq(&b2, &c2);

    TEST_ASSERT_TRUE(cs2_bezierqq4f_inter(&b1, &b1));
    TEST_ASSERT_TRUE(!cs2_bezierqq4f_inter(&b1, &b2));

    cs2_bezierqq4f_clear(&b1);
    cs2_bezierqq4f_clear(&b2);
}
