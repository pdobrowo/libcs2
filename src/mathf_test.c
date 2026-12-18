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
#include "cs2/mathf.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-12)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(mathf)

TEST_CASE(mathf, min_max_and_sincosf)
{
    double s, c;

    TEST_ASSERT_TRUE(CS2_MIN(3, 5) == 3);
    TEST_ASSERT_TRUE(CS2_MAX(3, 5) == 5);

    cs2_sincosf(&s, &c, 0.0);
    test_almost_equal(s, 0.0);
    test_almost_equal(c, 1.0);

    cs2_sincosf(&s, &c, CS2_PI * 0.5);
    test_almost_equal(s, 1.0);
    test_almost_equal(c, 0.0);

    cs2_sincosf(&s, &c, CS2_PI);
    test_almost_equal(s, 0.0);
    test_almost_equal(c, -1.0);
}
