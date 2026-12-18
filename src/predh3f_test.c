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
#include "cs2/predh3f.h"
#include "cs2/plane3f.h"
#include "cs2/vec3f.h"
#include "test/test.h"
#include <math.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(predh3f)

TEST_CASE(predh3f, set_and_copy)
{
    struct cs2_vec3f_s b, n;
    struct cs2_plane3f_s pl;
    struct cs2_predh3f_s ph, pc;

    cs2_vec3f_set(&b, 1.0, 2.0, 3.0);
    cs2_vec3f_set(&n, 0.0, 0.0, 1.0);
    cs2_plane3f_set(&pl, &n, -4.0);

    cs2_predh3f_set(&ph, &b, &pl);
    cs2_predh3f_copy(&pc, &ph);

    test_almost_equal(pc.b.x, 1.0);
    test_almost_equal(pc.b.y, 2.0);
    test_almost_equal(pc.b.z, 3.0);
    test_almost_equal(pc.p.n.x, 0.0);
    test_almost_equal(pc.p.n.y, 0.0);
    test_almost_equal(pc.p.n.z, 1.0);
    test_almost_equal(pc.p.d, -4.0);
}
