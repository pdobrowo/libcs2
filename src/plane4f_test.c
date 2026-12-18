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
#include "cs2/plane4f.h"
#include "cs2/vec4f.h"
#include "test/test.h"
#include <math.h>
#include <stdio.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

TEST_SUITE(plane4f)

TEST_CASE(plane4f, set_copy_pops_and_json)
{
    struct cs2_plane4f_s p, q;
    struct cs2_vec4f_s n, pt;
    FILE *f;

    cs2_vec4f_set(&n, 1.0, 2.0, 3.0, 4.0);
    cs2_plane4f_set(&p, &n, -30.0);
    cs2_plane4f_copy(&q, &p);

    cs2_vec4f_set(&pt, 1.0, 2.0, 3.0, 4.0);
    test_almost_equal(cs2_plane4f_pops(&q, &pt), 0.0);

    cs2_vec4f_set(&pt, 2.0, 3.0, 4.0, 5.0);
    test_almost_equal(cs2_plane4f_pops(&q, &pt), 10.0);

    f = tmpfile();
    TEST_ASSERT_TRUE(f != NULL);
    cs2_plane4f_print_json(&q, f, 2);
    fclose(f);
}
