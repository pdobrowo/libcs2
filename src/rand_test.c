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
#include "cs2/rand.h"
#include "cs2/vec3f.h"
#include "test/test.h"

TEST_SUITE(rand)

TEST_CASE(rand, ranges)
{
    struct cs2_rand_s r;
    struct cs2_vec3f_s v;
    int i;

    cs2_rand_seed(&r);

    for (i = 0; i < 100; ++i)
    {
        double f = cs2_rand_1f(&r);
        double uf = cs2_rand_u1f(&r, -5.0, 5.0);
        int b = cs2_rand_1i(&r);
        int ui = cs2_rand_u1i(&r, -3, 7);

        TEST_ASSERT_TRUE(f >= 0.0 && f <= 1.0);
        TEST_ASSERT_TRUE(uf >= -5.0 && uf <= 5.0);
        TEST_ASSERT_TRUE(b == 0 || b == 1);
        TEST_ASSERT_TRUE(ui >= -3 && ui <= 7);

        cs2_rand_vec3f_1f(&v, &r);
        TEST_ASSERT_TRUE(v.x >= 0.0 && v.x <= 1.0);
        TEST_ASSERT_TRUE(v.y >= 0.0 && v.y <= 1.0);
        TEST_ASSERT_TRUE(v.z >= 0.0 && v.z <= 1.0);

        cs2_rand_vec3f_u1f(&v, &r, -2.0, 3.0);
        TEST_ASSERT_TRUE(v.x >= -2.0 && v.x <= 3.0);
        TEST_ASSERT_TRUE(v.y >= -2.0 && v.y <= 3.0);
        TEST_ASSERT_TRUE(v.z >= -2.0 && v.z <= 3.0);
    }
}
