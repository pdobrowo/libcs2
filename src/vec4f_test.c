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
#include "cs2/vec4f.h"
#include "cs2/pin3f.h"
#include "test/test.h"
#include <math.h>
#include <stdio.h>

#define EPS (10e-8)
#define test_almost_equal(x, y) TEST_ASSERT_TRUE(fabs((x) - (y)) < EPS)

struct ctx
{
    struct cs2_vec4f_s v, a, b, c, d, e;
};

static void ctx_init(struct ctx *c)
{
    cs2_vec4f_set(&c->a, 1.0, 2.0, 3.0, 4.0);
    cs2_vec4f_set(&c->b, 3.0, 5.0, 7.0, 9.0);
    cs2_vec4f_set(&c->c, 2.0, 4.0, 6.0, 8.0);
    cs2_vec4f_set(&c->d, 1.0, 3.0, 5.0, 7.0);
    cs2_vec4f_set(&c->e, 2.0, 1.0, 0.0, -1.0);
}

TEST_SUITE(vec4f)

TEST_CASE(vec4f, set_zero_copy_coord)
{
    struct ctx c;
    ctx_init(&c);
    cs2_vec4f_zero(&c.v);
    test_almost_equal(c.v.x, 0.0);
    test_almost_equal(c.v.y, 0.0);
    test_almost_equal(c.v.z, 0.0);
    test_almost_equal(c.v.w, 0.0);

    cs2_vec4f_copy(&c.v, &c.a);
    test_almost_equal(cs2_vec4f_coord(&c.v, 0), 1.0);
    test_almost_equal(cs2_vec4f_coord(&c.v, 1), 2.0);
    test_almost_equal(cs2_vec4f_coord(&c.v, 2), 3.0);
    test_almost_equal(cs2_vec4f_coord(&c.v, 3), 4.0);
}

TEST_CASE(vec4f, add_sub_neg_mul)
{
    struct ctx c;
    ctx_init(&c);

    cs2_vec4f_add(&c.v, &c.a, &c.b);
    test_almost_equal(c.v.x, 4.0);
    test_almost_equal(c.v.y, 7.0);
    test_almost_equal(c.v.z, 10.0);
    test_almost_equal(c.v.w, 13.0);

    cs2_vec4f_sub(&c.v, &c.b, &c.a);
    test_almost_equal(c.v.x, 2.0);
    test_almost_equal(c.v.y, 3.0);
    test_almost_equal(c.v.z, 4.0);
    test_almost_equal(c.v.w, 5.0);

    cs2_vec4f_neg(&c.v, &c.a);
    test_almost_equal(c.v.x, -1.0);
    test_almost_equal(c.v.y, -2.0);
    test_almost_equal(c.v.z, -3.0);
    test_almost_equal(c.v.w, -4.0);

    cs2_vec4f_mul(&c.v, &c.a, 2.5);
    test_almost_equal(c.v.x, 2.5);
    test_almost_equal(c.v.y, 5.0);
    test_almost_equal(c.v.z, 7.5);
    test_almost_equal(c.v.w, 10.0);
}

TEST_CASE(vec4f, mad2_to_mad5)
{
    struct ctx c;
    ctx_init(&c);

    cs2_vec4f_mad2(&c.v, &c.a, 2.0, &c.b, 3.0);
    test_almost_equal(c.v.x, 11.0);
    test_almost_equal(c.v.y, 19.0);
    test_almost_equal(c.v.z, 27.0);
    test_almost_equal(c.v.w, 35.0);

    cs2_vec4f_mad3(&c.v, &c.a, 2.0, &c.b, 3.0, &c.c, -1.0);
    test_almost_equal(c.v.x, 9.0);
    test_almost_equal(c.v.y, 15.0);
    test_almost_equal(c.v.z, 21.0);
    test_almost_equal(c.v.w, 27.0);

    cs2_vec4f_mad4(&c.v, &c.a, 2.0, &c.b, 3.0, &c.c, -1.0, &c.d, 2.0);
    test_almost_equal(c.v.x, 11.0);
    test_almost_equal(c.v.y, 21.0);
    test_almost_equal(c.v.z, 31.0);
    test_almost_equal(c.v.w, 41.0);

    cs2_vec4f_mad5(&c.v, &c.a, 2.0, &c.b, 3.0, &c.c, -1.0, &c.d, 2.0, &c.e, 4.0);
    test_almost_equal(c.v.x, 19.0);
    test_almost_equal(c.v.y, 25.0);
    test_almost_equal(c.v.z, 31.0);
    test_almost_equal(c.v.w, 37.0);
}

TEST_CASE(vec4f, dot_len_sqlen_unit_tr)
{
    struct ctx c;
    double l;
    ctx_init(&c);

    test_almost_equal(cs2_vec4f_dot(&c.a, &c.b), 70.0);
    test_almost_equal(cs2_vec4f_sqlen(&c.a), 30.0);
    l = sqrt(30.0);
    test_almost_equal(cs2_vec4f_len(&c.a), l);
    test_almost_equal(cs2_vec4f_tr(&c.a), 10.0);

    cs2_vec4f_unit(&c.v, &c.a);
    test_almost_equal(c.v.x, 1.0 / l);
    test_almost_equal(c.v.y, 2.0 / l);
    test_almost_equal(c.v.z, 3.0 / l);
    test_almost_equal(c.v.w, 4.0 / l);
}

TEST_CASE(vec4f, from_pin3f_and_print_json)
{
    struct cs2_pin3f_s p;
    struct cs2_vec4f_s v;
    FILE *f;

    cs2_pin3f_set(&p, 1.0, 2.0, 3.0, 4.0);
    cs2_vec4f_from_pin3f(&v, &p);
    test_almost_equal(v.x, 1.0);
    test_almost_equal(v.y, 2.0);
    test_almost_equal(v.z, 3.0);
    test_almost_equal(v.w, 4.0);

    f = tmpfile();
    TEST_ASSERT_TRUE(f != NULL);
    cs2_vec4f_print_json(&v, f, 2);
    fclose(f);
}
