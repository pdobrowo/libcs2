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
#include "cs2/spinquad3z.h"
#include "cs2/predg3z.h"
#include "cs2/predh3z.h"
#include "cs2/preds3z.h"
#include "cs2/pin3z.h"
#include "cs2/vec3z.h"
#include "test/test.h"
#include <gmp.h>

TEST_SUITE(spinquad3z)

TEST_CASE(spinquad3z, from_predh3z_preds3z_predg3z_and_eval)
{
    struct cs2_predh3z_s ph;
    struct cs2_preds3z_s ps;
    struct cs2_predg3z_s g;
    struct cs2_spinquad3z_s sq1, sq2;
    struct cs2_pin3z_s p;
    mpz_t v1, v2;

    cs2_predh3z_init(&ph);
    cs2_preds3z_init(&ps);
    cs2_predg3z_init(&g);
    cs2_spinquad3z_init(&sq1);
    cs2_spinquad3z_init(&sq2);
    cs2_pin3z_init(&p);
    mpz_init(v1); mpz_init(v2);

    cs2_pin3z_set_si(&p, 1, 2, 3, 4);

    cs2_vec3z_set_si(&ph.p.n, 0, 0, 1);
    mpz_set_si(ph.p.d, 1);
    cs2_vec3z_set_si(&ph.b, 1, 2, 3);
    cs2_spinquad3z_from_predh3z(&sq1, &ph);
    cs2_predg3z_from_predh3z(&g, &ph);
    cs2_spinquad3z_from_predg3z(&sq2, &g);
    cs2_spinquad3z_eval(v1, &sq1, &p);
    cs2_spinquad3z_eval(v2, &sq2, &p);
    TEST_ASSERT_TRUE(mpz_cmp(v1, v2) == 0);

    cs2_vec3z_set_si(&ps.k, 1, 2, 3);
    cs2_vec3z_set_si(&ps.l, -1, 0, 2);
    cs2_vec3z_set_si(&ps.a, 4, 2, -2);
    cs2_vec3z_set_si(&ps.b, 0, -2, 3);
    cs2_spinquad3z_from_preds3z(&sq1, &ps);
    cs2_predg3z_from_preds3z(&g, &ps);
    cs2_spinquad3z_from_predg3z(&sq2, &g);
    cs2_spinquad3z_eval(v1, &sq1, &p);
    cs2_spinquad3z_eval(v2, &sq2, &p);
    TEST_ASSERT_TRUE(mpz_cmp(v1, v2) == 0);

    mpz_clear(v1); mpz_clear(v2);
    cs2_pin3z_clear(&p);
    cs2_spinquad3z_clear(&sq2);
    cs2_spinquad3z_clear(&sq1);
    cs2_predg3z_clear(&g);
    cs2_preds3z_clear(&ps);
    cs2_predh3z_clear(&ph);
}
