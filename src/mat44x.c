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
#include "cs2/mat44x.h"
#include "cs2/vec4x.h"
#include <gmp.h>

void cs2_mat44x_init(struct cs2_mat44x_s *m)
{
    mpz_init(m->e00); mpz_init(m->e01); mpz_init(m->e02); mpz_init(m->e03);
    mpz_init(m->e10); mpz_init(m->e11); mpz_init(m->e12); mpz_init(m->e13);
    mpz_init(m->e20); mpz_init(m->e21); mpz_init(m->e22); mpz_init(m->e23);
    mpz_init(m->e30); mpz_init(m->e31); mpz_init(m->e32); mpz_init(m->e33);
}

void cs2_mat44x_clear(struct cs2_mat44x_s *m)
{
    mpz_clear(m->e00); mpz_clear(m->e01); mpz_clear(m->e02); mpz_clear(m->e03);
    mpz_clear(m->e10); mpz_clear(m->e11); mpz_clear(m->e12); mpz_clear(m->e13);
    mpz_clear(m->e20); mpz_clear(m->e21); mpz_clear(m->e22); mpz_clear(m->e23);
    mpz_clear(m->e30); mpz_clear(m->e31); mpz_clear(m->e32); mpz_clear(m->e33);
}

void cs2_mat44x_zero(struct cs2_mat44x_s *m)
{
    mpz_set_si(m->e00, 0); mpz_set_si(m->e01, 0); mpz_set_si(m->e02, 0); mpz_set_si(m->e03, 0);
    mpz_set_si(m->e10, 0); mpz_set_si(m->e11, 0); mpz_set_si(m->e12, 0); mpz_set_si(m->e13, 0);
    mpz_set_si(m->e20, 0); mpz_set_si(m->e21, 0); mpz_set_si(m->e22, 0); mpz_set_si(m->e23, 0);
    mpz_set_si(m->e30, 0); mpz_set_si(m->e31, 0); mpz_set_si(m->e32, 0); mpz_set_si(m->e33, 0);
}

void cs2_mat44x_identity(struct cs2_mat44x_s *m)
{
    cs2_mat44x_zero(m);
    mpz_set_si(m->e00, 1);
    mpz_set_si(m->e11, 1);
    mpz_set_si(m->e22, 1);
    mpz_set_si(m->e33, 1);
}

static void _cs2_mat44x_row(mpz_ptr out, mpz_srcptr a, mpz_srcptr b, mpz_srcptr c, mpz_srcptr d, const struct cs2_vec4x_s *va, mpz_ptr t)
{
    mpz_mul(out, a, va->x);
    mpz_mul(t, b, va->y); mpz_add(out, out, t);
    mpz_mul(t, c, va->z); mpz_add(out, out, t);
    mpz_mul(t, d, va->w); mpz_add(out, out, t);
}

void cs2_mat44x_transform(struct cs2_vec4x_s *v, const struct cs2_mat44x_s *ma, const struct cs2_vec4x_s *va)
{
    mpz_t x, y, z, w, t;
    mpz_init(x);
    mpz_init(y);
    mpz_init(z);
    mpz_init(w);
    mpz_init(t);

    _cs2_mat44x_row(x, ma->e00, ma->e01, ma->e02, ma->e03, va, t);
    _cs2_mat44x_row(y, ma->e10, ma->e11, ma->e12, ma->e13, va, t);
    _cs2_mat44x_row(z, ma->e20, ma->e21, ma->e22, ma->e23, va, t);
    _cs2_mat44x_row(w, ma->e30, ma->e31, ma->e32, ma->e33, va, t);

    mpz_set(v->x, x);
    mpz_set(v->y, y);
    mpz_set(v->z, z);
    mpz_set(v->w, w);

    mpz_clear(x);
    mpz_clear(y);
    mpz_clear(z);
    mpz_clear(w);
    mpz_clear(t);
}
