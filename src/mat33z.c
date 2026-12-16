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
#include "cs2/mat33z.h"
#include "cs2/vec3z.h"
#include <gmp.h>

void cs2_mat33z_init(struct cs2_mat33z_s *m)
{
    mpz_init(m->e00); mpz_init(m->e01); mpz_init(m->e02);
    mpz_init(m->e10); mpz_init(m->e11); mpz_init(m->e12);
    mpz_init(m->e20); mpz_init(m->e21); mpz_init(m->e22);
}

void cs2_mat33z_clear(struct cs2_mat33z_s *m)
{
    mpz_clear(m->e00); mpz_clear(m->e01); mpz_clear(m->e02);
    mpz_clear(m->e10); mpz_clear(m->e11); mpz_clear(m->e12);
    mpz_clear(m->e20); mpz_clear(m->e21); mpz_clear(m->e22);
}

void cs2_mat33z_zero(struct cs2_mat33z_s *m)
{
    mpz_set_si(m->e00, 0); mpz_set_si(m->e01, 0); mpz_set_si(m->e02, 0);
    mpz_set_si(m->e10, 0); mpz_set_si(m->e11, 0); mpz_set_si(m->e12, 0);
    mpz_set_si(m->e20, 0); mpz_set_si(m->e21, 0); mpz_set_si(m->e22, 0);
}

void cs2_mat33z_identity(struct cs2_mat33z_s *m)
{
    cs2_mat33z_zero(m);
    mpz_set_si(m->e00, 1);
    mpz_set_si(m->e11, 1);
    mpz_set_si(m->e22, 1);
}

void cs2_mat33z_transform(struct cs2_vec3z_s *v, const struct cs2_mat33z_s *ma, const struct cs2_vec3z_s *va)
{
    mpz_t x, y, z, t;
    mpz_init(x);
    mpz_init(y);
    mpz_init(z);
    mpz_init(t);

    mpz_mul(x, ma->e00, va->x); mpz_mul(t, ma->e01, va->y); mpz_add(x, x, t); mpz_mul(t, ma->e02, va->z); mpz_add(x, x, t);
    mpz_mul(y, ma->e10, va->x); mpz_mul(t, ma->e11, va->y); mpz_add(y, y, t); mpz_mul(t, ma->e12, va->z); mpz_add(y, y, t);
    mpz_mul(z, ma->e20, va->x); mpz_mul(t, ma->e21, va->y); mpz_add(z, z, t); mpz_mul(t, ma->e22, va->z); mpz_add(z, z, t);

    mpz_set(v->x, x);
    mpz_set(v->y, y);
    mpz_set(v->z, z);

    mpz_clear(x);
    mpz_clear(y);
    mpz_clear(z);
    mpz_clear(t);
}
