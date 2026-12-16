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
#include "cs2/plane4x.h"
#include "cs2/vec4x.h"
#include <gmp.h>

void cs2_plane4x_init(struct cs2_plane4x_s *p)
{
    cs2_vec4x_init(&p->n);
    mpz_init(p->d);
}

void cs2_plane4x_clear(struct cs2_plane4x_s *p)
{
    cs2_vec4x_clear(&p->n);
    mpz_clear(p->d);
}

void cs2_plane4x_set(struct cs2_plane4x_s *p, const struct cs2_vec4x_s *vn, mpz_srcptr d)
{
    cs2_vec4x_copy(&p->n, vn);
    mpz_set(p->d, d);
}

void cs2_plane4x_copy(struct cs2_plane4x_s *p, const struct cs2_plane4x_s *pa)
{
    cs2_vec4x_copy(&p->n, &pa->n);
    mpz_set(p->d, pa->d);
}

void cs2_plane4x_pops(mpz_ptr s, const struct cs2_plane4x_s *p, const struct cs2_vec4x_s *vp)
{
    cs2_vec4x_dot(s, &p->n, vp);
    mpz_add(s, s, p->d);
}
