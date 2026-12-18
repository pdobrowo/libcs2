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
#include "cs2/plane3z.h"
#include "cs2/vec3z.h"
#include <gmp.h>

void cs2_plane3z_init(struct cs2_plane3z_s *p)
{
    cs2_vec3z_init(&p->n);
    mpz_init(p->d);
}

void cs2_plane3z_clear(struct cs2_plane3z_s *p)
{
    cs2_vec3z_clear(&p->n);
    mpz_clear(p->d);
}

void cs2_plane3z_pops(mpz_ptr s, struct cs2_plane3z_s *p, struct cs2_vec3z_s *vp)
{
    mpz_t d;
    mpz_init(d);
    cs2_vec3z_dot(d, &p->n, vp);
    mpz_add(s, d, p->d);
    mpz_clear(d);
}
