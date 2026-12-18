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
#include "cs2/pin3z.h"
#include <gmp.h>

void cs2_pin3z_init(struct cs2_pin3z_s *p)
{
    mpz_init(p->p12);
    mpz_init(p->p23);
    mpz_init(p->p31);
    mpz_init(p->p0);
}

void cs2_pin3z_clear(struct cs2_pin3z_s *p)
{
    mpz_clear(p->p12);
    mpz_clear(p->p23);
    mpz_clear(p->p31);
    mpz_clear(p->p0);
}

void cs2_pin3z_set(struct cs2_pin3z_s *p, mpz_srcptr p12, mpz_srcptr p23, mpz_srcptr p31, mpz_srcptr p0)
{
    mpz_set(p->p12, p12);
    mpz_set(p->p23, p23);
    mpz_set(p->p31, p31);
    mpz_set(p->p0, p0);
}

void cs2_pin3z_set_si(struct cs2_pin3z_s *p, long p12, long p23, long p31, long p0)
{
    mpz_set_si(p->p12, p12);
    mpz_set_si(p->p23, p23);
    mpz_set_si(p->p31, p31);
    mpz_set_si(p->p0, p0);
}

void cs2_pin3z_zero(struct cs2_pin3z_s *p)
{
    mpz_set_si(p->p12, 0);
    mpz_set_si(p->p23, 0);
    mpz_set_si(p->p31, 0);
    mpz_set_si(p->p0, 0);
}

void cs2_pin3z_copy(struct cs2_pin3z_s *p, const struct cs2_pin3z_s *pa)
{
    mpz_set(p->p12, pa->p12);
    mpz_set(p->p23, pa->p23);
    mpz_set(p->p31, pa->p31);
    mpz_set(p->p0, pa->p0);
}

void cs2_pin3z_mul(struct cs2_pin3z_s *p, const struct cs2_pin3z_s *pa, mpz_srcptr sa)
{
    mpz_mul(p->p12, pa->p12, sa);
    mpz_mul(p->p23, pa->p23, sa);
    mpz_mul(p->p31, pa->p31, sa);
    mpz_mul(p->p0, pa->p0, sa);
}

void cs2_pin3z_mad2(struct cs2_pin3z_s *p, const struct cs2_pin3z_s *pa, mpz_srcptr sa, const struct cs2_pin3z_s *pb, mpz_srcptr sb)
{
    mpz_t r, t;
    mpz_init(r);
    mpz_init(t);
    mpz_mul(r, pa->p12, sa);
    mpz_mul(t, pb->p12, sb);
    mpz_add(p->p12, r, t);
    mpz_mul(r, pa->p23, sa);
    mpz_mul(t, pb->p23, sb);
    mpz_add(p->p23, r, t);
    mpz_mul(r, pa->p31, sa);
    mpz_mul(t, pb->p31, sb);
    mpz_add(p->p31, r, t);
    mpz_mul(r, pa->p0, sa);
    mpz_mul(t, pb->p0, sb);
    mpz_add(p->p0, r, t);
    mpz_clear(r);
    mpz_clear(t);
}

void cs2_pin3z_mad3(struct cs2_pin3z_s *p, const struct cs2_pin3z_s *pa, mpz_srcptr sa, const struct cs2_pin3z_s *pb, mpz_srcptr sb, const struct cs2_pin3z_s *pc, mpz_srcptr sc)
{
    mpz_t r, t;
    mpz_init(r);
    mpz_init(t);
    mpz_mul(r, pa->p12, sa);
    mpz_mul(t, pb->p12, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p12, sc);
    mpz_add(p->p12, r, t);
    mpz_mul(r, pa->p23, sa);
    mpz_mul(t, pb->p23, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p23, sc);
    mpz_add(p->p23, r, t);
    mpz_mul(r, pa->p31, sa);
    mpz_mul(t, pb->p31, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p31, sc);
    mpz_add(p->p31, r, t);
    mpz_mul(r, pa->p0, sa);
    mpz_mul(t, pb->p0, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p0, sc);
    mpz_add(p->p0, r, t);
    mpz_clear(r);
    mpz_clear(t);
}

void cs2_pin3z_mad4(struct cs2_pin3z_s *p, const struct cs2_pin3z_s *pa, mpz_srcptr sa, const struct cs2_pin3z_s *pb, mpz_srcptr sb, const struct cs2_pin3z_s *pc, mpz_srcptr sc, const struct cs2_pin3z_s *pd, mpz_srcptr sd)
{
    mpz_t r, t;
    mpz_init(r);
    mpz_init(t);
    mpz_mul(r, pa->p12, sa);
    mpz_mul(t, pb->p12, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p12, sc);
    mpz_add(r, r, t);
    mpz_mul(t, pd->p12, sd);
    mpz_add(p->p12, r, t);
    mpz_mul(r, pa->p23, sa);
    mpz_mul(t, pb->p23, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p23, sc);
    mpz_add(r, r, t);
    mpz_mul(t, pd->p23, sd);
    mpz_add(p->p23, r, t);
    mpz_mul(r, pa->p31, sa);
    mpz_mul(t, pb->p31, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p31, sc);
    mpz_add(r, r, t);
    mpz_mul(t, pd->p31, sd);
    mpz_add(p->p31, r, t);
    mpz_mul(r, pa->p0, sa);
    mpz_mul(t, pb->p0, sb);
    mpz_add(r, r, t);
    mpz_mul(t, pc->p0, sc);
    mpz_add(r, r, t);
    mpz_mul(t, pd->p0, sd);
    mpz_add(p->p0, r, t);
    mpz_clear(r);
    mpz_clear(t);
}

void cs2_pin3z_sqlen(mpz_ptr s, const struct cs2_pin3z_s *p)
{
    mpz_t r, t;
    mpz_init(r);
    mpz_init(t);
    mpz_mul(r, p->p12, p->p12);
    mpz_mul(t, p->p23, p->p23);
    mpz_add(r, r, t);
    mpz_mul(t, p->p31, p->p31);
    mpz_add(r, r, t);
    mpz_mul(t, p->p0, p->p0);
    mpz_add(s, r, t);
    mpz_clear(r);
    mpz_clear(t);
}
