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
#include "cs2/spin3z.h"
#include "cs2/pin3z.h"
#include "cs2/spin3f.h"
#include "cs2/assert.h"
#include <gmp.h>

void cs2_spin3z_init(struct cs2_spin3z_s *s)
{
    mpz_init(s->s12_sq);
    mpz_init(s->s23_sq);
    mpz_init(s->s31_sq);
    mpz_init(s->s0_sq);
    mpz_init(s->sqlen);
    s->s12_sgn = 0;
    s->s23_sgn = 0;
    s->s31_sgn = 0;
    s->s0_sgn = 0;
}

void cs2_spin3z_clear(struct cs2_spin3z_s *s)
{
    mpz_clear(s->s12_sq);
    mpz_clear(s->s23_sq);
    mpz_clear(s->s31_sq);
    mpz_clear(s->s0_sq);
    mpz_clear(s->sqlen);
}

void cs2_spin3z_copy(struct cs2_spin3z_s *s, const struct cs2_spin3z_s *sa)
{
    mpz_set(s->s12_sq, sa->s12_sq);
    mpz_set(s->s23_sq, sa->s23_sq);
    mpz_set(s->s31_sq, sa->s31_sq);
    mpz_set(s->s0_sq, sa->s0_sq);
    mpz_set(s->sqlen, sa->sqlen);
    s->s12_sgn = sa->s12_sgn;
    s->s23_sgn = sa->s23_sgn;
    s->s31_sgn = sa->s31_sgn;
    s->s0_sgn = sa->s0_sgn;
}

void cs2_spin3z_from_pin3z(struct cs2_spin3z_s *s, const struct cs2_pin3z_s *p)
{
    mpz_mul(s->s12_sq, p->p12, p->p12);
    mpz_mul(s->s23_sq, p->p23, p->p23);
    mpz_mul(s->s31_sq, p->p31, p->p31);
    mpz_mul(s->s0_sq, p->p0, p->p0);

    mpz_add(s->sqlen, s->s12_sq, s->s23_sq);
    mpz_add(s->sqlen, s->sqlen, s->s31_sq);
    mpz_add(s->sqlen, s->sqlen, s->s0_sq);
    if (mpz_sgn(s->sqlen) <= 0)
        CS2_PANIC_MSG("cannot normalize zero pinor");

    s->s12_sgn = mpz_sgn(p->p12);
    s->s23_sgn = mpz_sgn(p->p23);
    s->s31_sgn = mpz_sgn(p->p31);
    s->s0_sgn = mpz_sgn(p->p0);
}

static void _cs2_spin3z_comp_to_mpf(mpf_ptr out, mpz_srcptr num_sq, int sgn, mpf_srcptr inv_len, mp_bitcnt_t prec)
{
    mpf_t fn;

    if (sgn == 0 || mpz_sgn(num_sq) == 0)
    {
        mpf_set_si(out, 0);
        return;
    }

    mpf_init2(fn, prec);
    mpf_set_z(fn, num_sq);
    mpf_sqrt(fn, fn);
    mpf_mul(out, fn, inv_len);
    if (sgn < 0)
        mpf_neg(out, out);
    mpf_clear(fn);
}

void cs2_spin3z_to_mpf(mpf_ptr s12, mpf_ptr s23, mpf_ptr s31, mpf_ptr s0, const struct cs2_spin3z_s *s, mp_bitcnt_t prec)
{
    mpf_t fsq, flen, inv_len;
    mp_bitcnt_t wprec = prec + 64;

    if (mpz_sgn(s->sqlen) <= 0)
    {
        CS2_PANIC_MSG("cannot convert zero-length spin3z to mpf");
        mpf_set_si(s12, 0);
        mpf_set_si(s23, 0);
        mpf_set_si(s31, 0);
        mpf_set_si(s0,  0);
        return;
    }

    mpf_init2(fsq, wprec);
    mpf_init2(flen, wprec);
    mpf_init2(inv_len, wprec);

    mpf_set_z(fsq, s->sqlen);
    mpf_sqrt(flen, fsq);
    mpf_ui_div(inv_len, 1, flen);

    _cs2_spin3z_comp_to_mpf(s12, s->s12_sq, s->s12_sgn, inv_len, wprec);
    _cs2_spin3z_comp_to_mpf(s23, s->s23_sq, s->s23_sgn, inv_len, wprec);
    _cs2_spin3z_comp_to_mpf(s31, s->s31_sq, s->s31_sgn, inv_len, wprec);
    _cs2_spin3z_comp_to_mpf(s0,  s->s0_sq,  s->s0_sgn,  inv_len, wprec);

    mpf_clear(fsq);
    mpf_clear(flen);
    mpf_clear(inv_len);
}

void cs2_spin3z_to_spin3f(struct cs2_spin3f_s *out, const struct cs2_spin3z_s *s)
{
    mpf_t s12, s23, s31, s0;
    mpf_init2(s12, 128);
    mpf_init2(s23, 128);
    mpf_init2(s31, 128);
    mpf_init2(s0,  128);

    cs2_spin3z_to_mpf(s12, s23, s31, s0, s, 64);
    cs2_spin3f_set(out, mpf_get_d(s12), mpf_get_d(s23), mpf_get_d(s31), mpf_get_d(s0));

    mpf_clear(s12);
    mpf_clear(s23);
    mpf_clear(s31);
    mpf_clear(s0);
}
