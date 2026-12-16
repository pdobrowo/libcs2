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
#ifndef CS2_SPIN3Z_H
#define CS2_SPIN3Z_H

#include "defs.h"
#include "pin3z.h"
#include "spin3f.h"
#include <gmp.h>

CS2_API_BEGIN

/**
 * Exact indirect unit Spin(3) spinor represented via squared numerators,
 * exact signs, and a shared squared norm denominator over GMP mpz_t,
 * avoiding both division and square roots:
 *
 *   s = (s12_sgn * sqrt(s12_sq), s23_sgn * sqrt(s23_sq),
 *        s31_sgn * sqrt(s31_sq), s0_sgn  * sqrt(s0_sq)) / sqrt(sqlen)
 *
 * Invariant: s*_sq >= 0, s*_sgn in {-1, 0, 1} (0 iff s*_sq == 0),
 * and sqlen = s12_sq + s23_sq + s31_sq + s0_sq > 0.
 */
struct cs2_spin3z_s
{
    mpz_t s12_sq, s23_sq, s31_sq, s0_sq, sqlen;
    int s12_sgn, s23_sgn, s31_sgn, s0_sgn;
};

CS2_API void cs2_spin3z_init(struct cs2_spin3z_s *s);
CS2_API void cs2_spin3z_clear(struct cs2_spin3z_s *s);
CS2_API void cs2_spin3z_copy(struct cs2_spin3z_s *s, const struct cs2_spin3z_s *sa);
CS2_API void cs2_spin3z_from_pin3z(struct cs2_spin3z_s *s, const struct cs2_pin3z_s *p);
CS2_API void cs2_spin3z_to_mpf(mpf_ptr s12, mpf_ptr s23, mpf_ptr s31, mpf_ptr s0, const struct cs2_spin3z_s *s, mp_bitcnt_t prec);
CS2_API void cs2_spin3z_to_spin3f(struct cs2_spin3f_s *out, const struct cs2_spin3z_s *s);

CS2_API_END

#endif /* CS2_SPIN3Z_H */
