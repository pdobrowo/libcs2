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
#ifndef CS2_VEC4Z_H
#define CS2_VEC4Z_H

#include "defs.h"
#include "pin3z.h"
#include <gmp.h>

CS2_API_BEGIN

/**
 * Exact 4D integer vector (x, y, z, w) backed by GMP mpz_t integers.
 * Supports exact vector arithmetic, inner products, and pinor conversion.
 */
struct cs2_vec4z_s
{
    mpz_t x, y, z, w;
};

CS2_API void cs2_vec4z_init(struct cs2_vec4z_s *v);
CS2_API void cs2_vec4z_clear(struct cs2_vec4z_s *v);

CS2_API void cs2_vec4z_set(struct cs2_vec4z_s *v, mpz_srcptr x, mpz_srcptr y, mpz_srcptr z, mpz_srcptr w);
CS2_API void cs2_vec4z_set_si(struct cs2_vec4z_s *v, long x, long y, long z, long w);
CS2_API void cs2_vec4z_zero(struct cs2_vec4z_s *v);

CS2_API int cs2_vec4z_is_zero(const struct cs2_vec4z_s *v);

CS2_API void cs2_vec4z_copy(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va);

CS2_API void cs2_vec4z_add(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, const struct cs2_vec4z_s *vb);
CS2_API void cs2_vec4z_sub(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, const struct cs2_vec4z_s *vb);
CS2_API void cs2_vec4z_neg(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va);
CS2_API void cs2_vec4z_mul(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, mpz_srcptr sa);

CS2_API void cs2_vec4z_mad2(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, mpz_srcptr sa, const struct cs2_vec4z_s *vb, mpz_srcptr sb);
CS2_API void cs2_vec4z_mad3(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, mpz_srcptr sa, const struct cs2_vec4z_s *vb, mpz_srcptr sb, const struct cs2_vec4z_s *vc, mpz_srcptr sc);
CS2_API void cs2_vec4z_mad4(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, mpz_srcptr sa, const struct cs2_vec4z_s *vb, mpz_srcptr sb, const struct cs2_vec4z_s *vc, mpz_srcptr sc, const struct cs2_vec4z_s *vd, mpz_srcptr sd);
CS2_API void cs2_vec4z_mad5(struct cs2_vec4z_s *v, const struct cs2_vec4z_s *va, mpz_srcptr sa, const struct cs2_vec4z_s *vb, mpz_srcptr sb, const struct cs2_vec4z_s *vc, mpz_srcptr sc, const struct cs2_vec4z_s *vd, mpz_srcptr sd, const struct cs2_vec4z_s *ve, mpz_srcptr se);

CS2_API void cs2_vec4z_dot(mpz_ptr s, const struct cs2_vec4z_s *va, const struct cs2_vec4z_s *vb);

CS2_API void cs2_vec4z_sqlen(mpz_ptr s, const struct cs2_vec4z_s *v);

CS2_API void cs2_vec4z_tr(mpz_ptr s, const struct cs2_vec4z_s *v);

CS2_API void cs2_vec4z_from_pin3z(struct cs2_vec4z_s *v, const struct cs2_pin3z_s *p);

CS2_API_END

#endif /* CS2_VEC4Z_H */
