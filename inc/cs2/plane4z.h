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
#ifndef CS2_PLANE4Z_H
#define CS2_PLANE4Z_H

#include "defs.h"
#include "vec4z.h"
#include <gmp.h>

CS2_API_BEGIN

/**
 * Exact 4D hyperplane defined by n * p + d = 0 with an exact integer
 * normal vector n (cs2_vec4z_s) and integer offset d (mpz_t).
 */
struct cs2_plane4z_s
{
    struct cs2_vec4z_s n;
    mpz_t d;
};

CS2_API void cs2_plane4z_init(struct cs2_plane4z_s *p);
CS2_API void cs2_plane4z_clear(struct cs2_plane4z_s *p);

CS2_API void cs2_plane4z_set(struct cs2_plane4z_s *p, const struct cs2_vec4z_s *vn, mpz_srcptr d);
CS2_API void cs2_plane4z_copy(struct cs2_plane4z_s *p, const struct cs2_plane4z_s *pa);
CS2_API void cs2_plane4z_pops(mpz_ptr s, const struct cs2_plane4z_s *p, const struct cs2_vec4z_s *vp);

CS2_API_END

#endif /* CS2_PLANE4Z_H */
