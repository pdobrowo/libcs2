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
#ifndef CS2_MAT33Z_H
#define CS2_MAT33Z_H

#include "defs.h"
#include "vec3z.h"
#include <gmp.h>

CS2_API_BEGIN

/**
 * Exact 3x3 integer matrix backed by GMP mpz_t integers in row-major
 * layout (e00..e22), used for exact 3D linear transformations.
 */
struct cs2_mat33z_s
{
    mpz_t e00, e01, e02;
    mpz_t e10, e11, e12;
    mpz_t e20, e21, e22;
};

CS2_API void cs2_mat33z_init(struct cs2_mat33z_s *m);
CS2_API void cs2_mat33z_clear(struct cs2_mat33z_s *m);

CS2_API void cs2_mat33z_zero(struct cs2_mat33z_s *m);
CS2_API void cs2_mat33z_identity(struct cs2_mat33z_s *m);

CS2_API void cs2_mat33z_transform(struct cs2_vec3z_s *v, const struct cs2_mat33z_s *ma, const struct cs2_vec3z_s *va);

CS2_API_END

#endif /* CS2_MAT33Z_H */
