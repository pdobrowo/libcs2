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
#ifndef CS2_MAT44X_H
#define CS2_MAT44X_H

#include "defs.h"
#include "vec4x.h"
#include <gmp.h>

CS2_API_BEGIN

/**
 * Exact 4x4 integer matrix backed by GMP mpz_t integers in row-major
 * layout (e00..e33), used for exact 4D linear and spin-quadric transforms.
 */
struct cs2_mat44x_s
{
    mpz_t e00, e01, e02, e03;
    mpz_t e10, e11, e12, e13;
    mpz_t e20, e21, e22, e23;
    mpz_t e30, e31, e32, e33;
};

CS2_API void cs2_mat44x_init(struct cs2_mat44x_s *m);
CS2_API void cs2_mat44x_clear(struct cs2_mat44x_s *m);

CS2_API void cs2_mat44x_zero(struct cs2_mat44x_s *m);
CS2_API void cs2_mat44x_identity(struct cs2_mat44x_s *m);

CS2_API void cs2_mat44x_transform(struct cs2_vec4x_s *v, const struct cs2_mat44x_s *ma, const struct cs2_vec4x_s *va);

CS2_API_END

#endif /* CS2_MAT44X_H */
