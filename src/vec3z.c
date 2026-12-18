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
#include "cs2/vec3z.h"
#include "cs2/pin3z.h"
#include <gmp.h>

void cs2_vec3z_init(struct cs2_vec3z_s *v)
{
    mpz_init(v->x);
    mpz_init(v->y);
    mpz_init(v->z);
}

void cs2_vec3z_clear(struct cs2_vec3z_s *v)
{
    mpz_clear(v->x);
    mpz_clear(v->y);
    mpz_clear(v->z);
}

void cs2_vec3z_set(struct cs2_vec3z_s *v, mpz_srcptr x, mpz_srcptr y, mpz_srcptr z)
{
    mpz_set(v->x, x);
    mpz_set(v->y, y);
    mpz_set(v->z, z);
}

void cs2_vec3z_set_si(struct cs2_vec3z_s *v, long x, long y, long z)
{
    mpz_set_si(v->x, x);
    mpz_set_si(v->y, y);
    mpz_set_si(v->z, z);
}

void cs2_vec3z_zero(struct cs2_vec3z_s *v)
{
    mpz_set_si(v->x, 0);
    mpz_set_si(v->y, 0);
    mpz_set_si(v->z, 0);
}

int cs2_vec3z_is_zero(const struct cs2_vec3z_s *v)
{
    return !mpz_sgn(v->x) && !mpz_sgn(v->y) && !mpz_sgn(v->z);
}

void cs2_vec3z_copy(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va)
{
    mpz_set(v->x, va->x);
    mpz_set(v->y, va->y);
    mpz_set(v->z, va->z);
}

void cs2_vec3z_add(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, const struct cs2_vec3z_s *vb)
{
    mpz_add(v->x, va->x, vb->x);
    mpz_add(v->y, va->y, vb->y);
    mpz_add(v->z, va->z, vb->z);
}

void cs2_vec3z_sub(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, const struct cs2_vec3z_s *vb)
{
    mpz_sub(v->x, va->x, vb->x);
    mpz_sub(v->y, va->y, vb->y);
    mpz_sub(v->z, va->z, vb->z);
}

void cs2_vec3z_neg(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va)
{
    mpz_neg(v->x, va->x);
    mpz_neg(v->y, va->y);
    mpz_neg(v->z, va->z);
}

void cs2_vec3z_mul(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, mpz_srcptr sa)
{
    mpz_mul(v->x, va->x, sa);
    mpz_mul(v->y, va->y, sa);
    mpz_mul(v->z, va->z, sa);
}

void cs2_vec3z_cl(struct cs2_pin3z_s *v, const struct cs2_vec3z_s *va, const struct cs2_vec3z_s *vb)
{
    mpz_t t;
    mpz_init(t);
    mpz_mul(v->p12, va->x, vb->y);
    mpz_mul(t, va->y, vb->x);
    mpz_sub(v->p12, v->p12, t);
    mpz_mul(v->p23, va->y, vb->z);
    mpz_mul(t, va->z, vb->y);
    mpz_sub(v->p23, v->p23, t);
    mpz_mul(v->p31, va->z, vb->x);
    mpz_mul(t, va->x, vb->z);
    mpz_sub(v->p31, v->p31, t);
    mpz_mul(v->p0, va->x, vb->x);
    mpz_mul(t, va->y, vb->y);
    mpz_add(v->p0, v->p0, t);
    mpz_mul(t, va->z, vb->z);
    mpz_add(v->p0, v->p0, t);
    mpz_clear(t);
}

void cs2_vec3z_mad2(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, mpz_srcptr sa, const struct cs2_vec3z_s *vb, mpz_srcptr sb)
{
    mpz_t rx, ry, rz, t;
    mpz_init(rx);
    mpz_init(ry);
    mpz_init(rz);
    mpz_init(t);
    mpz_mul(rx, va->x, sa);
    mpz_mul(t, vb->x, sb);
    mpz_add(rx, rx, t);
    mpz_mul(ry, va->y, sa);
    mpz_mul(t, vb->y, sb);
    mpz_add(ry, ry, t);
    mpz_mul(rz, va->z, sa);
    mpz_mul(t, vb->z, sb);
    mpz_add(rz, rz, t);
    mpz_set(v->x, rx);
    mpz_set(v->y, ry);
    mpz_set(v->z, rz);
    mpz_clear(rx);
    mpz_clear(ry);
    mpz_clear(rz);
    mpz_clear(t);
}

void cs2_vec3z_mad3(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, mpz_srcptr sa, const struct cs2_vec3z_s *vb, mpz_srcptr sb, const struct cs2_vec3z_s *vc, mpz_srcptr sc)
{
    mpz_t rx, ry, rz, t;
    mpz_init(rx);
    mpz_init(ry);
    mpz_init(rz);
    mpz_init(t);
    mpz_mul(rx, va->x, sa);
    mpz_mul(t, vb->x, sb);
    mpz_add(rx, rx, t);
    mpz_mul(t, vc->x, sc);
    mpz_add(rx, rx, t);
    mpz_mul(ry, va->y, sa);
    mpz_mul(t, vb->y, sb);
    mpz_add(ry, ry, t);
    mpz_mul(t, vc->y, sc);
    mpz_add(ry, ry, t);
    mpz_mul(rz, va->z, sa);
    mpz_mul(t, vb->z, sb);
    mpz_add(rz, rz, t);
    mpz_mul(t, vc->z, sc);
    mpz_add(rz, rz, t);
    mpz_set(v->x, rx);
    mpz_set(v->y, ry);
    mpz_set(v->z, rz);
    mpz_clear(rx);
    mpz_clear(ry);
    mpz_clear(rz);
    mpz_clear(t);
}

void cs2_vec3z_mad4(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, mpz_srcptr sa, const struct cs2_vec3z_s *vb, mpz_srcptr sb, const struct cs2_vec3z_s *vc, mpz_srcptr sc, const struct cs2_vec3z_s *vd, mpz_srcptr sd)
{
    mpz_t rx, ry, rz, t;
    mpz_init(rx);
    mpz_init(ry);
    mpz_init(rz);
    mpz_init(t);
    mpz_mul(rx, va->x, sa);
    mpz_mul(t, vb->x, sb);
    mpz_add(rx, rx, t);
    mpz_mul(t, vc->x, sc);
    mpz_add(rx, rx, t);
    mpz_mul(t, vd->x, sd);
    mpz_add(rx, rx, t);
    mpz_mul(ry, va->y, sa);
    mpz_mul(t, vb->y, sb);
    mpz_add(ry, ry, t);
    mpz_mul(t, vc->y, sc);
    mpz_add(ry, ry, t);
    mpz_mul(t, vd->y, sd);
    mpz_add(ry, ry, t);
    mpz_mul(rz, va->z, sa);
    mpz_mul(t, vb->z, sb);
    mpz_add(rz, rz, t);
    mpz_mul(t, vc->z, sc);
    mpz_add(rz, rz, t);
    mpz_mul(t, vd->z, sd);
    mpz_add(rz, rz, t);
    mpz_set(v->x, rx);
    mpz_set(v->y, ry);
    mpz_set(v->z, rz);
    mpz_clear(rx);
    mpz_clear(ry);
    mpz_clear(rz);
    mpz_clear(t);
}

void cs2_vec3z_mad5(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, mpz_srcptr sa, const struct cs2_vec3z_s *vb, mpz_srcptr sb, const struct cs2_vec3z_s *vc, mpz_srcptr sc, const struct cs2_vec3z_s *vd, mpz_srcptr sd, const struct cs2_vec3z_s *ve, mpz_srcptr se)
{
    mpz_t rx, ry, rz, t;
    mpz_init(rx);
    mpz_init(ry);
    mpz_init(rz);
    mpz_init(t);
    mpz_mul(rx, va->x, sa);
    mpz_mul(t, vb->x, sb);
    mpz_add(rx, rx, t);
    mpz_mul(t, vc->x, sc);
    mpz_add(rx, rx, t);
    mpz_mul(t, vd->x, sd);
    mpz_add(rx, rx, t);
    mpz_mul(t, ve->x, se);
    mpz_add(rx, rx, t);
    mpz_mul(ry, va->y, sa);
    mpz_mul(t, vb->y, sb);
    mpz_add(ry, ry, t);
    mpz_mul(t, vc->y, sc);
    mpz_add(ry, ry, t);
    mpz_mul(t, vd->y, sd);
    mpz_add(ry, ry, t);
    mpz_mul(t, ve->y, se);
    mpz_add(ry, ry, t);
    mpz_mul(rz, va->z, sa);
    mpz_mul(t, vb->z, sb);
    mpz_add(rz, rz, t);
    mpz_mul(t, vc->z, sc);
    mpz_add(rz, rz, t);
    mpz_mul(t, vd->z, sd);
    mpz_add(rz, rz, t);
    mpz_mul(t, ve->z, se);
    mpz_add(rz, rz, t);
    mpz_set(v->x, rx);
    mpz_set(v->y, ry);
    mpz_set(v->z, rz);
    mpz_clear(rx);
    mpz_clear(ry);
    mpz_clear(rz);
    mpz_clear(t);
}

void cs2_vec3z_dot(mpz_ptr s, const struct cs2_vec3z_s *va, const struct cs2_vec3z_s *vb)
{
    mpz_t r, t;
    mpz_init(r);
    mpz_init(t);
    mpz_mul(r, va->x, vb->x);
    mpz_mul(t, va->y, vb->y);
    mpz_add(r, r, t);
    mpz_mul(t, va->z, vb->z);
    mpz_add(s, r, t);
    mpz_clear(r);
    mpz_clear(t);
}

void cs2_vec3z_cross(struct cs2_vec3z_s *v, const struct cs2_vec3z_s *va, const struct cs2_vec3z_s *vb)
{
    mpz_t x, y, z, t;
    mpz_init(x);
    mpz_init(y);
    mpz_init(z);
    mpz_init(t);
    mpz_mul(x, va->y, vb->z);
    mpz_mul(t, va->z, vb->y);
    mpz_sub(x, x, t);
    mpz_mul(y, va->z, vb->x);
    mpz_mul(t, va->x, vb->z);
    mpz_sub(y, y, t);
    mpz_mul(z, va->x, vb->y);
    mpz_mul(t, va->y, vb->x);
    mpz_sub(z, z, t);
    mpz_set(v->x, x);
    mpz_set(v->y, y);
    mpz_set(v->z, z);
    mpz_clear(x);
    mpz_clear(y);
    mpz_clear(z);
    mpz_clear(t);
}

void cs2_vec3z_sqlen(mpz_ptr s, const struct cs2_vec3z_s *v)
{
    mpz_t r, t;
    mpz_init(r);
    mpz_init(t);
    mpz_mul(r, v->x, v->x);
    mpz_mul(t, v->y, v->y);
    mpz_add(r, r, t);
    mpz_mul(t, v->z, v->z);
    mpz_add(s, r, t);
    mpz_clear(r);
    mpz_clear(t);
}

void cs2_vec3z_tr(mpz_ptr s, const struct cs2_vec3z_s *v)
{
    mpz_t r;
    mpz_init(r);
    mpz_add(r, v->x, v->y);
    mpz_add(s, r, v->z);
    mpz_clear(r);
}
