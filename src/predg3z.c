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
#include "cs2/predg3z.h"
#include "cs2/vec3z.h"
#include "cs2/pin3z.h"
#include "cs2/vec4f.h"
#include "cs2/predh3z.h"
#include "cs2/preds3z.h"
#include "cs2/spinquad3z.h"
#include "cs2/spin3f.h"
#include "cs2/assert.h"
#include <gmp.h>

static void _cs2_calc_r(struct cs2_vec3z_s *r, const struct cs2_vec3z_s *v)
{
    mpz_t tx, ty, tz;
    mpz_init(tx);
    mpz_init(ty);
    mpz_init(tz);

    if (mpz_sgn(v->x))
    {
        /* take x-y plane: (-vy, vx, 0) */
        mpz_neg(tx, v->y);
        mpz_set(ty, v->x);
        mpz_set_si(tz, 0);
    }
    else if (mpz_sgn(v->y))
    {
        /* take y-z plane: (0, -vz, vy) */
        mpz_set_si(tx, 0);
        mpz_neg(ty, v->z);
        mpz_set(tz, v->y);
    }
    else
    {
        /* take z-x plane: (vz, 0, -vx) */
        mpz_set(tx, v->z);
        mpz_set_si(ty, 0);
        mpz_neg(tz, v->x);
    }

    cs2_vec3z_set(r, tx, ty, tz);
    mpz_clear(tx);
    mpz_clear(ty);
    mpz_clear(tz);
}

void cs2_predg3z_init(struct cs2_predg3z_s *g)
{
    cs2_vec3z_init(&g->k);
    cs2_vec3z_init(&g->l);
    cs2_vec3z_init(&g->a);
    cs2_vec3z_init(&g->b);
    mpz_init(g->c);
}

void cs2_predg3z_clear(struct cs2_predg3z_s *g)
{
    cs2_vec3z_clear(&g->k);
    cs2_vec3z_clear(&g->l);
    cs2_vec3z_clear(&g->a);
    cs2_vec3z_clear(&g->b);
    mpz_clear(g->c);
}

void cs2_predg3z_set(struct cs2_predg3z_s *g, const struct cs2_vec3z_s *k, const struct cs2_vec3z_s *l, const struct cs2_vec3z_s *a, const struct cs2_vec3z_s *b, mpz_srcptr c)
{
    cs2_vec3z_copy(&g->k, k);
    cs2_vec3z_copy(&g->l, l);
    cs2_vec3z_copy(&g->a, a);
    cs2_vec3z_copy(&g->b, b);
    mpz_set(g->c, c);
}

void cs2_predg3z_copy(struct cs2_predg3z_s *r, const struct cs2_predg3z_s *g)
{
    cs2_vec3z_copy(&r->k, &g->k);
    cs2_vec3z_copy(&r->l, &g->l);
    cs2_vec3z_copy(&r->a, &g->a);
    cs2_vec3z_copy(&r->b, &g->b);
    mpz_set(r->c, g->c);
}

void cs2_predg3z_from_predh3z(struct cs2_predg3z_s *g, const struct cs2_predh3z_s *h)
{
    _cs2_calc_r(&g->l, &h->p.n);
    cs2_vec3z_cross(&g->k, &h->p.n, &g->l);
    cs2_vec3z_cross(&g->l, &h->p.n, &g->k);
    cs2_vec3z_copy(&g->a, &h->b);
    cs2_vec3z_neg(&g->b, &h->b);
    cs2_vec3z_sqlen(g->c, &g->k);
    mpz_mul(g->c, g->c, h->p.d);
    mpz_mul_2exp(g->c, g->c, 1);
}

void cs2_predg3z_from_preds3z(struct cs2_predg3z_s *g, const struct cs2_preds3z_s *s)
{
    cs2_vec3z_copy(&g->k, &s->k);
    cs2_vec3z_copy(&g->l, &s->l);
    cs2_vec3z_copy(&g->a, &s->a);
    cs2_vec3z_copy(&g->b, &s->b);
    mpz_set_si(g->c, 0);
}

void cs2_predg3z_pquv(struct cs2_vec3z_s *p, struct cs2_vec3z_s *q, struct cs2_vec3z_s *u, struct cs2_vec3z_s *v, const struct cs2_predg3z_s *g)
{
    cs2_vec3z_cross(p, &g->k, &g->l);
    cs2_vec3z_sub(q, &g->a, &g->b);
    cs2_vec3z_sub(u, &g->k, &g->l);
    cs2_vec3z_cross(v, &g->a, &g->b);
}

void cs2_predg3z_from_pquvc(struct cs2_predg3z_s *g, const struct cs2_vec3z_s *p, const struct cs2_vec3z_s *q, const struct cs2_vec3z_s *u, const struct cs2_vec3z_s *v, mpz_srcptr c, mpz_srcptr alpha, mpz_srcptr beta)
{
    mpz_t pu, qv, lu2, lq2, scale, m, tmp;
    struct cs2_vec3z_s pxu, vxq, sc_u, sc_q;
    struct cs2_predg3z_s out;

    mpz_init(pu); mpz_init(qv);
    mpz_init(lu2); mpz_init(lq2);
    mpz_init(scale); mpz_init(m); mpz_init(tmp);
    cs2_vec3z_init(&pxu); cs2_vec3z_init(&vxq);
    cs2_vec3z_init(&sc_u); cs2_vec3z_init(&sc_q);
    cs2_predg3z_init(&out);

    cs2_vec3z_dot(pu, p, u);
    cs2_vec3z_dot(qv, q, v);
    cs2_vec3z_sqlen(lu2, u);
    cs2_vec3z_sqlen(lq2, q);

    if (mpz_sgn(pu) != 0 || mpz_sgn(qv) != 0)
        CS2_PANIC_MSG("p,u and q,v must be orthogonal");
    if (mpz_sgn(lu2) <= 0 || mpz_sgn(lq2) <= 0)
        CS2_PANIC_MSG("u and q must be non-zero");

    /*
     * Clear both 1/|u|^2 and 1/|q|^2 cleanly by scaling (k, l) and (a, b) by M = |u|^2 * |q|^2:
     *   l = alpha * M * u + |q|^2 * (p x u),   k = l + M * u
     *   b = beta  * M * q + |u|^2 * (v x q),   a = b + M * q
     *   c_out = M^3 * c
     * Preserves (a_out, b_out, c_out) = M^3 * (a, b, c) identically in pure mpz_t.
     */
    mpz_mul(m, lu2, lq2);

    cs2_vec3z_cross(&pxu, p, u);
    cs2_vec3z_cross(&vxq, v, q);

    mpz_mul(scale, alpha, m);
    cs2_vec3z_mad2(&out.l, u, scale, &pxu, lq2);
    cs2_vec3z_mul(&sc_u, u, m);
    cs2_vec3z_add(&out.k, &out.l, &sc_u);

    mpz_mul(scale, beta, m);
    cs2_vec3z_mad2(&out.b, q, scale, &vxq, lu2);
    cs2_vec3z_mul(&sc_q, q, m);
    cs2_vec3z_add(&out.a, &out.b, &sc_q);

    mpz_mul(tmp, m, m);
    mpz_mul(tmp, tmp, m);
    mpz_mul(out.c, c, tmp);

    cs2_predg3z_copy(g, &out);

    mpz_clear(pu); mpz_clear(qv);
    mpz_clear(lu2); mpz_clear(lq2);
    mpz_clear(scale); mpz_clear(m); mpz_clear(tmp);
    cs2_vec3z_clear(&pxu); cs2_vec3z_clear(&vxq);
    cs2_vec3z_clear(&sc_u); cs2_vec3z_clear(&sc_q);
    cs2_predg3z_clear(&out);
}

const char *cs2_predgtype3z_str(enum cs2_predgtype3z_e pgt)
{
    switch (pgt)
    {
    case cs2_predgtype3z_improper: return "improper";
    case cs2_predgtype3z_ellipsoidal: return "ellipsoidal";
    case cs2_predgtype3z_toroidal: return "toroidal";
    case cs2_predgtype3z_COUNT: return 0;
    }

    return 0;
}

enum cs2_predgtype3z_e cs2_predg3z_type(const struct cs2_predg3z_s *pg)
{
    struct cs2_vec3z_s p, q, u, v;
    int pq, uv;
    enum cs2_predgtype3z_e t;
    cs2_vec3z_init(&p);
    cs2_vec3z_init(&q);
    cs2_vec3z_init(&u);
    cs2_vec3z_init(&v);
    cs2_predg3z_pquv(&p, &q, &u, &v, pg);
    pq = !cs2_vec3z_is_zero(&p) && !cs2_vec3z_is_zero(&q);
    uv = !cs2_vec3z_is_zero(&u) && !cs2_vec3z_is_zero(&v);
    if (pq && uv)
        t = cs2_predgtype3z_ellipsoidal;
    else if (pq || uv)
        t = cs2_predgtype3z_toroidal;
    else
        t = cs2_predgtype3z_improper;
    cs2_vec3z_clear(&p);
    cs2_vec3z_clear(&q);
    cs2_vec3z_clear(&u);
    cs2_vec3z_clear(&v);
    return t;
}

/* ---- Exact mpz_t 17-case classification helpers ---- */

/* Compare integer c against sqrt(A) + sqrt(B), A >= 0, B >= 0 */
static int _cs2_cmp_z_vs_sqrt_sum(mpz_srcptr c, mpz_srcptr A, mpz_srcptr B)
{
    int sc = mpz_sgn(c);
    mpz_t c2, t, t2, ab4;
    int res;

    if (sc <= 0)
    {
        if (sc == 0 && mpz_sgn(A) == 0 && mpz_sgn(B) == 0)
            return 0;
        return -1;
    }

    mpz_init(c2);
    mpz_init(t);
    mpz_init(t2);
    mpz_init(ab4);

    mpz_mul(c2, c, c);
    mpz_sub(t, c2, A);
    mpz_sub(t, t, B);

    if (mpz_sgn(t) <= 0)
    {
        if (mpz_sgn(t) == 0 && (mpz_sgn(A) == 0 || mpz_sgn(B) == 0))
            res = 0;
        else
            res = -1;
    }
    else
    {
        mpz_mul(t2, t, t);
        mpz_mul(ab4, A, B);
        mpz_mul_2exp(ab4, ab4, 2);
        res = mpz_cmp(t2, ab4);
    }

    mpz_clear(c2);
    mpz_clear(t);
    mpz_clear(t2);
    mpz_clear(ab4);
    return res;
}

/* Compare integer c against -(sqrt(A) + sqrt(B)) */
static int _cs2_cmp_z_vs_neg_sqrt_sum(mpz_srcptr c, mpz_srcptr A, mpz_srcptr B)
{
    mpz_t nc;
    int res;
    mpz_init(nc);
    mpz_neg(nc, c);
    res = -_cs2_cmp_z_vs_sqrt_sum(nc, A, B);
    mpz_clear(nc);
    return res;
}

/* Compare integer c against sqrt(A) - sqrt(B), A > 0, B > 0 */
static int _cs2_cmp_z_vs_sqrt_diff(mpz_srcptr c, mpz_srcptr A, mpz_srcptr B)
{
    int sdiff = mpz_cmp(A, B);
    int sc = mpz_sgn(c);
    mpz_t c2, t, t2, ab4;
    int res;

    if (sdiff == 0)
        return sc;
    if (sc == 0)
        return -sdiff;
    if ((sc > 0 && sdiff < 0) || (sc < 0 && sdiff > 0))
        return sc > 0 ? 1 : -1;

    mpz_init(c2);
    mpz_init(t);
    mpz_init(t2);
    mpz_init(ab4);

    mpz_mul(c2, c, c);
    mpz_add(t, A, B);
    mpz_sub(t, t, c2);

    if (mpz_sgn(t) <= 0)
    {
        res = sc > 0 ? 1 : -1;
    }
    else
    {
        mpz_mul(t2, t, t);
        mpz_mul(ab4, A, B);
        mpz_mul_2exp(ab4, ab4, 2);
        int cmp = mpz_cmp(ab4, t2);
        res = sc > 0 ? cmp : -cmp;
    }

    mpz_clear(c2);
    mpz_clear(t);
    mpz_clear(t2);
    mpz_clear(ab4);
    return res;
}

static enum cs2_predgparamtype3z_e _cs2_ellipsoidal_param_type_exact(mpz_srcptr A, mpz_srcptr B, mpz_srcptr c)
{
    int cmp_ab = mpz_cmp(A, B);

    if (cmp_ab == 0)
    {
        int cmp_neg_t = _cs2_cmp_z_vs_neg_sqrt_sum(c, A, B);
        int sc = mpz_sgn(c);
        int cmp_pos_t = _cs2_cmp_z_vs_sqrt_sum(c, A, B);

        if (cmp_neg_t == 0) return cs2_predgparamtype3z_a_pair_of_points;
        if (sc == 0)        return cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids;
        if (cmp_pos_t == 0) return cs2_predgparamtype3z_a_pair_of_points;
        if (cmp_neg_t < 0)  return cs2_predgparamtype3z_an_empty_set;
        if (sc < 0)         return cs2_predgparamtype3z_a_pair_of_separate_ellipsoids;
        if (cmp_pos_t < 0)  return cs2_predgparamtype3z_a_pair_of_separate_yz_caps;
        return cs2_predgparamtype3z_an_empty_set;
    }
    else if (cmp_ab < 0)
    {
        int cmp_neg_sum = _cs2_cmp_z_vs_neg_sqrt_sum(c, A, B);
        int cmp_a_sub_b = _cs2_cmp_z_vs_sqrt_diff(c, A, B);
        int cmp_b_sub_a = _cs2_cmp_z_vs_sqrt_diff(c, B, A);
        int cmp_pos_sum = _cs2_cmp_z_vs_sqrt_sum(c, A, B);

        if (cmp_neg_sum == 0) return cs2_predgparamtype3z_a_pair_of_points;
        if (cmp_a_sub_b == 0) return cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids;
        if (cmp_b_sub_a == 0) return cs2_predgparamtype3z_a_notched_y_barrel;
        if (cmp_pos_sum == 0) return cs2_predgparamtype3z_a_pair_of_points;
        if (cmp_neg_sum < 0)  return cs2_predgparamtype3z_an_empty_set;
        if (cmp_a_sub_b < 0)  return cs2_predgparamtype3z_a_pair_of_separate_ellipsoids;
        if (cmp_b_sub_a < 0)  return cs2_predgparamtype3z_a_y_barrel;
        if (cmp_pos_sum < 0)  return cs2_predgparamtype3z_a_pair_of_separate_yz_caps;
        return cs2_predgparamtype3z_an_empty_set;
    }
    else
    {
        int cmp_neg_sum = _cs2_cmp_z_vs_neg_sqrt_sum(c, A, B);
        int cmp_b_sub_a = _cs2_cmp_z_vs_sqrt_diff(c, B, A);
        int cmp_a_sub_b = _cs2_cmp_z_vs_sqrt_diff(c, A, B);
        int cmp_pos_sum = _cs2_cmp_z_vs_sqrt_sum(c, A, B);

        if (cmp_neg_sum == 0) return cs2_predgparamtype3z_a_pair_of_points;
        if (cmp_b_sub_a == 0) return cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids;
        if (cmp_a_sub_b == 0) return cs2_predgparamtype3z_a_notched_z_barrel;
        if (cmp_pos_sum == 0) return cs2_predgparamtype3z_a_pair_of_points;
        if (cmp_neg_sum < 0)  return cs2_predgparamtype3z_an_empty_set;
        if (cmp_b_sub_a < 0)  return cs2_predgparamtype3z_a_pair_of_separate_ellipsoids;
        if (cmp_a_sub_b < 0)  return cs2_predgparamtype3z_a_z_barrel;
        if (cmp_pos_sum < 0)  return cs2_predgparamtype3z_a_pair_of_separate_yz_caps;
        return cs2_predgparamtype3z_an_empty_set;
    }
}

static enum cs2_predgparamtype3z_e _cs2_toroidal_param_type_exact(mpz_srcptr A, mpz_srcptr B, mpz_srcptr c)
{
    mpz_t zero;
    mpz_init_set_si(zero, 0);

    if (mpz_sgn(A) == 0)
    {
        int cmp_neg = _cs2_cmp_z_vs_neg_sqrt_sum(c, zero, B);
        int cmp_pos = _cs2_cmp_z_vs_sqrt_sum(c, zero, B);
        mpz_clear(zero);

        if (cmp_neg < 0 || cmp_pos > 0) return cs2_predgparamtype3z_an_empty_set;
        if (cmp_neg == 0) return cs2_predgparamtype3z_a_yw_circle;
        if (cmp_pos == 0) return cs2_predgparamtype3z_a_xz_circle;
        return cs2_predgparamtype3z_a_xz_yw_torus;
    }
    else
    {
        int cmp_neg = _cs2_cmp_z_vs_neg_sqrt_sum(c, A, zero);
        int cmp_pos = _cs2_cmp_z_vs_sqrt_sum(c, A, zero);
        mpz_clear(zero);

        if (cmp_neg < 0 || cmp_pos > 0) return cs2_predgparamtype3z_an_empty_set;
        if (cmp_neg == 0) return cs2_predgparamtype3z_a_zw_circle;
        if (cmp_pos == 0) return cs2_predgparamtype3z_a_xy_circle;
        return cs2_predgparamtype3z_a_xy_zw_torus;
    }
}

enum cs2_predgparamtype3z_e cs2_predg3z_param_type(const struct cs2_predg3z_s *pg)
{
    struct cs2_vec3z_s p, q, u, v;
    mpz_t lp2, lq2, lu2, lv2, A, B;
    enum cs2_predgparamtype3z_e t;

    cs2_vec3z_init(&p); cs2_vec3z_init(&q);
    cs2_vec3z_init(&u); cs2_vec3z_init(&v);
    mpz_init(lp2); mpz_init(lq2); mpz_init(lu2); mpz_init(lv2);
    mpz_init(A); mpz_init(B);

    cs2_predg3z_pquv(&p, &q, &u, &v, pg);
    cs2_vec3z_sqlen(lp2, &p); cs2_vec3z_sqlen(lq2, &q);
    cs2_vec3z_sqlen(lu2, &u); cs2_vec3z_sqlen(lv2, &v);
    mpz_mul(A, lp2, lq2);
    mpz_mul(B, lu2, lv2);

    if (mpz_sgn(A) != 0 && mpz_sgn(B) != 0)
        t = _cs2_ellipsoidal_param_type_exact(A, B, pg->c);
    else if (mpz_sgn(A) != 0 || mpz_sgn(B) != 0)
        t = _cs2_toroidal_param_type_exact(A, B, pg->c);
    else
        t = cs2_predgparamtype3z_an_empty_set;

    cs2_vec3z_clear(&p); cs2_vec3z_clear(&q);
    cs2_vec3z_clear(&u); cs2_vec3z_clear(&v);
    mpz_clear(lp2); mpz_clear(lq2); mpz_clear(lu2); mpz_clear(lv2);
    mpz_clear(A); mpz_clear(B);

    return t;
}

/* ---- Exact arithmetic in Z[sqrt(a_sq), sqrt(b_sq)] ---- */

/* Sign of r + s * sqrt(rad) for integers r, s and rad >= 0 */
static int _cs2_quad1_sgn(mpz_srcptr r, mpz_srcptr s, mpz_srcptr rad)
{
    int sr = mpz_sgn(r);
    int ss = mpz_sgn(s);
    mpz_t r2, s2;
    int c;

    if (mpz_sgn(rad) == 0 || ss == 0)
        return sr;

    if (sr == 0)
        return ss;

    if (sr == ss)
        return sr;

    mpz_init(r2);
    mpz_init(s2);

    mpz_mul(r2, r, r);
    mpz_mul(s2, s, s);
    mpz_mul(s2, s2, rad);

    c = mpz_cmp(r2, s2);

    mpz_clear(r2);
    mpz_clear(s2);

    if (c == 0)
        return 0;

    return (c > 0) ? sr : ss;
}

void cs2_predgctx3z_init(struct cs2_predgctx3z_s *ctx)
{
    mpz_init(ctx->a_sq);
    mpz_init(ctx->b_sq);
    mpz_init(ctx->ab_sq);
}

void cs2_predgctx3z_clear(struct cs2_predgctx3z_s *ctx)
{
    mpz_clear(ctx->a_sq);
    mpz_clear(ctx->b_sq);
    mpz_clear(ctx->ab_sq);
}

void cs2_predgctx3z_set(struct cs2_predgctx3z_s *ctx, mpz_srcptr a, mpz_srcptr b)
{
    if (mpz_sgn(a) < 0 || mpz_sgn(b) < 0)
        CS2_PANIC_MSG("radicands must be non-negative");
    mpz_set(ctx->a_sq, a);
    mpz_set(ctx->b_sq, b);
    mpz_mul(ctx->ab_sq, a, b);
}

void cs2_predgnum3z_init(struct cs2_predgnum3z_s *x)
{
    mpz_init(x->c0);
    mpz_init(x->c1);
    mpz_init(x->c2);
    mpz_init(x->c3);
}

void cs2_predgnum3z_clear(struct cs2_predgnum3z_s *x)
{
    mpz_clear(x->c0);
    mpz_clear(x->c1);
    mpz_clear(x->c2);
    mpz_clear(x->c3);
}

void cs2_predgnum3z_zero(struct cs2_predgnum3z_s *x)
{
    mpz_set_si(x->c0, 0);
    mpz_set_si(x->c1, 0);
    mpz_set_si(x->c2, 0);
    mpz_set_si(x->c3, 0);
}

void cs2_predgnum3z_set_si(struct cs2_predgnum3z_s *x, long v)
{
    mpz_set_si(x->c0, v);
    mpz_set_si(x->c1, 0);
    mpz_set_si(x->c2, 0);
    mpz_set_si(x->c3, 0);
}

void cs2_predgnum3z_set_z(struct cs2_predgnum3z_s *x, mpz_srcptr v)
{
    mpz_set(x->c0, v);
    mpz_set_si(x->c1, 0);
    mpz_set_si(x->c2, 0);
    mpz_set_si(x->c3, 0);
}

void cs2_predgnum3z_set_basis(struct cs2_predgnum3z_s *x, mpz_srcptr c0, mpz_srcptr c1, mpz_srcptr c2, mpz_srcptr c3)
{
    mpz_set(x->c0, c0);
    mpz_set(x->c1, c1);
    mpz_set(x->c2, c2);
    mpz_set(x->c3, c3);
}

void cs2_predgnum3z_copy(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa)
{
    mpz_set(x->c0, xa->c0);
    mpz_set(x->c1, xa->c1);
    mpz_set(x->c2, xa->c2);
    mpz_set(x->c3, xa->c3);
}

void cs2_predgnum3z_neg(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa)
{
    mpz_neg(x->c0, xa->c0);
    mpz_neg(x->c1, xa->c1);
    mpz_neg(x->c2, xa->c2);
    mpz_neg(x->c3, xa->c3);
}

void cs2_predgnum3z_add(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb)
{
    mpz_add(x->c0, xa->c0, xb->c0);
    mpz_add(x->c1, xa->c1, xb->c1);
    mpz_add(x->c2, xa->c2, xb->c2);
    mpz_add(x->c3, xa->c3, xb->c3);
}

void cs2_predgnum3z_sub(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb)
{
    mpz_sub(x->c0, xa->c0, xb->c0);
    mpz_sub(x->c1, xa->c1, xb->c1);
    mpz_sub(x->c2, xa->c2, xb->c2);
    mpz_sub(x->c3, xa->c3, xb->c3);
}

void cs2_predgnum3z_mul(struct cs2_predgnum3z_s *x, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb)
{
    mpz_t r0, r1, r2, r3, t;
    mpz_init(r0);
    mpz_init(r1);
    mpz_init(r2);
    mpz_init(r3);
    mpz_init(t);

    /* r0 = x0*y0 + x1*y1*a + x2*y2*b + x3*y3*ab */
    mpz_mul(r0, xa->c0, xb->c0);
    mpz_mul(t, xa->c1, xb->c1); mpz_mul(t, t, ctx->a_sq);  mpz_add(r0, r0, t);
    mpz_mul(t, xa->c2, xb->c2); mpz_mul(t, t, ctx->b_sq);  mpz_add(r0, r0, t);
    mpz_mul(t, xa->c3, xb->c3); mpz_mul(t, t, ctx->ab_sq); mpz_add(r0, r0, t);

    /* r1 = x0*y1 + x1*y0 + (x2*y3 + x3*y2)*b */
    mpz_mul(r1, xa->c0, xb->c1);
    mpz_mul(t, xa->c1, xb->c0); mpz_add(r1, r1, t);
    mpz_mul(t, xa->c2, xb->c3); mpz_addmul(r1, t, ctx->b_sq);
    mpz_mul(t, xa->c3, xb->c2); mpz_addmul(r1, t, ctx->b_sq);

    /* r2 = x0*y2 + x2*y0 + (x1*y3 + x3*y1)*a */
    mpz_mul(r2, xa->c0, xb->c2);
    mpz_mul(t, xa->c2, xb->c0); mpz_add(r2, r2, t);
    mpz_mul(t, xa->c1, xb->c3); mpz_addmul(r2, t, ctx->a_sq);
    mpz_mul(t, xa->c3, xb->c1); mpz_addmul(r2, t, ctx->a_sq);

    /* r3 = x0*y3 + x3*y0 + x1*y2 + x2*y1 */
    mpz_mul(r3, xa->c0, xb->c3);
    mpz_addmul(r3, xa->c3, xb->c0);
    mpz_addmul(r3, xa->c1, xb->c2);
    mpz_addmul(r3, xa->c2, xb->c1);

    mpz_set(x->c0, r0);
    mpz_set(x->c1, r1);
    mpz_set(x->c2, r2);
    mpz_set(x->c3, r3);

    mpz_clear(r0);
    mpz_clear(r1);
    mpz_clear(r2);
    mpz_clear(r3);
    mpz_clear(t);
}

void cs2_predgnum3z_mul_z(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, mpz_srcptr s)
{
    mpz_mul(x->c0, xa->c0, s);
    mpz_mul(x->c1, xa->c1, s);
    mpz_mul(x->c2, xa->c2, s);
    mpz_mul(x->c3, xa->c3, s);
}

void cs2_predgnum3z_mul_2exp(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, mp_bitcnt_t op)
{
    mpz_mul_2exp(x->c0, xa->c0, op);
    mpz_mul_2exp(x->c1, xa->c1, op);
    mpz_mul_2exp(x->c2, xa->c2, op);
    mpz_mul_2exp(x->c3, xa->c3, op);
}

void cs2_predgnum3z_sq(struct cs2_predgnum3z_s *x, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *xa)
{
    cs2_predgnum3z_mul(x, ctx, xa, xa);
}

int cs2_predgnum3z_sgn(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x)
{
    /* x = X + Y*sqrt(b), X = c0 + c1*sqrt(a), Y = c2 + c3*sqrt(a) */
    int sx = _cs2_quad1_sgn(x->c0, x->c1, ctx->a_sq);
    int sy = _cs2_quad1_sgn(x->c2, x->c3, ctx->a_sq);
    mpz_t X0, X1, Y0, Y1, D0, D1, t;
    int sd;

    if (mpz_sgn(ctx->b_sq) == 0 || sy == 0)
        return sx;

    if (sx == 0)
        return sy;

    if (sx == sy)
        return sx;

    mpz_init(X0); mpz_init(X1);
    mpz_init(Y0); mpz_init(Y1);
    mpz_init(D0); mpz_init(D1);
    mpz_init(t);

    /* X^2 = (c0^2 + c1^2*a) + (2*c0*c1)*sqrt(a) */
    mpz_mul(X0, x->c0, x->c0);
    mpz_mul(t, x->c1, x->c1); mpz_addmul(X0, t, ctx->a_sq);
    mpz_mul(X1, x->c0, x->c1); mpz_mul_2exp(X1, X1, 1);

    /* Y^2*b = (c2^2 + c3^2*a)*b + (2*c2*c3*b)*sqrt(a) */
    mpz_mul(Y0, x->c2, x->c2);
    mpz_mul(t, x->c3, x->c3); mpz_addmul(Y0, t, ctx->a_sq);
    mpz_mul(Y0, Y0, ctx->b_sq);
    mpz_mul(Y1, x->c2, x->c3); mpz_mul_2exp(Y1, Y1, 1); mpz_mul(Y1, Y1, ctx->b_sq);

    mpz_sub(D0, X0, Y0);
    mpz_sub(D1, X1, Y1);

    sd = _cs2_quad1_sgn(D0, D1, ctx->a_sq);

    mpz_clear(X0); mpz_clear(X1);
    mpz_clear(Y0); mpz_clear(Y1);
    mpz_clear(D0); mpz_clear(D1);
    mpz_clear(t);

    return sx * sd;
}

int cs2_predgnum3z_is_zero(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x)
{
    return cs2_predgnum3z_sgn(ctx, x) == 0;
}

int cs2_predgnum3z_cmp(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb)
{
    struct cs2_predgnum3z_s d;
    int s;
    cs2_predgnum3z_init(&d);
    cs2_predgnum3z_sub(&d, xa, xb);
    s = cs2_predgnum3z_sgn(ctx, &d);
    cs2_predgnum3z_clear(&d);
    return s;
}

void cs2_predgnum3z_to_mpf(mpf_ptr out, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x, mp_bitcnt_t prec)
{
    mp_bitcnt_t wprec;
    mpf_t fa, fb, sa, sb, sab, fc, term, acc, max_term;

    if (cs2_predgnum3z_is_zero(ctx, x))
    {
        mpf_set_si(out, 0);
        return;
    }

    wprec = prec + 128;
    for (;;)
    {
        long exp_max = 0, exp_acc = 0;

        mpf_init2(fa, wprec); mpf_init2(fb, wprec);
        mpf_init2(sa, wprec); mpf_init2(sb, wprec); mpf_init2(sab, wprec);
        mpf_init2(fc, wprec); mpf_init2(term, wprec);
        mpf_init2(acc, wprec); mpf_init2(max_term, wprec);

        mpf_set_z(fa, ctx->a_sq);
        mpf_set_z(fb, ctx->b_sq);
        if (mpf_sgn(fa) > 0) mpf_sqrt(sa, fa); else mpf_set_si(sa, 0);
        if (mpf_sgn(fb) > 0) mpf_sqrt(sb, fb); else mpf_set_si(sb, 0);
        mpf_mul(sab, sa, sb);

        mpf_set_z(acc, x->c0);
        mpf_abs(max_term, acc);

        mpf_set_z(fc, x->c1); mpf_mul(term, fc, sa);  mpf_add(acc, acc, term);
        mpf_abs(term, term); if (mpf_cmp(term, max_term) > 0) mpf_set(max_term, term);

        mpf_set_z(fc, x->c2); mpf_mul(term, fc, sb);  mpf_add(acc, acc, term);
        mpf_abs(term, term); if (mpf_cmp(term, max_term) > 0) mpf_set(max_term, term);

        mpf_set_z(fc, x->c3); mpf_mul(term, fc, sab); mpf_add(acc, acc, term);
        mpf_abs(term, term); if (mpf_cmp(term, max_term) > 0) mpf_set(max_term, term);

        if (mpf_sgn(acc) != 0)
        {
            mpf_get_d_2exp(&exp_max, max_term);
            mpf_get_d_2exp(&exp_acc, acc);
            long lost = (exp_max > exp_acc) ? (exp_max - exp_acc) : 0;

            if (wprec >= (mp_bitcnt_t)lost + prec + 16)
            {
                mpf_set(out, acc);
                mpf_clear(fa); mpf_clear(fb);
                mpf_clear(sa); mpf_clear(sb); mpf_clear(sab);
                mpf_clear(fc); mpf_clear(term);
                mpf_clear(acc); mpf_clear(max_term);
                return;
            }
        }

        mpf_clear(fa); mpf_clear(fb);
        mpf_clear(sa); mpf_clear(sb); mpf_clear(sab);
        mpf_clear(fc); mpf_clear(term);
        mpf_clear(acc); mpf_clear(max_term);
        wprec *= 2;
    }
}

double cs2_predgnum3z_to_double(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x)
{
    mpf_t f;
    double d;
    mpf_init2(f, 128);
    cs2_predgnum3z_to_mpf(f, ctx, x, 64);
    d = mpf_get_d(f);
    mpf_clear(f);
    return d;
}

void cs2_predgvec4z_init(struct cs2_predgvec4z_s *v)
{
    cs2_predgnum3z_init(&v->x);
    cs2_predgnum3z_init(&v->y);
    cs2_predgnum3z_init(&v->z);
    cs2_predgnum3z_init(&v->w);
}

void cs2_predgvec4z_clear(struct cs2_predgvec4z_s *v)
{
    cs2_predgnum3z_clear(&v->x);
    cs2_predgnum3z_clear(&v->y);
    cs2_predgnum3z_clear(&v->z);
    cs2_predgnum3z_clear(&v->w);
}

void cs2_predgvec4z_zero(struct cs2_predgvec4z_s *v)
{
    cs2_predgnum3z_zero(&v->x);
    cs2_predgnum3z_zero(&v->y);
    cs2_predgnum3z_zero(&v->z);
    cs2_predgnum3z_zero(&v->w);
}

void cs2_predgvec4z_set(struct cs2_predgvec4z_s *v, const struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *y, const struct cs2_predgnum3z_s *z, const struct cs2_predgnum3z_s *w)
{
    cs2_predgnum3z_copy(&v->x, x);
    cs2_predgnum3z_copy(&v->y, y);
    cs2_predgnum3z_copy(&v->z, z);
    cs2_predgnum3z_copy(&v->w, w);
}

void cs2_predgvec4z_copy(struct cs2_predgvec4z_s *v, const struct cs2_predgvec4z_s *va)
{
    cs2_predgnum3z_copy(&v->x, &va->x);
    cs2_predgnum3z_copy(&v->y, &va->y);
    cs2_predgnum3z_copy(&v->z, &va->z);
    cs2_predgnum3z_copy(&v->w, &va->w);
}

void cs2_predgvec4z_from_pin3z(struct cs2_predgvec4z_s *v, const struct cs2_pin3z_s *p)
{
    cs2_predgnum3z_set_z(&v->x, p->p12);
    cs2_predgnum3z_set_z(&v->y, p->p23);
    cs2_predgnum3z_set_z(&v->z, p->p31);
    cs2_predgnum3z_set_z(&v->w, p->p0);
}

void cs2_predgvec4z_mul(struct cs2_predgvec4z_s *v, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va, const struct cs2_predgnum3z_s *sa)
{
    struct cs2_predgnum3z_s s;
    cs2_predgnum3z_init(&s);
    cs2_predgnum3z_copy(&s, sa);
    cs2_predgnum3z_mul(&v->x, ctx, &va->x, &s);
    cs2_predgnum3z_mul(&v->y, ctx, &va->y, &s);
    cs2_predgnum3z_mul(&v->z, ctx, &va->z, &s);
    cs2_predgnum3z_mul(&v->w, ctx, &va->w, &s);
    cs2_predgnum3z_clear(&s);
}

void cs2_predgvec4z_mad2(struct cs2_predgvec4z_s *v, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va, const struct cs2_predgnum3z_s *sa, const struct cs2_predgvec4z_s *vb, const struct cs2_predgnum3z_s *sb)
{
    struct cs2_predgvec4z_s r;
    struct cs2_predgnum3z_s t1, t2;
    cs2_predgvec4z_init(&r);
    cs2_predgnum3z_init(&t1);
    cs2_predgnum3z_init(&t2);

    cs2_predgnum3z_mul(&t1, ctx, &va->x, sa); cs2_predgnum3z_mul(&t2, ctx, &vb->x, sb); cs2_predgnum3z_add(&r.x, &t1, &t2);
    cs2_predgnum3z_mul(&t1, ctx, &va->y, sa); cs2_predgnum3z_mul(&t2, ctx, &vb->y, sb); cs2_predgnum3z_add(&r.y, &t1, &t2);
    cs2_predgnum3z_mul(&t1, ctx, &va->z, sa); cs2_predgnum3z_mul(&t2, ctx, &vb->z, sb); cs2_predgnum3z_add(&r.z, &t1, &t2);
    cs2_predgnum3z_mul(&t1, ctx, &va->w, sa); cs2_predgnum3z_mul(&t2, ctx, &vb->w, sb); cs2_predgnum3z_add(&r.w, &t1, &t2);

    cs2_predgvec4z_copy(v, &r);
    cs2_predgvec4z_clear(&r);
    cs2_predgnum3z_clear(&t1);
    cs2_predgnum3z_clear(&t2);
}

void cs2_predgvec4z_dot(struct cs2_predgnum3z_s *s, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va, const struct cs2_predgvec4z_s *vb)
{
    struct cs2_predgnum3z_s sum, t;
    cs2_predgnum3z_init(&sum);
    cs2_predgnum3z_init(&t);

    cs2_predgnum3z_mul(&sum, ctx, &va->x, &vb->x);
    cs2_predgnum3z_mul(&t, ctx, &va->y, &vb->y); cs2_predgnum3z_add(&sum, &sum, &t);
    cs2_predgnum3z_mul(&t, ctx, &va->z, &vb->z); cs2_predgnum3z_add(&sum, &sum, &t);
    cs2_predgnum3z_mul(&t, ctx, &va->w, &vb->w); cs2_predgnum3z_add(s, &sum, &t);

    cs2_predgnum3z_clear(&sum);
    cs2_predgnum3z_clear(&t);
}

void cs2_predgvec4z_sqlen(struct cs2_predgnum3z_s *s, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *v)
{
    cs2_predgvec4z_dot(s, ctx, v, v);
}

void cs2_predgvec4z_to_vec4f(struct cs2_vec4f_s *v, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va)
{
    cs2_vec4f_set(v,
                  cs2_predgnum3z_to_double(ctx, &va->x),
                  cs2_predgnum3z_to_double(ctx, &va->y),
                  cs2_predgnum3z_to_double(ctx, &va->z),
                  cs2_predgnum3z_to_double(ctx, &va->w));
}

/* ---- Pure Z[sqrt(A), sqrt(B)] orthogonal pinor eigenvectors ---- */

static int _cs2_predgvec4z_is_zero(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *v)
{
    return cs2_predgnum3z_is_zero(ctx, &v->x) &&
           cs2_predgnum3z_is_zero(ctx, &v->y) &&
           cs2_predgnum3z_is_zero(ctx, &v->z) &&
           cs2_predgnum3z_is_zero(ctx, &v->w);
}

static void _cs2_spinquad_zero_matrix(struct cs2_predgnum3z_s M[4][4], const struct cs2_predg3z_s *pg)
{
    struct cs2_predg3z_s g0;
    struct cs2_spinquad3z_s sq;
    mpz_t zero;
    mpz_init_set_si(zero, 0);
    cs2_predg3z_init(&g0);
    cs2_spinquad3z_init(&sq);

    cs2_predg3z_set(&g0, &pg->k, &pg->l, &pg->a, &pg->b, zero);
    cs2_spinquad3z_from_predg3z(&sq, &g0);

    cs2_predgnum3z_set_z(&M[0][0], sq.a11); cs2_predgnum3z_set_z(&M[0][1], sq.a12); cs2_predgnum3z_set_z(&M[0][2], sq.a13); cs2_predgnum3z_set_z(&M[0][3], sq.a14);
    cs2_predgnum3z_set_z(&M[1][0], sq.a12); cs2_predgnum3z_set_z(&M[1][1], sq.a22); cs2_predgnum3z_set_z(&M[1][2], sq.a23); cs2_predgnum3z_set_z(&M[1][3], sq.a24);
    cs2_predgnum3z_set_z(&M[2][0], sq.a13); cs2_predgnum3z_set_z(&M[2][1], sq.a23); cs2_predgnum3z_set_z(&M[2][2], sq.a33); cs2_predgnum3z_set_z(&M[2][3], sq.a34);
    cs2_predgnum3z_set_z(&M[3][0], sq.a14); cs2_predgnum3z_set_z(&M[3][1], sq.a24); cs2_predgnum3z_set_z(&M[3][2], sq.a34); cs2_predgnum3z_set_z(&M[3][3], sq.a44);

    mpz_clear(zero);
    cs2_predg3z_clear(&g0);
    cs2_spinquad3z_clear(&sq);
}

static void _cs2_mat4_mul_predgnum3z(struct cs2_predgnum3z_s C[4][4], const struct cs2_predgctx3z_s *ctx,
                                struct cs2_predgnum3z_s A[4][4], struct cs2_predgnum3z_s B[4][4])
{
    struct cs2_predgnum3z_s R[4][4], acc, t;
    cs2_predgnum3z_init(&acc);
    cs2_predgnum3z_init(&t);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            cs2_predgnum3z_init(&R[i][j]);

    for (int i = 0; i < 4; ++i)
    {
        for (int j = 0; j < 4; ++j)
        {
            cs2_predgnum3z_zero(&acc);
            for (int k = 0; k < 4; ++k)
            {
                cs2_predgnum3z_mul(&t, ctx, &A[i][k], &B[k][j]);
                cs2_predgnum3z_add(&acc, &acc, &t);
            }
            cs2_predgnum3z_copy(&R[i][j], &acc);
        }
    }

    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
        {
            cs2_predgnum3z_copy(&C[i][j], &R[i][j]);
            cs2_predgnum3z_clear(&R[i][j]);
        }
    cs2_predgnum3z_clear(&acc);
    cs2_predgnum3z_clear(&t);
}

/* Fallback projector prod_{j != idx} (Q0 - e0_j I) for any simple or repeated eigenspace */
static void _cs2_calc_eigenspace_from_matrix(struct cs2_predgvec4z_s *w1, struct cs2_predgvec4z_s *w2,
                                             const struct cs2_predgctx3z_s *ctx,
                                             struct cs2_predgnum3z_s Q0[4][4],
                                             const struct cs2_predgnum3z_s e0[4], int idx, int want_two)
{
    struct cs2_predgnum3z_s P[4][4], F[4][4];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
        {
            cs2_predgnum3z_init(&P[i][j]);
            cs2_predgnum3z_init(&F[i][j]);
            cs2_predgnum3z_set_si(&P[i][j], i == j ? 1 : 0);
        }

    for (int k = 0; k < 4; ++k)
    {
        if (k == idx)
            continue;
        if (cs2_predgnum3z_cmp(ctx, &e0[k], &e0[idx]) == 0)
            continue;
        int dup = 0;
        for (int prev = 0; prev < k; ++prev)
            if (prev != idx && cs2_predgnum3z_cmp(ctx, &e0[prev], &e0[k]) == 0)
                dup = 1;
        if (dup)
            continue;

        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
            {
                if (i == j)
                    cs2_predgnum3z_sub(&F[i][j], &Q0[i][j], &e0[k]);
                else
                    cs2_predgnum3z_copy(&F[i][j], &Q0[i][j]);
            }
        _cs2_mat4_mul_predgnum3z(P, ctx, P, F);
    }

    int found1 = 0;
    struct cs2_predgvec4z_s col;
    cs2_predgvec4z_init(&col);

    for (int j = 0; j < 4; ++j)
    {
        cs2_predgvec4z_set(&col, &P[0][j], &P[1][j], &P[2][j], &P[3][j]);
        if (_cs2_predgvec4z_is_zero(ctx, &col))
            continue;

        if (!found1)
        {
            cs2_predgvec4z_copy(w1, &col);
            found1 = 1;
            if (!want_two)
                break;
        }
        else
        {
            struct cs2_predgnum3z_s sq, d, nd;
            cs2_predgnum3z_init(&sq); cs2_predgnum3z_init(&d); cs2_predgnum3z_init(&nd);
            cs2_predgvec4z_sqlen(&sq, ctx, w1);
            cs2_predgvec4z_dot(&d, ctx, w1, &col);
            cs2_predgnum3z_neg(&nd, &d);
            cs2_predgvec4z_mad2(w2, ctx, &col, &sq, w1, &nd);
            cs2_predgnum3z_clear(&sq); cs2_predgnum3z_clear(&d); cs2_predgnum3z_clear(&nd);

            if (!_cs2_predgvec4z_is_zero(ctx, w2))
                break;
        }
    }

    cs2_predgvec4z_clear(&col);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
        {
            cs2_predgnum3z_clear(&P[i][j]);
            cs2_predgnum3z_clear(&F[i][j]);
        }
}

static void _cs2_calc_ellipsoidal_eigenvector_z(struct cs2_predgvec4z_s *w, const struct cs2_predgctx3z_s *ctx,
                                                const struct cs2_pin3z_s *cl_pq, const struct cs2_pin3z_s *cl_uv,
                                                const struct cs2_pin3z_s *cl_cr,
                                                const struct cs2_predgnum3z_s *qa, const struct cs2_predgnum3z_s *qb,
                                                const struct cs2_predgnum3z_s *qab,
                                                int sa, int sb)
{
    /*
     * Scale wp by ab = sqrt(A*B) > 0:
     *   w = ab * (0,0,0,1) + (sa*sb) * cl(p x u, q x v) - sa * b * cl(p, q) - sb * a * cl(u, v)
     * Lives strictly inside Z[sqrt(A), sqrt(B)]^4 with zero divisions or nested roots.
     */
    struct cs2_predgvec4z_s v_pq, v_uv, v_cr, v_one;
    struct cs2_predgnum3z_s s_cr, s_pq, s_uv, zero, one, neg_qb, neg_qa;

    cs2_predgvec4z_init(&v_pq); cs2_predgvec4z_init(&v_uv);
    cs2_predgvec4z_init(&v_cr); cs2_predgvec4z_init(&v_one);
    cs2_predgnum3z_init(&s_cr); cs2_predgnum3z_init(&s_pq); cs2_predgnum3z_init(&s_uv);
    cs2_predgnum3z_init(&zero); cs2_predgnum3z_init(&one);
    cs2_predgnum3z_init(&neg_qb); cs2_predgnum3z_init(&neg_qa);

    cs2_predgvec4z_from_pin3z(&v_pq, cl_pq);
    cs2_predgvec4z_from_pin3z(&v_uv, cl_uv);
    cs2_predgvec4z_from_pin3z(&v_cr, cl_cr);
    cs2_predgnum3z_zero(&zero);
    cs2_predgnum3z_set_si(&one, 1);
    cs2_predgvec4z_set(&v_one, &zero, &zero, &zero, qab);

    cs2_predgnum3z_set_si(&s_cr, sa * sb);
    cs2_predgnum3z_neg(&neg_qb, qb);
    cs2_predgnum3z_neg(&neg_qa, qa);
    if (sa > 0) cs2_predgnum3z_copy(&s_pq, &neg_qb); else cs2_predgnum3z_copy(&s_pq, qb);
    if (sb > 0) cs2_predgnum3z_copy(&s_uv, &neg_qa); else cs2_predgnum3z_copy(&s_uv, qa);

    cs2_predgvec4z_mad2(w, ctx, &v_one, &one, &v_cr, &s_cr);
    cs2_predgvec4z_mad2(w, ctx, w, &one, &v_pq, &s_pq);
    cs2_predgvec4z_mad2(w, ctx, w, &one, &v_uv, &s_uv);

    cs2_predgvec4z_clear(&v_pq); cs2_predgvec4z_clear(&v_uv);
    cs2_predgvec4z_clear(&v_cr); cs2_predgvec4z_clear(&v_one);
    cs2_predgnum3z_clear(&s_cr); cs2_predgnum3z_clear(&s_pq); cs2_predgnum3z_clear(&s_uv);
    cs2_predgnum3z_clear(&zero); cs2_predgnum3z_clear(&one);
    cs2_predgnum3z_clear(&neg_qb); cs2_predgnum3z_clear(&neg_qa);
}

static void _cs2_calc_ellipsoidal_aligned_eigenvectors_z(struct cs2_predgvec4z_s ev[4], const struct cs2_predgctx3z_s *ctx,
                                                         const struct cs2_vec3z_s *p, const struct cs2_vec3z_s *q,
                                                         const struct cs2_predgnum3z_s *qa, mpz_srcptr lq2,
                                                         int sgn_uv, struct cs2_predgnum3z_s Q0[4][4], const struct cs2_predgnum3z_s e0[4])
{
    struct cs2_vec3z_s n;
    struct cs2_pin3z_s pq, qn, np;
    struct cs2_predgvec4z_s v_pq, v_qn, v_np, v_one, p0, p1, p2, p3;
    struct cs2_predgnum3z_s zero, one, neg_one, q_lq2, neg_lq2;

    cs2_vec3z_init(&n);
    cs2_pin3z_init(&pq); cs2_pin3z_init(&qn); cs2_pin3z_init(&np);
    cs2_predgvec4z_init(&v_pq); cs2_predgvec4z_init(&v_qn); cs2_predgvec4z_init(&v_np);
    cs2_predgvec4z_init(&v_one);
    cs2_predgvec4z_init(&p0); cs2_predgvec4z_init(&p1);
    cs2_predgvec4z_init(&p2); cs2_predgvec4z_init(&p3);
    cs2_predgnum3z_init(&zero); cs2_predgnum3z_init(&one); cs2_predgnum3z_init(&neg_one);
    cs2_predgnum3z_init(&q_lq2); cs2_predgnum3z_init(&neg_lq2);

    cs2_vec3z_cross(&n, p, q);
    if (cs2_vec3z_is_zero(&n))
        _cs2_calc_r(&n, p);

    cs2_vec3z_cl(&pq, p, q);
    cs2_vec3z_cl(&qn, q, &n);
    cs2_vec3z_cl(&np, &n, p);

    cs2_predgvec4z_from_pin3z(&v_pq, &pq);
    cs2_predgvec4z_from_pin3z(&v_qn, &qn);
    cs2_predgvec4z_from_pin3z(&v_np, &np);

    cs2_predgnum3z_zero(&zero);
    cs2_predgnum3z_set_si(&one, 1);
    cs2_predgnum3z_set_si(&neg_one, -1);
    cs2_predgnum3z_set_z(&q_lq2, lq2);
    cs2_predgnum3z_neg(&neg_lq2, &q_lq2);
    cs2_predgvec4z_set(&v_one, &zero, &zero, &zero, qa);

    /* p0 = a*cl(q,n) - |q|^2*cl(n,p), p3 = a*cl(q,n) + |q|^2*cl(n,p) */
    cs2_predgvec4z_mad2(&p0, ctx, &v_qn, qa, &v_np, &neg_lq2);
    cs2_predgvec4z_mad2(&p3, ctx, &v_qn, qa, &v_np, &q_lq2);

    /* p1 = a*(0,0,0,1) - cl(p,q), p2 = a*(0,0,0,1) + cl(p,q) */
    cs2_predgvec4z_mad2(&p1, ctx, &v_one, &one, &v_pq, &neg_one);
    cs2_predgvec4z_mad2(&p2, ctx, &v_one, &one, &v_pq, &one);

    if (sgn_uv > 0)
    {
        cs2_predgvec4z_copy(&ev[0], &p0);
        cs2_predgvec4z_copy(&ev[1], &p1);
        cs2_predgvec4z_copy(&ev[2], &p2);
        cs2_predgvec4z_copy(&ev[3], &p3);
    }
    else
    {
        cs2_predgvec4z_copy(&ev[0], &p1);
        cs2_predgvec4z_copy(&ev[1], &p0);
        cs2_predgvec4z_copy(&ev[2], &p3);
        cs2_predgvec4z_copy(&ev[3], &p2);
    }

    for (int i = 0; i < 4; ++i)
    {
        if (!_cs2_predgvec4z_is_zero(ctx, &ev[i]))
            continue;

        int partner = -1;
        for (int j = i + 1; j < 4; ++j)
        {
            if (cs2_predgnum3z_cmp(ctx, &e0[j], &e0[i]) == 0 && _cs2_predgvec4z_is_zero(ctx, &ev[j]))
            {
                partner = j;
                break;
            }
        }

        if (partner >= 0)
            _cs2_calc_eigenspace_from_matrix(&ev[i], &ev[partner], ctx, Q0, e0, i, 1);
        else
            _cs2_calc_eigenspace_from_matrix(&ev[i], 0, ctx, Q0, e0, i, 0);
    }

    cs2_vec3z_clear(&n);
    cs2_pin3z_clear(&pq); cs2_pin3z_clear(&qn); cs2_pin3z_clear(&np);
    cs2_predgvec4z_clear(&v_pq); cs2_predgvec4z_clear(&v_qn); cs2_predgvec4z_clear(&v_np);
    cs2_predgvec4z_clear(&v_one);
    cs2_predgvec4z_clear(&p0); cs2_predgvec4z_clear(&p1);
    cs2_predgvec4z_clear(&p2); cs2_predgvec4z_clear(&p3);
    cs2_predgnum3z_clear(&zero); cs2_predgnum3z_clear(&one); cs2_predgnum3z_clear(&neg_one);
    cs2_predgnum3z_clear(&q_lq2); cs2_predgnum3z_clear(&neg_lq2);
}

static void _cs2_calc_toroidal_eigenplane_z(struct cs2_predgvec4z_s *w1, struct cs2_predgvec4z_s *w2,
                                            const struct cs2_predgctx3z_s *ctx,
                                            const struct cs2_vec3z_s *p, const struct cs2_vec3z_s *q,
                                            const struct cs2_predgnum3z_s *qr, int sa,
                                            struct cs2_predgnum3z_s Q0[4][4], const struct cs2_predgnum3z_s e0[4], int eig_idx)
{
    /*
     * Clear |p| * |q|^2:
     *   P = |q|^2 * p  in Z^3,   Q = sa * r * q  in Z[sqrt(r^2)]^3
     * so zu, zv, and division-free Gram-Schmidt ozv = ||zu||^2 * zv - (zu.zv) * zu
     * stay strictly inside Z[sqrt(a_sq), sqrt(b_sq)]^4.
     * Fallback to matrix projector (Q0 - e0_other I) if zu == 0 or ozv == 0.
     */
    mpz_t lq2, tmp;
    struct cs2_predgnum3z_s Px, Py, Pz, Qx, Qy, Qz, zero, sq, dot, ndot, sr;
    struct cs2_predgvec4z_s zu, zv;

    mpz_init(lq2); mpz_init(tmp);
    cs2_predgnum3z_init(&Px); cs2_predgnum3z_init(&Py); cs2_predgnum3z_init(&Pz);
    cs2_predgnum3z_init(&Qx); cs2_predgnum3z_init(&Qy); cs2_predgnum3z_init(&Qz);
    cs2_predgnum3z_init(&zero); cs2_predgnum3z_init(&sq); cs2_predgnum3z_init(&dot);
    cs2_predgnum3z_init(&ndot); cs2_predgnum3z_init(&sr);
    cs2_predgvec4z_init(&zu); cs2_predgvec4z_init(&zv);

    cs2_vec3z_sqlen(lq2, q);
    mpz_mul(tmp, lq2, p->x); cs2_predgnum3z_set_z(&Px, tmp);
    mpz_mul(tmp, lq2, p->y); cs2_predgnum3z_set_z(&Py, tmp);
    mpz_mul(tmp, lq2, p->z); cs2_predgnum3z_set_z(&Pz, tmp);

    if (sa > 0) cs2_predgnum3z_copy(&sr, qr); else cs2_predgnum3z_neg(&sr, qr);
    cs2_predgnum3z_mul_z(&Qx, &sr, q->x);
    cs2_predgnum3z_mul_z(&Qy, &sr, q->y);
    cs2_predgnum3z_mul_z(&Qz, &sr, q->z);

    cs2_predgnum3z_zero(&zero);

    /* zu = (+Py + Qy, 0, -Pz - Qz, -Px + Qx) */
    cs2_predgnum3z_add(&zu.x, &Py, &Qy);
    cs2_predgnum3z_copy(&zu.y, &zero);
    cs2_predgnum3z_add(&zu.z, &Pz, &Qz); cs2_predgnum3z_neg(&zu.z, &zu.z);
    cs2_predgnum3z_sub(&zu.w, &Qx, &Px);

    /* zv = (0, +Py + Qy, -Px - Qx, +Pz - Qz) */
    cs2_predgnum3z_copy(&zv.x, &zero);
    cs2_predgnum3z_add(&zv.y, &Py, &Qy);
    cs2_predgnum3z_add(&zv.z, &Px, &Qx); cs2_predgnum3z_neg(&zv.z, &zv.z);
    cs2_predgnum3z_sub(&zv.w, &Pz, &Qz);

    cs2_predgvec4z_sqlen(&sq, ctx, &zu);
    cs2_predgvec4z_dot(&dot, ctx, &zu, &zv);
    cs2_predgnum3z_neg(&ndot, &dot);

    cs2_predgvec4z_copy(w1, &zu);
    cs2_predgvec4z_mad2(w2, ctx, &zv, &sq, &zu, &ndot);

    if (_cs2_predgvec4z_is_zero(ctx, w1) || _cs2_predgvec4z_is_zero(ctx, w2))
        _cs2_calc_eigenspace_from_matrix(w1, w2, ctx, Q0, e0, eig_idx, 1);

    mpz_clear(lq2); mpz_clear(tmp);
    cs2_predgnum3z_clear(&Px); cs2_predgnum3z_clear(&Py); cs2_predgnum3z_clear(&Pz);
    cs2_predgnum3z_clear(&Qx); cs2_predgnum3z_clear(&Qy); cs2_predgnum3z_clear(&Qz);
    cs2_predgnum3z_clear(&zero); cs2_predgnum3z_clear(&sq); cs2_predgnum3z_clear(&dot);
    cs2_predgnum3z_clear(&ndot); cs2_predgnum3z_clear(&sr);
    cs2_predgvec4z_clear(&zu); cs2_predgvec4z_clear(&zv);
}

void cs2_predgparam3z_init(struct cs2_predgparam3z_s *pgp)
{
    cs2_predgctx3z_init(&pgp->ctx);
    cs2_vec3z_init(&pgp->p); cs2_vec3z_init(&pgp->q);
    cs2_vec3z_init(&pgp->u); cs2_vec3z_init(&pgp->v);
    mpz_init(pgp->a_sq);
    mpz_init(pgp->b_sq);
    mpz_init(pgp->c);
    cs2_predgnum3z_init(&pgp->a);
    cs2_predgnum3z_init(&pgp->b);

    for (int i = 0; i < 4; ++i)
    {
        cs2_predgvec4z_init(&pgp->ev[i]);
        cs2_predgnum3z_init(&pgp->ev_sqlen[i]);
        cs2_predgnum3z_init(&pgp->e[i]);
    }
}

void cs2_predgparam3z_clear(struct cs2_predgparam3z_s *pgp)
{
    for (int i = 0; i < 4; ++i)
    {
        cs2_predgvec4z_clear(&pgp->ev[i]);
        cs2_predgnum3z_clear(&pgp->ev_sqlen[i]);
        cs2_predgnum3z_clear(&pgp->e[i]);
    }
    cs2_predgnum3z_clear(&pgp->a);
    cs2_predgnum3z_clear(&pgp->b);
    mpz_clear(pgp->a_sq);
    mpz_clear(pgp->b_sq);
    mpz_clear(pgp->c);
    cs2_vec3z_clear(&pgp->p); cs2_vec3z_clear(&pgp->q);
    cs2_vec3z_clear(&pgp->u); cs2_vec3z_clear(&pgp->v);
    cs2_predgctx3z_clear(&pgp->ctx);
}

void cs2_predg3z_param(struct cs2_predgparam3z_s *pgp, const struct cs2_predg3z_s *pg)
{
    mpz_t lp2, lq2, lu2, lv2, zero, one;
    struct cs2_predgnum3z_s qab, quad_c, sum_ab, diff_ab;
    struct cs2_predgnum3z_s Q0[4][4], e0[4];

    mpz_init(lp2); mpz_init(lq2); mpz_init(lu2); mpz_init(lv2);
    mpz_init_set_si(zero, 0);
    mpz_init_set_si(one, 1);
    cs2_predgnum3z_init(&qab); cs2_predgnum3z_init(&quad_c);
    cs2_predgnum3z_init(&sum_ab); cs2_predgnum3z_init(&diff_ab);
    for (int i = 0; i < 4; ++i)
    {
        cs2_predgnum3z_init(&e0[i]);
        for (int j = 0; j < 4; ++j)
            cs2_predgnum3z_init(&Q0[i][j]);
    }

    cs2_predg3z_pquv(&pgp->p, &pgp->q, &pgp->u, &pgp->v, pg);
    cs2_vec3z_sqlen(lp2, &pgp->p); cs2_vec3z_sqlen(lq2, &pgp->q);
    cs2_vec3z_sqlen(lu2, &pgp->u); cs2_vec3z_sqlen(lv2, &pgp->v);
    mpz_mul(pgp->a_sq, lp2, lq2);
    mpz_mul(pgp->b_sq, lu2, lv2);
    mpz_set(pgp->c, pg->c);

    cs2_predgctx3z_set(&pgp->ctx, pgp->a_sq, pgp->b_sq);

    if (mpz_sgn(pgp->a_sq) != 0)
        cs2_predgnum3z_set_basis(&pgp->a, zero, one, zero, zero);
    else
        cs2_predgnum3z_zero(&pgp->a);

    if (mpz_sgn(pgp->b_sq) != 0)
        cs2_predgnum3z_set_basis(&pgp->b, zero, zero, one, zero);
    else
        cs2_predgnum3z_zero(&pgp->b);

    if (mpz_sgn(pgp->a_sq) != 0 && mpz_sgn(pgp->b_sq) != 0)
        cs2_predgnum3z_set_basis(&qab, zero, zero, zero, one);
    else
        cs2_predgnum3z_zero(&qab);

    /* parametrization type */
    if (mpz_sgn(pgp->a_sq) != 0 && mpz_sgn(pgp->b_sq) != 0)
        pgp->t = _cs2_ellipsoidal_param_type_exact(pgp->a_sq, pgp->b_sq, pgp->c);
    else if (mpz_sgn(pgp->a_sq) != 0 || mpz_sgn(pgp->b_sq) != 0)
        pgp->t = _cs2_toroidal_param_type_exact(pgp->a_sq, pgp->b_sq, pgp->c);
    else
        pgp->t = cs2_predgparamtype3z_an_empty_set;

    /* eigenvalues & unnormalized orthogonal eigenvectors in Z[sqrt(a_sq), sqrt(b_sq)] */
    if (mpz_sgn(pgp->a_sq) == 0 && mpz_sgn(pgp->b_sq) == 0)
    {
        struct cs2_predgnum3z_s qzero, qone;
        cs2_predgnum3z_init(&qzero); cs2_predgnum3z_init(&qone);
        cs2_predgnum3z_zero(&qzero);
        cs2_predgnum3z_set_si(&qone, 1);

        cs2_predgvec4z_set(&pgp->ev[0], &qone,  &qzero, &qzero, &qzero);
        cs2_predgvec4z_set(&pgp->ev[1], &qzero, &qone,  &qzero, &qzero);
        cs2_predgvec4z_set(&pgp->ev[2], &qzero, &qzero, &qone,  &qzero);
        cs2_predgvec4z_set(&pgp->ev[3], &qzero, &qzero, &qzero, &qone);

        for (int i = 0; i < 4; ++i)
            cs2_predgnum3z_set_z(&pgp->e[i], pgp->c);

        cs2_predgnum3z_clear(&qzero);
        cs2_predgnum3z_clear(&qone);
    }
    else
    {
        cs2_predgnum3z_set_z(&quad_c, pgp->c);
        cs2_predgnum3z_add(&sum_ab, &pgp->a, &pgp->b);
        cs2_predgnum3z_sub(&diff_ab, &pgp->a, &pgp->b);

        cs2_predgnum3z_neg(&e0[0], &sum_ab);
        cs2_predgnum3z_neg(&e0[1], &diff_ab);
        cs2_predgnum3z_copy(&e0[2], &diff_ab);
        cs2_predgnum3z_copy(&e0[3], &sum_ab);

        cs2_predgnum3z_sub(&pgp->e[0], &quad_c, &sum_ab);
        cs2_predgnum3z_sub(&pgp->e[1], &quad_c, &diff_ab);
        cs2_predgnum3z_add(&pgp->e[2], &quad_c, &diff_ab);
        cs2_predgnum3z_add(&pgp->e[3], &quad_c, &sum_ab);

        _cs2_spinquad_zero_matrix(Q0, pg);

        if (mpz_sgn(pgp->a_sq) != 0 && mpz_sgn(pgp->b_sq) != 0)
        {
            mpz_t dpv, dqu, dpv2, dqu2, pv_sq, qu_sq;
            mpz_init(dpv); mpz_init(dqu);
            mpz_init(dpv2); mpz_init(dqu2);
            mpz_init(pv_sq); mpz_init(qu_sq);

            cs2_vec3z_dot(dpv, &pgp->p, &pgp->v);
            cs2_vec3z_dot(dqu, &pgp->q, &pgp->u);
            mpz_mul(dpv2, dpv, dpv); mpz_mul(pv_sq, lp2, lv2);
            mpz_mul(dqu2, dqu, dqu); mpz_mul(qu_sq, lq2, lu2);

            if (mpz_cmp(dpv2, pv_sq) == 0 && mpz_cmp(dqu2, qu_sq) == 0)
            {
                int sgn_uv = mpz_sgn(dpv) * mpz_sgn(dqu);
                _cs2_calc_ellipsoidal_aligned_eigenvectors_z(pgp->ev, &pgp->ctx, &pgp->p, &pgp->q, &pgp->a, lq2, sgn_uv, Q0, e0);
            }
            else
            {
                struct cs2_vec3z_s pxu, qxv;
                struct cs2_pin3z_s cl_pq, cl_uv, cl_cr;
                cs2_vec3z_init(&pxu); cs2_vec3z_init(&qxv);
                cs2_pin3z_init(&cl_pq); cs2_pin3z_init(&cl_uv); cs2_pin3z_init(&cl_cr);

                cs2_vec3z_cross(&pxu, &pgp->p, &pgp->u);
                cs2_vec3z_cross(&qxv, &pgp->q, &pgp->v);
                cs2_vec3z_cl(&cl_pq, &pgp->p, &pgp->q);
                cs2_vec3z_cl(&cl_uv, &pgp->u, &pgp->v);
                cs2_vec3z_cl(&cl_cr, &pxu, &qxv);

                _cs2_calc_ellipsoidal_eigenvector_z(&pgp->ev[0], &pgp->ctx, &cl_pq, &cl_uv, &cl_cr, &pgp->a, &pgp->b, &qab,  1,  1);
                _cs2_calc_ellipsoidal_eigenvector_z(&pgp->ev[1], &pgp->ctx, &cl_pq, &cl_uv, &cl_cr, &pgp->a, &pgp->b, &qab,  1, -1);
                _cs2_calc_ellipsoidal_eigenvector_z(&pgp->ev[2], &pgp->ctx, &cl_pq, &cl_uv, &cl_cr, &pgp->a, &pgp->b, &qab, -1,  1);
                _cs2_calc_ellipsoidal_eigenvector_z(&pgp->ev[3], &pgp->ctx, &cl_pq, &cl_uv, &cl_cr, &pgp->a, &pgp->b, &qab, -1, -1);

                for (int i = 0; i < 4; ++i)
                {
                    if (!_cs2_predgvec4z_is_zero(&pgp->ctx, &pgp->ev[i]))
                        continue;

                    int partner = -1;
                    for (int j = i + 1; j < 4; ++j)
                    {
                        if (cs2_predgnum3z_cmp(&pgp->ctx, &e0[j], &e0[i]) == 0 && _cs2_predgvec4z_is_zero(&pgp->ctx, &pgp->ev[j]))
                        {
                            partner = j;
                            break;
                        }
                    }

                    if (partner >= 0)
                        _cs2_calc_eigenspace_from_matrix(&pgp->ev[i], &pgp->ev[partner], &pgp->ctx, Q0, e0, i, 1);
                    else
                        _cs2_calc_eigenspace_from_matrix(&pgp->ev[i], 0, &pgp->ctx, Q0, e0, i, 0);
                }

                cs2_vec3z_clear(&pxu); cs2_vec3z_clear(&qxv);
                cs2_pin3z_clear(&cl_pq); cs2_pin3z_clear(&cl_uv); cs2_pin3z_clear(&cl_cr);
            }

            mpz_clear(dpv); mpz_clear(dqu);
            mpz_clear(dpv2); mpz_clear(dqu2);
            mpz_clear(pv_sq); mpz_clear(qu_sq);
        }
        else if (mpz_sgn(pgp->a_sq) == 0)
        {
            _cs2_calc_toroidal_eigenplane_z(&pgp->ev[0], &pgp->ev[2], &pgp->ctx, &pgp->u, &pgp->v, &pgp->b,  1, Q0, e0, 0);
            _cs2_calc_toroidal_eigenplane_z(&pgp->ev[1], &pgp->ev[3], &pgp->ctx, &pgp->u, &pgp->v, &pgp->b, -1, Q0, e0, 1);
        }
        else
        {
            _cs2_calc_toroidal_eigenplane_z(&pgp->ev[0], &pgp->ev[1], &pgp->ctx, &pgp->p, &pgp->q, &pgp->a,  1, Q0, e0, 0);
            _cs2_calc_toroidal_eigenplane_z(&pgp->ev[2], &pgp->ev[3], &pgp->ctx, &pgp->p, &pgp->q, &pgp->a, -1, Q0, e0, 2);
        }
    }

    for (int i = 0; i < 4; ++i)
        cs2_predgvec4z_sqlen(&pgp->ev_sqlen[i], &pgp->ctx, &pgp->ev[i]);

    mpz_clear(lp2); mpz_clear(lq2); mpz_clear(lu2); mpz_clear(lv2);
    mpz_clear(zero); mpz_clear(one);
    cs2_predgnum3z_clear(&qab); cs2_predgnum3z_clear(&quad_c);
    cs2_predgnum3z_clear(&sum_ab); cs2_predgnum3z_clear(&diff_ab);
    for (int i = 0; i < 4; ++i)
    {
        cs2_predgnum3z_clear(&e0[i]);
        for (int j = 0; j < 4; ++j)
            cs2_predgnum3z_clear(&Q0[i][j]);
    }
}

/* ---- Pure mpz_t rational stereographic circle & half-circle ---- */

/* Full circle u = un/ud in [0, 1]: exact integers (ca, sa, da) with ca^2 + sa^2 == da^2 */
static void _cs2_rational_circle_z(mpz_ptr sa, mpz_ptr ca, mpz_ptr da, mpz_srcptr un, mpz_srcptr ud)
{
    mpz_t u2, pn, pd, pn2, pd2, t;
    mpz_init(u2); mpz_init(pn); mpz_init(pd);
    mpz_init(pn2); mpz_init(pd2); mpz_init(t);

    mpz_mul_2exp(u2, un, 1);
    mpz_set(pd, ud);
    mpz_mul(pd2, pd, pd);

    if (mpz_cmp(u2, ud) <= 0)
    {
        /* t = 4*un - ud => pn = 4*un - ud, pd = ud */
        mpz_mul_2exp(pn, un, 2);
        mpz_sub(pn, pn, ud);
        mpz_mul(pn2, pn, pn);

        mpz_add(da, pd2, pn2);
        mpz_mul(t, pn, pd);
        mpz_mul_2exp(t, t, 1);
        mpz_neg(ca, t);
        mpz_sub(sa, pd2, pn2);
    }
    else
    {
        /* t = 4*un - 3*ud */
        mpz_mul_2exp(pn, un, 2);
        mpz_mul_si(t, ud, 3);
        mpz_sub(pn, pn, t);
        mpz_mul(pn2, pn, pn);

        mpz_add(da, pd2, pn2);
        mpz_mul(t, pn, pd);
        mpz_mul_2exp(ca, t, 1);
        mpz_sub(sa, pn2, pd2);
    }

    mpz_clear(u2); mpz_clear(pn); mpz_clear(pd);
    mpz_clear(pn2); mpz_clear(pd2); mpz_clear(t);
}

/* Half circle v = vn/vd in [0, 1]: exact integers (cb, sb, db) with sb >= 0 and cb^2 + sb^2 == db^2 */
static void _cs2_rational_half_circle_z(mpz_ptr sb, mpz_ptr cb, mpz_ptr db, mpz_srcptr vn, mpz_srcptr vd)
{
    mpz_t qn, qd, qn2, qd2, t;
    mpz_init(qn); mpz_init(qd);
    mpz_init(qn2); mpz_init(qd2); mpz_init(t);

    mpz_mul_2exp(qn, vn, 1);
    mpz_sub(qn, qn, vd);
    mpz_set(qd, vd);

    mpz_mul(qn2, qn, qn);
    mpz_mul(qd2, qd, qd);

    mpz_add(db, qd2, qn2);
    mpz_mul(t, qn, qd);
    mpz_mul_2exp(t, t, 1);
    mpz_neg(cb, t);
    mpz_sub(sb, qd2, qn2);

    mpz_clear(qn); mpz_clear(qd);
    mpz_clear(qn2); mpz_clear(qd2); mpz_clear(t);
}

static void _cs2_set_signed_sq(struct cs2_predgnum3z_s *dst_sq, int *dst_sgn, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *val_sq, int sgn)
{
    cs2_predgnum3z_copy(dst_sq, val_sq);
    if (cs2_predgnum3z_is_zero(ctx, val_sq) || sgn == 0)
        *dst_sgn = 0;
    else
        *dst_sgn = (sgn > 0) ? 1 : -1;
}

static void _cs2_eval_local_an_empty_set(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    (void)sq; (void)sgn; (void)pp; (void)un; (void)ud; (void)vn; (void)vd; (void)domain_component;
    CS2_PANIC_MSG("empty set cannot be parametrized");
}

static void _cs2_eval_local_a_pair_of_points(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    (void)pp; (void)un; (void)ud; (void)vn; (void)vd;
    for (int i = 0; i < 4; ++i)
    {
        cs2_predgnum3z_zero(&sq[i]);
        sgn[i] = 0;
    }

    cs2_predgnum3z_set_si(&sq[3], 1);
    switch (domain_component)
    {
    case 0: sgn[3] =  1; break;
    case 1: sgn[3] = -1; break;
    default: CS2_PANIC_MSG("invalid component"); break;
    }
}

static void _cs2_eval_local_a_pair_of_separate_ellipsoids(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    const struct cs2_predgctx3z_s *ctx = &pp->ctx;
    mpz_t sa, ca, da, sb, cb, db, v_adj_n, tmp;
    int sgn0;
    struct cs2_predgnum3z_s quad_c, sum_ab, s, prod_ab, b_sum, a_sum, fac;
    struct cs2_predgnum3z_s q_sbca2, q_sbsa2, q_dacb2, q_dadb2, tot, sum3;

    mpz_init(sa); mpz_init(ca); mpz_init(da);
    mpz_init(sb); mpz_init(cb); mpz_init(db);
    mpz_init(v_adj_n); mpz_init(tmp);

    switch (domain_component)
    {
    case 0: sgn0 =  1; mpz_set(v_adj_n, vn); break;
    case 1: sgn0 = -1; mpz_sub(v_adj_n, vd, vn); break;
    default: sgn0 = 1; CS2_PANIC_MSG("invalid component"); break;
    }

    _cs2_rational_circle_z(sa, ca, da, un, ud);
    _cs2_rational_half_circle_z(sb, cb, db, v_adj_n, vd);

    cs2_predgnum3z_init(&quad_c); cs2_predgnum3z_init(&sum_ab); cs2_predgnum3z_init(&s);
    cs2_predgnum3z_init(&prod_ab); cs2_predgnum3z_init(&b_sum); cs2_predgnum3z_init(&a_sum); cs2_predgnum3z_init(&fac);
    cs2_predgnum3z_init(&q_sbca2); cs2_predgnum3z_init(&q_sbsa2); cs2_predgnum3z_init(&q_dacb2);
    cs2_predgnum3z_init(&q_dadb2); cs2_predgnum3z_init(&tot); cs2_predgnum3z_init(&sum3);

    cs2_predgnum3z_set_z(&quad_c, pp->c);
    cs2_predgnum3z_add(&sum_ab, &pp->a, &pp->b);
    cs2_predgnum3z_add(&s, &sum_ab, &quad_c);

    cs2_predgnum3z_mul(&prod_ab, ctx, &pp->a, &pp->b);
    cs2_predgnum3z_mul(&b_sum, ctx, &pp->b, &sum_ab);
    cs2_predgnum3z_mul(&a_sum, ctx, &pp->a, &sum_ab);

    /* Multiply local unit vector by positive scalar Da * Db * sqrt(2 * a * b * (a + b)) */
    mpz_mul(tmp, sb, ca); mpz_mul(tmp, tmp, tmp); cs2_predgnum3z_set_z(&q_sbca2, tmp);
    mpz_mul(tmp, sb, sa); mpz_mul(tmp, tmp, tmp); cs2_predgnum3z_set_z(&q_sbsa2, tmp);
    mpz_mul(tmp, da, cb); mpz_mul(tmp, tmp, tmp); cs2_predgnum3z_set_z(&q_dacb2, tmp);
    mpz_mul(tmp, da, db); mpz_mul(tmp, tmp, tmp); mpz_mul_2exp(tmp, tmp, 1); cs2_predgnum3z_set_z(&q_dadb2, tmp);

    /* sq[0] = (sb*ca)^2 * a*b*(a+b+c) */
    cs2_predgnum3z_mul(&fac, ctx, &prod_ab, &s);
    cs2_predgnum3z_mul(&tot, ctx, &q_sbca2, &fac);
    _cs2_set_signed_sq(&sq[0], &sgn[0], ctx, &tot, mpz_sgn(sb) * mpz_sgn(ca));

    /* sq[1] = (sb*sa)^2 * b*(a+b)*(a+b+c) */
    cs2_predgnum3z_mul(&fac, ctx, &b_sum, &s);
    cs2_predgnum3z_mul(&tot, ctx, &q_sbsa2, &fac);
    _cs2_set_signed_sq(&sq[1], &sgn[1], ctx, &tot, mpz_sgn(sb) * mpz_sgn(sa));

    /* sq[2] = (da*cb)^2 * a*(a+b)*(a+b+c) */
    cs2_predgnum3z_mul(&fac, ctx, &a_sum, &s);
    cs2_predgnum3z_mul(&tot, ctx, &q_dacb2, &fac);
    _cs2_set_signed_sq(&sq[2], &sgn[2], ctx, &tot, mpz_sgn(cb));

    /* sq[3] = 2*a*b*(a+b)*da^2*db^2 - (sq[0] + sq[1] + sq[2]) */
    cs2_predgnum3z_mul(&fac, ctx, &prod_ab, &sum_ab);
    cs2_predgnum3z_mul(&tot, ctx, &q_dadb2, &fac);
    cs2_predgnum3z_add(&sum3, &sq[0], &sq[1]);
    cs2_predgnum3z_add(&sum3, &sum3, &sq[2]);
    cs2_predgnum3z_sub(&tot, &tot, &sum3);
    _cs2_set_signed_sq(&sq[3], &sgn[3], ctx, &tot, sgn0);

    mpz_clear(sa); mpz_clear(ca); mpz_clear(da);
    mpz_clear(sb); mpz_clear(cb); mpz_clear(db);
    mpz_clear(v_adj_n); mpz_clear(tmp);
    cs2_predgnum3z_clear(&quad_c); cs2_predgnum3z_clear(&sum_ab); cs2_predgnum3z_clear(&s);
    cs2_predgnum3z_clear(&prod_ab); cs2_predgnum3z_clear(&b_sum); cs2_predgnum3z_clear(&a_sum); cs2_predgnum3z_clear(&fac);
    cs2_predgnum3z_clear(&q_sbca2); cs2_predgnum3z_clear(&q_sbsa2); cs2_predgnum3z_clear(&q_dacb2);
    cs2_predgnum3z_clear(&q_dadb2); cs2_predgnum3z_clear(&tot); cs2_predgnum3z_clear(&sum3);
}

static void _cs2_eval_local_a_pair_of_separate_yz_caps(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    const struct cs2_predgctx3z_s *ctx = &pp->ctx;
    mpz_t sa, ca, da, sb, cb, db, tmp;
    int sgn0;
    struct cs2_predgnum3z_s quad_c, sum_ab, s_prime, prod_ab, b_sum, a_sum, fac;
    struct cs2_predgnum3z_s q_sbca2, q_sbsa2, q_dacb2, q_dadb2, tot, sum3;

    switch (domain_component)
    {
    case 0: sgn0 =  1; break;
    case 1: sgn0 = -1; break;
    default: sgn0 = 1; CS2_PANIC_MSG("invalid component"); break;
    }

    mpz_init(sa); mpz_init(ca); mpz_init(da);
    mpz_init(sb); mpz_init(cb); mpz_init(db);
    mpz_init(tmp);

    _cs2_rational_circle_z(sa, ca, da, un, ud);
    _cs2_rational_half_circle_z(sb, cb, db, vn, vd);

    cs2_predgnum3z_init(&quad_c); cs2_predgnum3z_init(&sum_ab); cs2_predgnum3z_init(&s_prime);
    cs2_predgnum3z_init(&prod_ab); cs2_predgnum3z_init(&b_sum); cs2_predgnum3z_init(&a_sum); cs2_predgnum3z_init(&fac);
    cs2_predgnum3z_init(&q_sbca2); cs2_predgnum3z_init(&q_sbsa2); cs2_predgnum3z_init(&q_dacb2);
    cs2_predgnum3z_init(&q_dadb2); cs2_predgnum3z_init(&tot); cs2_predgnum3z_init(&sum3);

    cs2_predgnum3z_set_z(&quad_c, pp->c);
    cs2_predgnum3z_add(&sum_ab, &pp->a, &pp->b);
    cs2_predgnum3z_sub(&s_prime, &sum_ab, &quad_c);

    cs2_predgnum3z_mul(&prod_ab, ctx, &pp->a, &pp->b);
    cs2_predgnum3z_mul(&b_sum, ctx, &pp->b, &sum_ab);
    cs2_predgnum3z_mul(&a_sum, ctx, &pp->a, &sum_ab);

    /* Multiply local unit vector by positive scalar Da * Db * sqrt(2 * a * b * (a + b)) */
    mpz_mul(tmp, sb, ca); mpz_mul(tmp, tmp, tmp); cs2_predgnum3z_set_z(&q_sbca2, tmp);
    mpz_mul(tmp, sb, sa); mpz_mul(tmp, tmp, tmp); cs2_predgnum3z_set_z(&q_sbsa2, tmp);
    mpz_mul(tmp, da, cb); mpz_mul(tmp, tmp, tmp); cs2_predgnum3z_set_z(&q_dacb2, tmp);
    mpz_mul(tmp, da, db); mpz_mul(tmp, tmp, tmp); mpz_mul_2exp(tmp, tmp, 1); cs2_predgnum3z_set_z(&q_dadb2, tmp);

    /* 2*b*t1^2 + 2*a*t2^2 + 2*(a+b)*t3^2 = s_prime = a + b - c */
    /* sq[1] = (sb*ca)^2 * a*(a+b)*s_prime */
    cs2_predgnum3z_mul(&fac, ctx, &a_sum, &s_prime);
    cs2_predgnum3z_mul(&tot, ctx, &q_sbca2, &fac);
    _cs2_set_signed_sq(&sq[1], &sgn[1], ctx, &tot, mpz_sgn(sb) * mpz_sgn(ca));

    /* sq[2] = (sb*sa)^2 * b*(a+b)*s_prime */
    cs2_predgnum3z_mul(&fac, ctx, &b_sum, &s_prime);
    cs2_predgnum3z_mul(&tot, ctx, &q_sbsa2, &fac);
    _cs2_set_signed_sq(&sq[2], &sgn[2], ctx, &tot, mpz_sgn(sb) * mpz_sgn(sa));

    /* sq[3] = (da*cb)^2 * a*b*s_prime */
    cs2_predgnum3z_mul(&fac, ctx, &prod_ab, &s_prime);
    cs2_predgnum3z_mul(&tot, ctx, &q_dacb2, &fac);
    _cs2_set_signed_sq(&sq[3], &sgn[3], ctx, &tot, mpz_sgn(cb));

    /* sq[0] = 2*a*b*(a+b)*da^2*db^2 - (sq[1] + sq[2] + sq[3]) */
    cs2_predgnum3z_mul(&fac, ctx, &prod_ab, &sum_ab);
    cs2_predgnum3z_mul(&tot, ctx, &q_dadb2, &fac);
    cs2_predgnum3z_add(&sum3, &sq[1], &sq[2]);
    cs2_predgnum3z_add(&sum3, &sum3, &sq[3]);
    cs2_predgnum3z_sub(&tot, &tot, &sum3);
    _cs2_set_signed_sq(&sq[0], &sgn[0], ctx, &tot, sgn0);

    mpz_clear(sa); mpz_clear(ca); mpz_clear(da);
    mpz_clear(sb); mpz_clear(cb); mpz_clear(db);
    mpz_clear(tmp);
    cs2_predgnum3z_clear(&quad_c); cs2_predgnum3z_clear(&sum_ab); cs2_predgnum3z_clear(&s_prime);
    cs2_predgnum3z_clear(&prod_ab); cs2_predgnum3z_clear(&b_sum); cs2_predgnum3z_clear(&a_sum); cs2_predgnum3z_clear(&fac);
    cs2_predgnum3z_clear(&q_sbca2); cs2_predgnum3z_clear(&q_sbsa2); cs2_predgnum3z_clear(&q_dacb2);
    cs2_predgnum3z_clear(&q_dadb2); cs2_predgnum3z_clear(&tot); cs2_predgnum3z_clear(&sum3);
}

static void _cs2_eval_local_barrel(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp,
                                   mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component, int is_y_barrel)
{
    const struct cs2_predgctx3z_s *ctx = &pp->ctx;
    const struct cs2_predgnum3z_s *maj = is_y_barrel ? &pp->b : &pp->a;
    const struct cs2_predgnum3z_s *min = is_y_barrel ? &pp->a : &pp->b;
    mpz_t sa, ca, da, v2, hn, hd, ca2, sa2, hd2, da2, hn2, tmp;
    int sgn0, sgn_k, sgn_hn;
    struct cs2_predgnum3z_s quad_c, maj_min, k_num, sum_ab, s_all, fac, x_base, z_base, x_sq, y_sq, z_sq, rest, den2, sum3, rem;

    if (domain_component != 0)
        CS2_PANIC_MSG("invalid component");
    (void)domain_component;

    mpz_init(sa); mpz_init(ca); mpz_init(da);
    mpz_init(v2); mpz_init(hn); mpz_init(hd);
    mpz_init(ca2); mpz_init(sa2); mpz_init(hd2); mpz_init(da2); mpz_init(hn2); mpz_init(tmp);

    mpz_mul_2exp(v2, vn, 1);
    mpz_set(hd, vd);
    if (mpz_cmp(v2, vd) >= 0)
    {
        sgn0 = 1;
        mpz_mul_2exp(hn, vn, 2);
        mpz_mul_si(tmp, vd, 3);
        mpz_sub(hn, hn, tmp);
    }
    else
    {
        sgn0 = -1;
        mpz_mul_2exp(tmp, vn, 2);
        mpz_sub(hn, vd, tmp);
    }
    sgn_hn = mpz_sgn(hn);

    _cs2_rational_circle_z(sa, ca, da, un, ud);

    cs2_predgnum3z_init(&quad_c); cs2_predgnum3z_init(&maj_min); cs2_predgnum3z_init(&k_num);
    cs2_predgnum3z_init(&sum_ab); cs2_predgnum3z_init(&s_all); cs2_predgnum3z_init(&fac);
    cs2_predgnum3z_init(&x_base); cs2_predgnum3z_init(&z_base);
    cs2_predgnum3z_init(&x_sq); cs2_predgnum3z_init(&y_sq); cs2_predgnum3z_init(&z_sq);
    cs2_predgnum3z_init(&rest); cs2_predgnum3z_init(&den2); cs2_predgnum3z_init(&sum3); cs2_predgnum3z_init(&rem);

    cs2_predgnum3z_set_z(&quad_c, pp->c);
    cs2_predgnum3z_sub(&maj_min, maj, min);
    cs2_predgnum3z_add(&k_num, &maj_min, &quad_c);
    sgn_k = cs2_predgnum3z_sgn(ctx, &k_num);

    cs2_predgnum3z_add(&sum_ab, &pp->a, &pp->b);
    cs2_predgnum3z_add(&s_all, &sum_ab, &quad_c);

    mpz_mul(ca2, ca, ca);
    mpz_mul(sa2, sa, sa);
    mpz_mul(hd2, hd, hd);
    mpz_mul(da2, da, da); mpz_mul_2exp(da2, da2, 1);
    mpz_mul(hn2, hn, hn);

    /*
     * Clear M = 2 * Da^2 * hd^2 * maj * (maj - min) and d denominator
     * sqrt(2 * ((a + b) * x_sq + a * y_sq + b * z_sq)):
     * every barrel output square lives purely in Z[sqrt(a_sq), sqrt(b_sq)].
     */
    cs2_predgnum3z_mul(&fac, ctx, &maj_min, &k_num);
    cs2_predgnum3z_mul_z(&x_base, &fac, ca2);

    cs2_predgnum3z_mul(&fac, ctx, maj, &k_num);
    cs2_predgnum3z_mul_z(&z_base, &fac, sa2);

    cs2_predgnum3z_mul(&fac, ctx, maj, &maj_min);
    cs2_predgnum3z_mul_z(&rest, &fac, da2);
    cs2_predgnum3z_sub(&rest, &rest, &x_base);
    cs2_predgnum3z_sub(&rest, &rest, &z_base);

    cs2_predgnum3z_mul_z(&x_sq, &x_base, hd2);
    cs2_predgnum3z_mul_z(&z_sq, &z_base, hd2);
    cs2_predgnum3z_mul_z(&y_sq, &rest, hn2);

    if (!is_y_barrel)
    {
        struct cs2_predgnum3z_s tmp_q;
        cs2_predgnum3z_init(&tmp_q);
        cs2_predgnum3z_copy(&tmp_q, &y_sq);
        cs2_predgnum3z_copy(&y_sq, &z_sq);
        cs2_predgnum3z_copy(&z_sq, &tmp_q);
        cs2_predgnum3z_clear(&tmp_q);
    }

    cs2_predgnum3z_mul(&fac, ctx, &s_all, &x_sq);
    _cs2_set_signed_sq(&sq[0], &sgn[0], ctx, &fac, mpz_sgn(ca) * sgn_k);

    cs2_predgnum3z_mul(&fac, ctx, &s_all, &y_sq);
    _cs2_set_signed_sq(&sq[1], &sgn[1], ctx, &fac, is_y_barrel ? sgn_hn : mpz_sgn(sa) * sgn_k);

    cs2_predgnum3z_mul(&fac, ctx, &s_all, &z_sq);
    _cs2_set_signed_sq(&sq[2], &sgn[2], ctx, &fac, is_y_barrel ? mpz_sgn(sa) * sgn_k : sgn_hn);

    /* sq[3] = 2 * ((a+b)*x_sq + a*y_sq + b*z_sq) - (sq[0] + sq[1] + sq[2]) */
    cs2_predgnum3z_mul(&den2, ctx, &sum_ab, &x_sq);
    cs2_predgnum3z_mul(&fac, ctx, &pp->a, &y_sq); cs2_predgnum3z_add(&den2, &den2, &fac);
    cs2_predgnum3z_mul(&fac, ctx, &pp->b, &z_sq); cs2_predgnum3z_add(&den2, &den2, &fac);
    cs2_predgnum3z_mul_2exp(&den2, &den2, 1);

    cs2_predgnum3z_add(&sum3, &sq[0], &sq[1]);
    cs2_predgnum3z_add(&sum3, &sum3, &sq[2]);
    cs2_predgnum3z_sub(&rem, &den2, &sum3);
    _cs2_set_signed_sq(&sq[3], &sgn[3], ctx, &rem, sgn0);

    mpz_clear(sa); mpz_clear(ca); mpz_clear(da);
    mpz_clear(v2); mpz_clear(hn); mpz_clear(hd);
    mpz_clear(ca2); mpz_clear(sa2); mpz_clear(hd2); mpz_clear(da2); mpz_clear(hn2); mpz_clear(tmp);
    cs2_predgnum3z_clear(&quad_c); cs2_predgnum3z_clear(&maj_min); cs2_predgnum3z_clear(&k_num);
    cs2_predgnum3z_clear(&sum_ab); cs2_predgnum3z_clear(&s_all); cs2_predgnum3z_clear(&fac);
    cs2_predgnum3z_clear(&x_base); cs2_predgnum3z_clear(&z_base);
    cs2_predgnum3z_clear(&x_sq); cs2_predgnum3z_clear(&y_sq); cs2_predgnum3z_clear(&z_sq);
    cs2_predgnum3z_clear(&rest); cs2_predgnum3z_clear(&den2); cs2_predgnum3z_clear(&sum3); cs2_predgnum3z_clear(&rem);
}

static void _cs2_eval_local_a_y_barrel(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_barrel(sq, sgn, pp, un, ud, vn, vd, domain_component, 1);
}

static void _cs2_eval_local_a_z_barrel(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_barrel(sq, sgn, pp, un, ud, vn, vd, domain_component, 0);
}

static void _cs2_eval_local_torus(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp,
                                  mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component, int is_xy_zw)
{
    const struct cs2_predgctx3z_s *ctx = &pp->ctx;
    const struct cs2_predgnum3z_s *r = is_xy_zw ? &pp->a : &pp->b;
    int i0 = 0, i1 = is_xy_zw ? 1 : 2, i2 = is_xy_zw ? 2 : 1, i3 = 3;
    mpz_t sa, ca, da, sb, cb, db, db_ca2, db_sa2, da_cb2, da_sb2;
    struct cs2_predgnum3z_s quad_c, rp, rm, val;
    int srp, srm;

    if (domain_component != 0)
        CS2_PANIC_MSG("invalid component");
    (void)domain_component;

    mpz_init(sa); mpz_init(ca); mpz_init(da);
    mpz_init(sb); mpz_init(cb); mpz_init(db);
    mpz_init(db_ca2); mpz_init(db_sa2); mpz_init(da_cb2); mpz_init(da_sb2);

    _cs2_rational_circle_z(sa, ca, da, un, ud);
    _cs2_rational_circle_z(sb, cb, db, vn, vd);

    cs2_predgnum3z_init(&quad_c); cs2_predgnum3z_init(&rp); cs2_predgnum3z_init(&rm); cs2_predgnum3z_init(&val);
    cs2_predgnum3z_set_z(&quad_c, pp->c);
    cs2_predgnum3z_add(&rp, r, &quad_c);
    cs2_predgnum3z_sub(&rm, r, &quad_c);
    srp = cs2_predgnum3z_sgn(ctx, &rp);
    srm = cs2_predgnum3z_sgn(ctx, &rm);

    mpz_mul(db_ca2, db, ca); mpz_mul(db_ca2, db_ca2, db_ca2);
    mpz_mul(db_sa2, db, sa); mpz_mul(db_sa2, db_sa2, db_sa2);
    mpz_mul(da_cb2, da, cb); mpz_mul(da_cb2, da_cb2, da_cb2);
    mpz_mul(da_sb2, da, sb); mpz_mul(da_sb2, da_sb2, da_sb2);

    cs2_predgnum3z_mul_z(&val, &rp, db_ca2);
    _cs2_set_signed_sq(&sq[i0], &sgn[i0], ctx, &val, mpz_sgn(ca) * srp);

    cs2_predgnum3z_mul_z(&val, &rp, db_sa2);
    _cs2_set_signed_sq(&sq[i1], &sgn[i1], ctx, &val, mpz_sgn(sa) * srp);

    cs2_predgnum3z_mul_z(&val, &rm, da_cb2);
    _cs2_set_signed_sq(&sq[i2], &sgn[i2], ctx, &val, mpz_sgn(cb) * srm);

    cs2_predgnum3z_mul_z(&val, &rm, da_sb2);
    _cs2_set_signed_sq(&sq[i3], &sgn[i3], ctx, &val, mpz_sgn(sb) * srm);

    mpz_clear(sa); mpz_clear(ca); mpz_clear(da);
    mpz_clear(sb); mpz_clear(cb); mpz_clear(db);
    mpz_clear(db_ca2); mpz_clear(db_sa2); mpz_clear(da_cb2); mpz_clear(da_sb2);
    cs2_predgnum3z_clear(&quad_c); cs2_predgnum3z_clear(&rp); cs2_predgnum3z_clear(&rm); cs2_predgnum3z_clear(&val);
}

static void _cs2_eval_local_a_xy_zw_torus(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_torus(sq, sgn, pp, un, ud, vn, vd, domain_component, 1);
}

static void _cs2_eval_local_a_xz_yw_torus(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_torus(sq, sgn, pp, un, ud, vn, vd, domain_component, 0);
}

static void _cs2_eval_local_circle(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component, int c_idx, int s_idx)
{
    (void)pp; (void)vn; (void)vd;
    mpz_t sa, ca, da, tmp;

    if (domain_component != 0)
        CS2_PANIC_MSG("invalid component");
    (void)domain_component;

    mpz_init(sa); mpz_init(ca); mpz_init(da); mpz_init(tmp);
    _cs2_rational_circle_z(sa, ca, da, un, ud);

    for (int i = 0; i < 4; ++i)
    {
        cs2_predgnum3z_zero(&sq[i]);
        sgn[i] = 0;
    }

    mpz_mul(tmp, ca, ca); cs2_predgnum3z_set_z(&sq[c_idx], tmp); sgn[c_idx] = mpz_sgn(ca);
    mpz_mul(tmp, sa, sa); cs2_predgnum3z_set_z(&sq[s_idx], tmp); sgn[s_idx] = mpz_sgn(sa);

    mpz_clear(sa); mpz_clear(ca); mpz_clear(da); mpz_clear(tmp);
}

static void _cs2_eval_local_a_xy_circle(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_circle(sq, sgn, pp, un, ud, vn, vd, domain_component, 0, 1);
}

static void _cs2_eval_local_a_zw_circle(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_circle(sq, sgn, pp, un, ud, vn, vd, domain_component, 2, 3);
}

static void _cs2_eval_local_a_xz_circle(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_circle(sq, sgn, pp, un, ud, vn, vd, domain_component, 0, 2);
}

static void _cs2_eval_local_a_yw_circle(struct cs2_predgnum3z_s sq[4], int sgn[4], const struct cs2_predgparam3z_s *pp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    _cs2_eval_local_circle(sq, sgn, pp, un, ud, vn, vd, domain_component, 1, 3);
}

void cs2_predgpin3z_init(struct cs2_predgpin3z_s *p)
{
    cs2_predgctx3z_init(&p->ctx);
    for (int i = 0; i < 4; ++i)
    {
        cs2_predgvec4z_init(&p->basis[i]);
        cs2_predgnum3z_init(&p->basis_sqlen[i]);
        cs2_predgnum3z_init(&p->local_sq[i]);
        cs2_predgnum3z_init(&p->eig_sq[i]);
        p->local_sgn[i] = 0;
        p->eig_sgn[i] = 0;
    }
    cs2_predgnum3z_init(&p->sqlen);
}

void cs2_predgpin3z_clear(struct cs2_predgpin3z_s *p)
{
    for (int i = 0; i < 4; ++i)
    {
        cs2_predgvec4z_clear(&p->basis[i]);
        cs2_predgnum3z_clear(&p->basis_sqlen[i]);
        cs2_predgnum3z_clear(&p->local_sq[i]);
        cs2_predgnum3z_clear(&p->eig_sq[i]);
    }
    cs2_predgnum3z_clear(&p->sqlen);
    cs2_predgctx3z_clear(&p->ctx);
}

void cs2_predgparam3z_eval(struct cs2_predgpin3z_s *p, const struct cs2_predgparam3z_s *pgp,
                           mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component)
{
    static void (* const eval_tab[cs2_predgparamtype3z_COUNT])(struct cs2_predgnum3z_s[4], int[4], const struct cs2_predgparam3z_s *, mpz_srcptr, mpz_srcptr, mpz_srcptr, mpz_srcptr, int) = {
        _cs2_eval_local_an_empty_set,
        _cs2_eval_local_a_pair_of_points,
        _cs2_eval_local_a_pair_of_separate_ellipsoids,
        _cs2_eval_local_a_pair_of_separate_ellipsoids,
        _cs2_eval_local_a_pair_of_separate_ellipsoids,
        _cs2_eval_local_a_pair_of_separate_ellipsoids,
        _cs2_eval_local_a_y_barrel,
        _cs2_eval_local_a_z_barrel,
        _cs2_eval_local_a_y_barrel,
        _cs2_eval_local_a_z_barrel,
        _cs2_eval_local_a_pair_of_separate_yz_caps,
        _cs2_eval_local_a_xy_zw_torus,
        _cs2_eval_local_a_xy_circle,
        _cs2_eval_local_a_zw_circle,
        _cs2_eval_local_a_xz_yw_torus,
        _cs2_eval_local_a_xz_circle,
        _cs2_eval_local_a_yw_circle
    };

    if (mpz_sgn(ud) <= 0 || mpz_sgn(un) < 0 || mpz_cmp(un, ud) > 0)
        CS2_PANIC_MSG("u outside [0, 1]");
    if (mpz_sgn(vd) <= 0 || mpz_sgn(vn) < 0 || mpz_cmp(vn, vd) > 0)
        CS2_PANIC_MSG("v outside [0, 1]");
    if (pgp->t < 0 || pgp->t >= cs2_predgparamtype3z_COUNT)
        CS2_PANIC_MSG("invalid param type");

    cs2_predgctx3z_set(&p->ctx, pgp->a_sq, pgp->b_sq);

    for (int i = 0; i < 4; ++i)
    {
        cs2_predgvec4z_copy(&p->basis[i], &pgp->ev[i]);
        cs2_predgnum3z_copy(&p->basis_sqlen[i], &pgp->ev_sqlen[i]);
    }

    eval_tab[pgp->t](p->local_sq, p->local_sgn, pgp, un, ud, vn, vd, domain_component);

    /* Absorb per-eigenvector norms: eig_sq[i] = local_sq[i] * prod_{j != i} basis_sqlen[j] */
    struct cs2_predgnum3z_s other, all_sq, local_sum;
    cs2_predgnum3z_init(&other); cs2_predgnum3z_init(&all_sq); cs2_predgnum3z_init(&local_sum);

    cs2_predgnum3z_zero(&local_sum);
    for (int i = 0; i < 4; ++i)
        cs2_predgnum3z_add(&local_sum, &local_sum, &p->local_sq[i]);

    cs2_predgnum3z_set_si(&all_sq, 1);
    for (int i = 0; i < 4; ++i)
        cs2_predgnum3z_mul(&all_sq, &p->ctx, &all_sq, &p->basis_sqlen[i]);

    cs2_predgnum3z_mul(&p->sqlen, &p->ctx, &all_sq, &local_sum);

    for (int i = 0; i < 4; ++i)
    {
        cs2_predgnum3z_set_si(&other, 1);
        for (int j = 0; j < 4; ++j)
            if (j != i)
                cs2_predgnum3z_mul(&other, &p->ctx, &other, &p->basis_sqlen[j]);

        cs2_predgnum3z_mul(&p->eig_sq[i], &p->ctx, &p->local_sq[i], &other);
        p->eig_sgn[i] = cs2_predgnum3z_is_zero(&p->ctx, &p->eig_sq[i]) ? 0 : p->local_sgn[i];
    }

    cs2_predgnum3z_clear(&other); cs2_predgnum3z_clear(&all_sq); cs2_predgnum3z_clear(&local_sum);
}

void cs2_predgpin3z_eval_quad_error(struct cs2_predgnum3z_s *err, const struct cs2_predgpin3z_s *p, const struct cs2_predgparam3z_s *pgp)
{
    struct cs2_predgnum3z_s term;
    cs2_predgnum3z_init(&term);
    cs2_predgnum3z_zero(err);

    for (int i = 0; i < 4; ++i)
    {
        cs2_predgnum3z_mul(&term, &pgp->ctx, &pgp->e[i], &p->local_sq[i]);
        cs2_predgnum3z_add(err, err, &term);
    }

    cs2_predgnum3z_clear(&term);
}

void cs2_predgpin3z_to_mpf(mpf_ptr s12, mpf_ptr s23, mpf_ptr s31, mpf_ptr s0, const struct cs2_predgpin3z_s *p, mp_bitcnt_t prec)
{
    mp_bitcnt_t wprec = prec + 128;
    mpf_t acc[4], c_val, w, bx, t, flen, inv_len;

    if (cs2_predgnum3z_sgn(&p->ctx, &p->sqlen) <= 0)
    {
        CS2_PANIC_MSG("cannot convert zero-length predgpin3z to mpf");
        mpf_set_si(s12, 0);
        mpf_set_si(s23, 0);
        mpf_set_si(s31, 0);
        mpf_set_si(s0,  0);
        return;
    }

    for (int k = 0; k < 4; ++k)
    {
        mpf_init2(acc[k], wprec);
        mpf_set_si(acc[k], 0);
    }
    mpf_init2(c_val, wprec);
    mpf_init2(w, wprec);
    mpf_init2(bx, wprec);
    mpf_init2(t, wprec);
    mpf_init2(flen, wprec);
    mpf_init2(inv_len, wprec);

    for (int i = 0; i < 4; ++i)
    {
        if (p->eig_sgn[i] == 0)
            continue;

        cs2_predgnum3z_to_mpf(c_val, &p->ctx, &p->eig_sq[i], wprec);
        if (mpf_sgn(c_val) <= 0)
            continue;
        mpf_sqrt(w, c_val);
        if (p->eig_sgn[i] < 0)
            mpf_neg(w, w);

        cs2_predgnum3z_to_mpf(bx, &p->ctx, &p->basis[i].x, wprec); mpf_mul(t, w, bx); mpf_add(acc[0], acc[0], t);
        cs2_predgnum3z_to_mpf(bx, &p->ctx, &p->basis[i].y, wprec); mpf_mul(t, w, bx); mpf_add(acc[1], acc[1], t);
        cs2_predgnum3z_to_mpf(bx, &p->ctx, &p->basis[i].z, wprec); mpf_mul(t, w, bx); mpf_add(acc[2], acc[2], t);
        cs2_predgnum3z_to_mpf(bx, &p->ctx, &p->basis[i].w, wprec); mpf_mul(t, w, bx); mpf_add(acc[3], acc[3], t);
    }

    cs2_predgnum3z_to_mpf(flen, &p->ctx, &p->sqlen, wprec);
    mpf_sqrt(flen, flen);
    mpf_ui_div(inv_len, 1, flen);

    mpf_mul(s12, acc[0], inv_len);
    mpf_mul(s23, acc[1], inv_len);
    mpf_mul(s31, acc[2], inv_len);
    mpf_mul(s0,  acc[3], inv_len);

    for (int k = 0; k < 4; ++k)
        mpf_clear(acc[k]);
    mpf_clear(c_val); mpf_clear(w); mpf_clear(bx); mpf_clear(t);
    mpf_clear(flen); mpf_clear(inv_len);
}

void cs2_predgpin3z_to_spin3f(struct cs2_spin3f_s *s, const struct cs2_predgpin3z_s *p)
{
    mpf_t s12, s23, s31, s0;
    mpf_init2(s12, 128);
    mpf_init2(s23, 128);
    mpf_init2(s31, 128);
    mpf_init2(s0,  128);

    cs2_predgpin3z_to_mpf(s12, s23, s31, s0, p, 64);
    cs2_spin3f_set(s, mpf_get_d(s12), mpf_get_d(s23), mpf_get_d(s31), mpf_get_d(s0));

    mpf_clear(s12); mpf_clear(s23); mpf_clear(s31); mpf_clear(s0);
}

const char *cs2_predgparamtype3z_str(enum cs2_predgparamtype3z_e pgpt)
{
    switch (pgpt)
    {
    case cs2_predgparamtype3z_an_empty_set: return "an empty set";
    case cs2_predgparamtype3z_a_pair_of_points: return "a pair of points";
    case cs2_predgparamtype3z_a_pair_of_separate_ellipsoids: return "a pair of separate ellipsoids";
    case cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids: return "a pair of y-touching ellipsoids";
    case cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids: return "a pair of yz-crossed ellipsoids";
    case cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids: return "a pair of z-touching ellipsoids";
    case cs2_predgparamtype3z_a_y_barrel: return "a y-barrel";
    case cs2_predgparamtype3z_a_z_barrel: return "a z-barrel";
    case cs2_predgparamtype3z_a_notched_y_barrel: return "a notched y-barrel";
    case cs2_predgparamtype3z_a_notched_z_barrel: return "a notched z-barrel";
    case cs2_predgparamtype3z_a_pair_of_separate_yz_caps: return "a pair of separate yz-caps";
    case cs2_predgparamtype3z_a_xy_zw_torus: return "a xy/zw-torus";
    case cs2_predgparamtype3z_a_xy_circle: return "a xy-circle";
    case cs2_predgparamtype3z_a_zw_circle: return "a zw-circle";
    case cs2_predgparamtype3z_a_xz_yw_torus: return "a xz/yw-torus";
    case cs2_predgparamtype3z_a_xz_circle: return "a xz-circle";
    case cs2_predgparamtype3z_a_yw_circle: return "a yw-circle";
    case cs2_predgparamtype3z_COUNT: return 0;
    }

    CS2_PANIC_MSG("invalid param type");
    return 0;
}

int cs2_predgparamtype3z_dim(enum cs2_predgparamtype3z_e pgpt)
{
    switch (pgpt)
    {
    case cs2_predgparamtype3z_an_empty_set: return -1;
    case cs2_predgparamtype3z_a_pair_of_points: return 0;
    case cs2_predgparamtype3z_a_pair_of_separate_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_y_barrel: return 2;
    case cs2_predgparamtype3z_a_z_barrel: return 2;
    case cs2_predgparamtype3z_a_notched_y_barrel: return 2;
    case cs2_predgparamtype3z_a_notched_z_barrel: return 2;
    case cs2_predgparamtype3z_a_pair_of_separate_yz_caps: return 2;
    case cs2_predgparamtype3z_a_xy_zw_torus: return 2;
    case cs2_predgparamtype3z_a_xy_circle: return 1;
    case cs2_predgparamtype3z_a_zw_circle: return 1;
    case cs2_predgparamtype3z_a_xz_yw_torus: return 2;
    case cs2_predgparamtype3z_a_xz_circle: return 1;
    case cs2_predgparamtype3z_a_yw_circle: return 1;
    case cs2_predgparamtype3z_COUNT: return -1;
    }

    CS2_PANIC_MSG("invalid param type");
    return -1;
}

int cs2_predgparamtype3z_domain_components(enum cs2_predgparamtype3z_e pgpt)
{
    switch (pgpt)
    {
    case cs2_predgparamtype3z_an_empty_set: return 0;
    case cs2_predgparamtype3z_a_pair_of_points: return 2;
    case cs2_predgparamtype3z_a_pair_of_separate_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids: return 2;
    case cs2_predgparamtype3z_a_y_barrel: return 1;
    case cs2_predgparamtype3z_a_z_barrel: return 1;
    case cs2_predgparamtype3z_a_notched_y_barrel: return 1;
    case cs2_predgparamtype3z_a_notched_z_barrel: return 1;
    case cs2_predgparamtype3z_a_pair_of_separate_yz_caps: return 2;
    case cs2_predgparamtype3z_a_xy_zw_torus: return 1;
    case cs2_predgparamtype3z_a_xy_circle: return 1;
    case cs2_predgparamtype3z_a_zw_circle: return 1;
    case cs2_predgparamtype3z_a_xz_yw_torus: return 1;
    case cs2_predgparamtype3z_a_xz_circle: return 1;
    case cs2_predgparamtype3z_a_yw_circle: return 1;
    case cs2_predgparamtype3z_COUNT: return -1;
    }

    CS2_PANIC_MSG("invalid param type");
    return -1;
}

int cs2_predgparamtype3z_is_manifold(enum cs2_predgparamtype3z_e pgpt)
{
    switch (pgpt)
    {
    case cs2_predgparamtype3z_an_empty_set: return 1;
    case cs2_predgparamtype3z_a_pair_of_points: return 1;
    case cs2_predgparamtype3z_a_pair_of_separate_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids: return 0;
    case cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids: return 0;
    case cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids: return 0;
    case cs2_predgparamtype3z_a_y_barrel: return 1;
    case cs2_predgparamtype3z_a_z_barrel: return 1;
    case cs2_predgparamtype3z_a_notched_y_barrel: return 0;
    case cs2_predgparamtype3z_a_notched_z_barrel: return 0;
    case cs2_predgparamtype3z_a_pair_of_separate_yz_caps: return 1;
    case cs2_predgparamtype3z_a_xy_zw_torus: return 1;
    case cs2_predgparamtype3z_a_xy_circle: return 1;
    case cs2_predgparamtype3z_a_zw_circle: return 1;
    case cs2_predgparamtype3z_a_xz_yw_torus: return 1;
    case cs2_predgparamtype3z_a_xz_circle: return 1;
    case cs2_predgparamtype3z_a_yw_circle: return 1;
    case cs2_predgparamtype3z_COUNT: return -1;
    }

    CS2_PANIC_MSG("invalid param type");
    return -1;
}

int cs2_predgparamtype3z_has_domain_hole(enum cs2_predgparamtype3z_e pgpt)
{
    switch (pgpt)
    {
    case cs2_predgparamtype3z_an_empty_set: return 0;
    case cs2_predgparamtype3z_a_pair_of_points: return 0;
    case cs2_predgparamtype3z_a_pair_of_separate_ellipsoids: return 0;
    case cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_y_barrel: return 0;
    case cs2_predgparamtype3z_a_z_barrel: return 0;
    case cs2_predgparamtype3z_a_notched_y_barrel: return 1;
    case cs2_predgparamtype3z_a_notched_z_barrel: return 1;
    case cs2_predgparamtype3z_a_pair_of_separate_yz_caps: return 0;
    case cs2_predgparamtype3z_a_xy_zw_torus: return 0;
    case cs2_predgparamtype3z_a_xy_circle: return 0;
    case cs2_predgparamtype3z_a_zw_circle: return 0;
    case cs2_predgparamtype3z_a_xz_yw_torus: return 0;
    case cs2_predgparamtype3z_a_xz_circle: return 0;
    case cs2_predgparamtype3z_a_yw_circle: return 0;
    case cs2_predgparamtype3z_COUNT: return -1;
    }

    CS2_PANIC_MSG("invalid param type");
    return -1;
}

int cs2_predgparamtype3z_is_connected(enum cs2_predgparamtype3z_e pgpt)
{
    switch (pgpt)
    {
    case cs2_predgparamtype3z_an_empty_set: return 1;
    case cs2_predgparamtype3z_a_pair_of_points: return 0;
    case cs2_predgparamtype3z_a_pair_of_separate_ellipsoids: return 0;
    case cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids: return 1;
    case cs2_predgparamtype3z_a_y_barrel: return 1;
    case cs2_predgparamtype3z_a_z_barrel: return 1;
    case cs2_predgparamtype3z_a_notched_y_barrel: return 1;
    case cs2_predgparamtype3z_a_notched_z_barrel: return 1;
    case cs2_predgparamtype3z_a_pair_of_separate_yz_caps: return 0;
    case cs2_predgparamtype3z_a_xy_zw_torus: return 1;
    case cs2_predgparamtype3z_a_xy_circle: return 1;
    case cs2_predgparamtype3z_a_zw_circle: return 1;
    case cs2_predgparamtype3z_a_xz_yw_torus: return 1;
    case cs2_predgparamtype3z_a_xz_circle: return 1;
    case cs2_predgparamtype3z_a_yw_circle: return 1;
    case cs2_predgparamtype3z_COUNT: return -1;
    }

    CS2_PANIC_MSG("invalid param type");
    return -1;
}
