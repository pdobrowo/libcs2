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
#ifndef CS2_PREDG3Z_H
#define CS2_PREDG3Z_H

#include "defs.h"
#include "vec3z.h"
#include "pin3z.h"
#include "vec4f.h"
#include "predh3z.h"
#include "preds3z.h"
#include "spin3f.h"
#include <gmp.h>

CS2_API_BEGIN

/**
 * general predicate (exact mpz_t):
 *
 *    (K x L) * rot(A - B) + (K - L) * rot(A x B) + c
 */
struct cs2_predg3z_s
{
    struct cs2_vec3z_s k, l, a, b;
    mpz_t c;
};

CS2_API void cs2_predg3z_init(struct cs2_predg3z_s *g);
CS2_API void cs2_predg3z_clear(struct cs2_predg3z_s *g);

CS2_API void cs2_predg3z_set(struct cs2_predg3z_s *g, const struct cs2_vec3z_s *k, const struct cs2_vec3z_s *l, const struct cs2_vec3z_s *a, const struct cs2_vec3z_s *b, mpz_srcptr c);
CS2_API void cs2_predg3z_copy(struct cs2_predg3z_s *r, const struct cs2_predg3z_s *g);

CS2_API void cs2_predg3z_from_predh3z(struct cs2_predg3z_s *g, const struct cs2_predh3z_s *h);
CS2_API void cs2_predg3z_from_preds3z(struct cs2_predg3z_s *g, const struct cs2_preds3z_s *s);
CS2_API void cs2_predg3z_pquv(struct cs2_vec3z_s *p, struct cs2_vec3z_s *q, struct cs2_vec3z_s *u, struct cs2_vec3z_s *v, const struct cs2_predg3z_s *g);

/**
 * Construct an exact integer cs2_predg3z_s from orthogonal p, u and q, v
 * (p * u = 0, q * v = 0) and integer c, alpha, beta by uniformly scaling
 * the resulting canonical parameters (a, b, c) by (|u|^2 * |q|^2)^3 to
 * avoid divisions and rationals.
 */
CS2_API void cs2_predg3z_from_pquvc(struct cs2_predg3z_s *g, const struct cs2_vec3z_s *p, const struct cs2_vec3z_s *q, const struct cs2_vec3z_s *u, const struct cs2_vec3z_s *v, mpz_srcptr c, mpz_srcptr alpha, mpz_srcptr beta);

/* type */
enum cs2_predgtype3z_e
{
    cs2_predgtype3z_improper,
    cs2_predgtype3z_ellipsoidal,
    cs2_predgtype3z_toroidal,

    cs2_predgtype3z_COUNT
};

CS2_API const char *cs2_predgtype3z_str(enum cs2_predgtype3z_e pgt);

CS2_API enum cs2_predgtype3z_e cs2_predg3z_type(const struct cs2_predg3z_s *pg);

/**
 * parametrization (17 cases):
 * - empty set (1 case)
 * - ellipsoidal (10 cases)
 * - toroidal (6 cases)
 */
enum cs2_predgparamtype3z_e
{
    /* common */
    cs2_predgparamtype3z_an_empty_set,

    /* ellipsoidal */
    cs2_predgparamtype3z_a_pair_of_points,
    cs2_predgparamtype3z_a_pair_of_separate_ellipsoids,
    cs2_predgparamtype3z_a_pair_of_y_touching_ellipsoids,
    cs2_predgparamtype3z_a_pair_of_yz_crossed_ellipsoids,
    cs2_predgparamtype3z_a_pair_of_z_touching_ellipsoids,
    cs2_predgparamtype3z_a_y_barrel,
    cs2_predgparamtype3z_a_z_barrel,
    cs2_predgparamtype3z_a_notched_y_barrel,
    cs2_predgparamtype3z_a_notched_z_barrel,
    cs2_predgparamtype3z_a_pair_of_separate_yz_caps,

    /* toroidal */
    cs2_predgparamtype3z_a_xy_zw_torus,
    cs2_predgparamtype3z_a_xy_circle,
    cs2_predgparamtype3z_a_zw_circle,
    cs2_predgparamtype3z_a_xz_yw_torus,
    cs2_predgparamtype3z_a_xz_circle,
    cs2_predgparamtype3z_a_yw_circle,

    cs2_predgparamtype3z_COUNT
};

CS2_API const char *cs2_predgparamtype3z_str(enum cs2_predgparamtype3z_e pgpt);

CS2_API int cs2_predgparamtype3z_dim(enum cs2_predgparamtype3z_e pgpt);
CS2_API int cs2_predgparamtype3z_domain_components(enum cs2_predgparamtype3z_e pgpt);
CS2_API int cs2_predgparamtype3z_is_manifold(enum cs2_predgparamtype3z_e pgpt);
CS2_API int cs2_predgparamtype3z_has_domain_hole(enum cs2_predgparamtype3z_e pgpt);
CS2_API int cs2_predgparamtype3z_is_connected(enum cs2_predgparamtype3z_e pgpt);

/**
 * Context for exact arithmetic in Z[sqrt(a_sq), sqrt(b_sq)] with
 * non-negative integer radicands a_sq = A, b_sq = B, and ab_sq = A * B.
 */
struct cs2_predgctx3z_s
{
    mpz_t a_sq, b_sq, ab_sq;
};

/**
 * Exact element of Z[sqrt(a_sq), sqrt(b_sq)] relative to cs2_predgctx3z_s:
 *
 *   x = c0 + c1*sqrt(a_sq) + c2*sqrt(b_sq) + c3*sqrt(a_sq*b_sq),   c0..c3 in Z.
 *
 * All ring operations (+, -, *, sgn, cmp) are performed purely over GMP mpz_t
 * without divisions, rationals, or floating-point approximations.
 */
struct cs2_predgnum3z_s
{
    mpz_t c0, c1, c2, c3;
};

/**
 * Exact 4D vector (x, y, z, w) with coordinates in Z[sqrt(a_sq), sqrt(b_sq)].
 */
struct cs2_predgvec4z_s
{
    struct cs2_predgnum3z_s x, y, z, w;
};

CS2_API void cs2_predgctx3z_init(struct cs2_predgctx3z_s *ctx);
CS2_API void cs2_predgctx3z_clear(struct cs2_predgctx3z_s *ctx);
CS2_API void cs2_predgctx3z_set(struct cs2_predgctx3z_s *ctx, mpz_srcptr a_sq, mpz_srcptr b_sq);

CS2_API void cs2_predgnum3z_init(struct cs2_predgnum3z_s *x);
CS2_API void cs2_predgnum3z_clear(struct cs2_predgnum3z_s *x);
CS2_API void cs2_predgnum3z_zero(struct cs2_predgnum3z_s *x);
CS2_API void cs2_predgnum3z_set_si(struct cs2_predgnum3z_s *x, long v);
CS2_API void cs2_predgnum3z_set_z(struct cs2_predgnum3z_s *x, mpz_srcptr v);
CS2_API void cs2_predgnum3z_set_basis(struct cs2_predgnum3z_s *x, mpz_srcptr c0, mpz_srcptr c1, mpz_srcptr c2, mpz_srcptr c3);
CS2_API void cs2_predgnum3z_copy(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa);
CS2_API void cs2_predgnum3z_neg(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa);
CS2_API void cs2_predgnum3z_add(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb);
CS2_API void cs2_predgnum3z_sub(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb);
CS2_API void cs2_predgnum3z_mul(struct cs2_predgnum3z_s *x, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb);
CS2_API void cs2_predgnum3z_mul_z(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, mpz_srcptr s);
CS2_API void cs2_predgnum3z_mul_2exp(struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *xa, mp_bitcnt_t op);
CS2_API void cs2_predgnum3z_sq(struct cs2_predgnum3z_s *x, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *xa);
CS2_API int cs2_predgnum3z_sgn(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x);
CS2_API int cs2_predgnum3z_is_zero(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x);
CS2_API int cs2_predgnum3z_cmp(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *xa, const struct cs2_predgnum3z_s *xb);
CS2_API void cs2_predgnum3z_to_mpf(mpf_ptr out, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x, mp_bitcnt_t prec);
CS2_API double cs2_predgnum3z_to_double(const struct cs2_predgctx3z_s *ctx, const struct cs2_predgnum3z_s *x);

CS2_API void cs2_predgvec4z_init(struct cs2_predgvec4z_s *v);
CS2_API void cs2_predgvec4z_clear(struct cs2_predgvec4z_s *v);
CS2_API void cs2_predgvec4z_zero(struct cs2_predgvec4z_s *v);
CS2_API void cs2_predgvec4z_set(struct cs2_predgvec4z_s *v, const struct cs2_predgnum3z_s *x, const struct cs2_predgnum3z_s *y, const struct cs2_predgnum3z_s *z, const struct cs2_predgnum3z_s *w);
CS2_API void cs2_predgvec4z_copy(struct cs2_predgvec4z_s *v, const struct cs2_predgvec4z_s *va);
CS2_API void cs2_predgvec4z_from_pin3z(struct cs2_predgvec4z_s *v, const struct cs2_pin3z_s *p);
CS2_API void cs2_predgvec4z_mul(struct cs2_predgvec4z_s *v, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va, const struct cs2_predgnum3z_s *sa);
CS2_API void cs2_predgvec4z_mad2(struct cs2_predgvec4z_s *v, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va, const struct cs2_predgnum3z_s *sa, const struct cs2_predgvec4z_s *vb, const struct cs2_predgnum3z_s *sb);
CS2_API void cs2_predgvec4z_dot(struct cs2_predgnum3z_s *s, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va, const struct cs2_predgvec4z_s *vb);
CS2_API void cs2_predgvec4z_sqlen(struct cs2_predgnum3z_s *s, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *v);
CS2_API void cs2_predgvec4z_to_vec4f(struct cs2_vec4f_s *v, const struct cs2_predgctx3z_s *ctx, const struct cs2_predgvec4z_s *va);

/**
 * Exact parameterization of a general predicate in Z[sqrt(a_sq), sqrt(b_sq)],
 * computed purely over GMP mpz_t integers without divisions or square roots:
 *
 * - a_sq = |p|^2 * |q|^2 = a^2 >= 0, b_sq = |u|^2 * |v|^2 = b^2 >= 0
 * - a = sqrt(a_sq), b = sqrt(b_sq) as exact elements of Z[sqrt(a_sq), sqrt(b_sq)]
 * - ev[0..3] are unnormalized orthogonal eigenvectors (pinor basis); divide
 *   ev[i] by sqrt(ev_sqlen[i]) to obtain unit Spin(3) eigenvectors
 * - e[0..3] are the exact eigenvalues (c +- a +- b) in Z[sqrt(a_sq), sqrt(b_sq)]
 */
struct cs2_predgparam3z_s
{
    /* parametrization type */
    enum cs2_predgparamtype3z_e t;

    /* biquadratic integer ring context: a_sq = ||p||^2||q||^2, b_sq = ||u||^2||v||^2 */
    struct cs2_predgctx3z_s ctx;

    /* basic properties */
    struct cs2_vec3z_s p, q, u, v;
    mpz_t a_sq, b_sq, c;
    struct cs2_predgnum3z_s a, b;

    /* unnormalized orthogonal eigenvectors and their exact squared norms */
    struct cs2_predgvec4z_s ev[4];
    struct cs2_predgnum3z_s ev_sqlen[4];

    /* exact eigenvalues */
    struct cs2_predgnum3z_s e[4];
};

/**
 * Exact indirect unnormalized Pin(3) point evaluated on a general predicate zero set:
 *
 *   p = sum_{i=0}^{3} (local_sgn[i] * sqrt(local_sq[i]) / sqrt(basis_sqlen[i])) * basis[i]
 *     = (1 / sqrt(prod_j basis_sqlen[j])) * sum_{i=0}^{3} (eig_sgn[i] * sqrt(eig_sq[i])) * basis[i]
 *
 * All components live in Z[sqrt(a_sq), sqrt(b_sq)] with zero divisions and zero nested roots:
 * - local_sq[0..3] >= 0 and local_sgn[0..3] in {-1, 0, 1} give the unnormalized
 *   signed-square coordinates in the orthogonal eigenbasis basis[0..3].
 * - eig_sq[i] = local_sq[i] * prod_{j != i} basis_sqlen[j] and eig_sgn[i] = local_sgn[i]
 *   absorb per-axis eigenvector norms so all 4 basis vectors share one global scale.
 * - sqlen = (prod_j basis_sqlen[j]) * sum_{i=0}^{3} local_sq[i] is the exact ||p||^2
 *   of the scaled sum p_raw = sum_i eig_sgn[i] * sqrt(eig_sq[i]) * basis[i].
 * - Normalizing p_raw / sqrt(sqlen) produces a unit Spin(3) point on S^3.
 */
struct cs2_predgpin3z_s
{
    struct cs2_predgctx3z_s ctx;
    struct cs2_predgvec4z_s basis[4];
    struct cs2_predgnum3z_s basis_sqlen[4];
    struct cs2_predgnum3z_s local_sq[4];
    int local_sgn[4];
    struct cs2_predgnum3z_s eig_sq[4];
    int eig_sgn[4];
    struct cs2_predgnum3z_s sqlen;
};

CS2_API void cs2_predgparam3z_init(struct cs2_predgparam3z_s *pgp);
CS2_API void cs2_predgparam3z_clear(struct cs2_predgparam3z_s *pgp);

CS2_API void cs2_predgpin3z_init(struct cs2_predgpin3z_s *p);
CS2_API void cs2_predgpin3z_clear(struct cs2_predgpin3z_s *p);

CS2_API enum cs2_predgparamtype3z_e cs2_predg3z_param_type(const struct cs2_predg3z_s *pg);
CS2_API void cs2_predg3z_param(struct cs2_predgparam3z_s *pgp, const struct cs2_predg3z_s *pg);

/**
 * Evaluate exact Pin(3) point at integer fractions u = un / ud, v = vn / vd
 * in [0, 1]^2 (ud > 0, 0 <= un <= ud, vd > 0, 0 <= vn <= vd) on component
 * domain_component, using only mpz_t with zero divisions or square roots.
 */
CS2_API void cs2_predgparam3z_eval(struct cs2_predgpin3z_s *p, const struct cs2_predgparam3z_s *pgp, mpz_srcptr un, mpz_srcptr ud, mpz_srcptr vn, mpz_srcptr vd, int domain_component);

/**
 * Exact algebraic spin-quadric residual sum_{i=0}^{3} e[i] * local_sq[i]
 * in Z[sqrt(a_sq), sqrt(b_sq)] (identically 0 for every valid point p).
 */
CS2_API void cs2_predgpin3z_eval_quad_error(struct cs2_predgnum3z_s *err, const struct cs2_predgpin3z_s *p, const struct cs2_predgparam3z_s *pgp);

/**
 * Convert an exact cs2_predgpin3z_s into a normalized Spin(3) element at
 * arbitrary bit precision prec (mpf_t) or IEEE 754 double (cs2_spin3f_s).
 */
CS2_API void cs2_predgpin3z_to_mpf(mpf_ptr s12, mpf_ptr s23, mpf_ptr s31, mpf_ptr s0, const struct cs2_predgpin3z_s *p, mp_bitcnt_t prec);
CS2_API void cs2_predgpin3z_to_spin3f(struct cs2_spin3f_s *s, const struct cs2_predgpin3z_s *p);

CS2_API_END

#endif /* CS2_PREDG3Z_H */
