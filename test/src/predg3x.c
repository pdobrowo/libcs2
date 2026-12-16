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
#include "cs2/predg3x.h"
#include "cs2/predg3f.h"
#include "cs2/predh3x.h"
#include "cs2/preds3x.h"
#include "cs2/spinquad3x.h"
#include "cs2/pin3x.h"
#include "cs2/vec3x.h"
#include "cs2/vec4x.h"
#include "cs2/mat33x.h"
#include "cs2/mat44x.h"
#include "cs2/plane4x.h"
#include "cs2/spin3x.h"
#include "cs2/spin3f.h"
#include "test/testpredg3f.h"
#include "test/test.h"
#include <gmp.h>
#include <math.h>

TEST_SUITE(predg3x)

static void _predg3x_from_predg3f_int(struct cs2_predg3x_s *gx, const struct cs2_predg3f_s *gf)
{
    cs2_vec3x_set_si(&gx->k, (long)gf->k.x, (long)gf->k.y, (long)gf->k.z);
    cs2_vec3x_set_si(&gx->l, (long)gf->l.x, (long)gf->l.y, (long)gf->l.z);
    cs2_vec3x_set_si(&gx->a, (long)gf->a.x, (long)gf->a.y, (long)gf->a.z);
    cs2_vec3x_set_si(&gx->b, (long)gf->b.x, (long)gf->b.y, (long)gf->b.z);
    mpz_set_si(gx->c, (long)gf->c);
}

static void _verify_predg3x_case(const struct cs2_predg3f_s *gf, enum cs2_predgparamtype3x_e expected_type)
{
    struct cs2_predg3x_s gx;
    struct cs2_spinquad3x_s sq;
    struct cs2_predgparam3x_s pp;
    struct cs2_predgpin3x_s pin;
    struct cs2_predgnum3x_s qdot, err, lhs, rhs, t, Q[4][4];
    mpz_t un, ud, vn, vd;
    mpf_t tol, s12, s23, s31, s0, sq_val, norm2, tmp;
    mpf_t a11, a22, a33, a44, a12, a13, a14, a23, a24, a34;
    int comps, dim;

    const mp_bitcnt_t PREC = 128;

    cs2_predg3x_init(&gx);
    cs2_spinquad3x_init(&sq);
    cs2_predgparam3x_init(&pp);
    cs2_predgpin3x_init(&pin);
    cs2_predgnum3x_init(&qdot); cs2_predgnum3x_init(&err);
    cs2_predgnum3x_init(&lhs); cs2_predgnum3x_init(&rhs); cs2_predgnum3x_init(&t);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            cs2_predgnum3x_init(&Q[i][j]);

    mpz_init(un); mpz_init(ud); mpz_init(vn); mpz_init(vd);

    mpf_init2(tol, 256);
    mpf_set_d(tol, 1.0);
    mpf_div_2exp(tol, tol, 100);

    mpf_init2(s12, 256); mpf_init2(s23, 256); mpf_init2(s31, 256); mpf_init2(s0, 256);
    mpf_init2(sq_val, 256); mpf_init2(norm2, 256); mpf_init2(tmp, 256);
    mpf_init2(a11, 256); mpf_init2(a22, 256); mpf_init2(a33, 256); mpf_init2(a44, 256);
    mpf_init2(a12, 256); mpf_init2(a13, 256); mpf_init2(a14, 256);
    mpf_init2(a23, 256); mpf_init2(a24, 256); mpf_init2(a34, 256);

    _predg3x_from_predg3f_int(&gx, gf);
    TEST_ASSERT_TRUE(cs2_predg3x_param_type(&gx) == expected_type);

    cs2_spinquad3x_from_predg3x(&sq, &gx);
    cs2_predg3x_param(&pp, &gx);
    TEST_ASSERT_TRUE(pp.t == expected_type);

    cs2_predgnum3x_set_z(&Q[0][0], sq.a11); cs2_predgnum3x_set_z(&Q[0][1], sq.a12); cs2_predgnum3x_set_z(&Q[0][2], sq.a13); cs2_predgnum3x_set_z(&Q[0][3], sq.a14);
    cs2_predgnum3x_set_z(&Q[1][0], sq.a12); cs2_predgnum3x_set_z(&Q[1][1], sq.a22); cs2_predgnum3x_set_z(&Q[1][2], sq.a23); cs2_predgnum3x_set_z(&Q[1][3], sq.a24);
    cs2_predgnum3x_set_z(&Q[2][0], sq.a13); cs2_predgnum3x_set_z(&Q[2][1], sq.a23); cs2_predgnum3x_set_z(&Q[2][2], sq.a33); cs2_predgnum3x_set_z(&Q[2][3], sq.a34);
    cs2_predgnum3x_set_z(&Q[3][0], sq.a14); cs2_predgnum3x_set_z(&Q[3][1], sq.a24); cs2_predgnum3x_set_z(&Q[3][2], sq.a34); cs2_predgnum3x_set_z(&Q[3][3], sq.a44);

    mpf_set_z(a11, sq.a11); mpf_set_z(a22, sq.a22); mpf_set_z(a33, sq.a33); mpf_set_z(a44, sq.a44);
    mpf_set_z(a12, sq.a12); mpf_set_z(a13, sq.a13); mpf_set_z(a14, sq.a14);
    mpf_set_z(a23, sq.a23); mpf_set_z(a24, sq.a24); mpf_set_z(a34, sq.a34);

    /* exact algebraic verification (zero sqrt, zero mpf): orthogonality & Q*ev[i] == e[i]*ev[i] */
    for (int i = 0; i < 4; ++i)
    {
        TEST_ASSERT_TRUE(cs2_predgnum3x_sgn(&pp.ctx, &pp.ev_sqlen[i]) > 0);
        for (int j = i + 1; j < 4; ++j)
        {
            cs2_predgvec4x_dot(&qdot, &pp.ctx, &pp.ev[i], &pp.ev[j]);
            TEST_ASSERT_TRUE(cs2_predgnum3x_is_zero(&pp.ctx, &qdot));
        }

        for (int row = 0; row < 4; ++row)
        {
            const struct cs2_predgnum3x_s *ev_comp =
                (row == 0) ? &pp.ev[i].x :
                (row == 1) ? &pp.ev[i].y :
                (row == 2) ? &pp.ev[i].z : &pp.ev[i].w;

            cs2_predgnum3x_mul(&lhs, &pp.ctx, &Q[row][0], &pp.ev[i].x);
            cs2_predgnum3x_mul(&t,   &pp.ctx, &Q[row][1], &pp.ev[i].y); cs2_predgnum3x_add(&lhs, &lhs, &t);
            cs2_predgnum3x_mul(&t,   &pp.ctx, &Q[row][2], &pp.ev[i].z); cs2_predgnum3x_add(&lhs, &lhs, &t);
            cs2_predgnum3x_mul(&t,   &pp.ctx, &Q[row][3], &pp.ev[i].w); cs2_predgnum3x_add(&lhs, &lhs, &t);

            cs2_predgnum3x_mul(&rhs, &pp.ctx, &pp.e[i], ev_comp);
            TEST_ASSERT_TRUE(cs2_predgnum3x_cmp(&pp.ctx, &lhs, &rhs) == 0);
        }
    }

    comps = cs2_predgparamtype3x_domain_components(pp.t);
    dim = cs2_predgparamtype3x_dim(pp.t);

    if (dim >= 0)
    {
        int u_steps = (dim == 0) ? 0 : 4;
        int v_steps = (dim <= 1) ? 0 : 4;

        mpz_set_si(ud, u_steps ? u_steps : 1);
        mpz_set_si(vd, v_steps ? v_steps : 1);

        for (int c = 0; c < comps; ++c)
        {
            for (int ui = 0; ui <= u_steps; ++ui)
            {
                mpz_set_si(un, ui);
                for (int vi = 0; vi <= v_steps; ++vi)
                {
                    mpz_set_si(vn, vi);

                    cs2_predgparam3x_eval(&pin, &pp, un, ud, vn, vd, c);

                    /* exact algebraic verification (zero sqrt, zero mpf) */
                    TEST_ASSERT_TRUE(cs2_predgnum3x_sgn(&pp.ctx, &pin.sqlen) > 0);
                    cs2_predgpin3x_eval_quad_error(&err, &pin, &pp);
                    TEST_ASSERT_TRUE(cs2_predgnum3x_is_zero(&pp.ctx, &err));

                    /* high-precision mpf numeric verification against spinquad3x */
                    cs2_predgpin3x_to_mpf(s12, s23, s31, s0, &pin, PREC);

                    /* ||s||^2 == 1 */
                    mpf_mul(norm2, s12, s12);
                    mpf_mul(tmp, s23, s23); mpf_add(norm2, norm2, tmp);
                    mpf_mul(tmp, s31, s31); mpf_add(norm2, norm2, tmp);
                    mpf_mul(tmp, s0,  s0);  mpf_add(norm2, norm2, tmp);
                    mpf_sub_ui(norm2, norm2, 1);
                    mpf_abs(norm2, norm2);
                    TEST_ASSERT_TRUE(mpf_cmp(norm2, tol) < 0);

                    /* s^T Q s == 0 */
                    mpf_mul(sq_val, s12, s23); mpf_mul(sq_val, sq_val, a12);
                    mpf_mul(tmp, s12, s31); mpf_mul(tmp, tmp, a13); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s12, s0);  mpf_mul(tmp, tmp, a14); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s23, s31); mpf_mul(tmp, tmp, a23); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s23, s0);  mpf_mul(tmp, tmp, a24); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s31, s0);  mpf_mul(tmp, tmp, a34); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul_2exp(sq_val, sq_val, 1);
                    mpf_mul(tmp, s12, s12); mpf_mul(tmp, tmp, a11); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s23, s23); mpf_mul(tmp, tmp, a22); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s31, s31); mpf_mul(tmp, tmp, a33); mpf_add(sq_val, sq_val, tmp);
                    mpf_mul(tmp, s0,  s0);  mpf_mul(tmp, tmp, a44); mpf_add(sq_val, sq_val, tmp);
                    mpf_abs(sq_val, sq_val);
                    TEST_ASSERT_TRUE(mpf_cmp(sq_val, tol) < 0);
                }
            }
        }
    }

    mpf_clear(tol);
    mpf_clear(s12); mpf_clear(s23); mpf_clear(s31); mpf_clear(s0);
    mpf_clear(sq_val); mpf_clear(norm2); mpf_clear(tmp);
    mpf_clear(a11); mpf_clear(a22); mpf_clear(a33); mpf_clear(a44);
    mpf_clear(a12); mpf_clear(a13); mpf_clear(a14);
    mpf_clear(a23); mpf_clear(a24); mpf_clear(a34);
    mpz_clear(un); mpz_clear(ud); mpz_clear(vn); mpz_clear(vd);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            cs2_predgnum3x_clear(&Q[i][j]);
    cs2_predgnum3x_clear(&qdot); cs2_predgnum3x_clear(&err);
    cs2_predgnum3x_clear(&lhs); cs2_predgnum3x_clear(&rhs); cs2_predgnum3x_clear(&t);
    cs2_predgpin3x_clear(&pin);
    cs2_predgparam3x_clear(&pp);
    cs2_spinquad3x_clear(&sq);
    cs2_predg3x_clear(&gx);
}

TEST_CASE(predg3x, basic_exact_types)
{
    struct cs2_vec4x_s v4a, v4b;
    struct cs2_mat33x_s m3;
    struct cs2_mat44x_s m4;
    struct cs2_plane4x_s p4;
    struct cs2_pin3x_s pin;
    struct cs2_spin3x_s s3;
    struct cs2_spin3f_s s3f;
    struct cs2_vec3x_s v3;
    mpz_t d;

    cs2_vec4x_init(&v4a); cs2_vec4x_init(&v4b);
    cs2_mat33x_init(&m3); cs2_mat44x_init(&m4);
    cs2_plane4x_init(&p4); cs2_pin3x_init(&pin);
    cs2_spin3x_init(&s3);
    cs2_vec3x_init(&v3); mpz_init(d);

    cs2_vec4x_set_si(&v4a, 1, 2, 3, 4);
    cs2_mat44x_identity(&m4);
    cs2_mat44x_transform(&v4a, &m4, &v4a);
    TEST_ASSERT_TRUE(mpz_cmp_si(v4a.x, 1) == 0 && mpz_cmp_si(v4a.w, 4) == 0);

    cs2_vec4x_sqlen(d, &v4a);
    TEST_ASSERT_TRUE(mpz_cmp_si(d, 30) == 0);

    mpz_set_si(d, -30);
    cs2_plane4x_set(&p4, &v4a, d);
    cs2_plane4x_pops(d, &p4, &v4a);
    TEST_ASSERT_TRUE(mpz_sgn(d) == 0);

    cs2_vec3x_set_si(&v3, 1, 0, 0);
    cs2_vec3x_set_si((struct cs2_vec3x_s *)&v4b, 0, 1, 0);
    cs2_vec3x_cross(&v3, &v3, (struct cs2_vec3x_s *)&v4b);
    TEST_ASSERT_TRUE(mpz_cmp_si(v3.z, 1) == 0);

    cs2_mat33x_identity(&m3);
    cs2_mat33x_transform(&v3, &m3, &v3);
    TEST_ASSERT_TRUE(mpz_cmp_si(v3.z, 1) == 0);

    /* indirect signed-square spinor from exact integer pinor */
    cs2_pin3x_set_si(&pin, 1, -2, 0, 3);
    cs2_spin3x_from_pin3x(&s3, &pin);
    TEST_ASSERT_TRUE(mpz_cmp_si(s3.sqlen, 14) == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(s3.s12_sq, 1) == 0 && s3.s12_sgn == 1);
    TEST_ASSERT_TRUE(mpz_cmp_si(s3.s23_sq, 4) == 0 && s3.s23_sgn == -1);
    TEST_ASSERT_TRUE(mpz_cmp_si(s3.s31_sq, 0) == 0 && s3.s31_sgn == 0);
    TEST_ASSERT_TRUE(mpz_cmp_si(s3.s0_sq, 9) == 0 && s3.s0_sgn == 1);
    cs2_spin3x_to_spin3f(&s3f, &s3);
    TEST_ASSERT_TRUE(fabs(s3f.s12 * s3f.s12 + s3f.s23 * s3f.s23 + s3f.s31 * s3f.s31 + s3f.s0 * s3f.s0 - 1.0) < 1e-12);

    /* spinquad3x_from_predh3x / preds3x */
    {
        struct cs2_predh3x_s ph;
        struct cs2_preds3x_s ps;
        struct cs2_spinquad3x_s sq;
        cs2_predh3x_init(&ph);
        cs2_preds3x_init(&ps);
        cs2_spinquad3x_init(&sq);

        cs2_vec3x_set_si(&ph.b, 1, 2, 3);
        cs2_vec3x_set_si(&ph.p.n, 0, 0, 1);
        mpz_set_si(ph.p.d, 5);
        cs2_spinquad3x_from_predh3x(&sq, &ph);

        cs2_vec3x_set_si(&ps.k, 1, 2, 3);
        cs2_vec3x_set_si(&ps.l, 4, 5, 6);
        cs2_vec3x_set_si(&ps.a, 1, 0, 0);
        cs2_vec3x_set_si(&ps.b, 0, 1, 0);
        cs2_spinquad3x_from_preds3x(&sq, &ps);

        cs2_spinquad3x_clear(&sq);
        cs2_preds3x_clear(&ps);
        cs2_predh3x_clear(&ph);
    }

    mpz_clear(d); cs2_vec3x_clear(&v3);
    cs2_spin3x_clear(&s3);
    cs2_pin3x_clear(&pin); cs2_plane4x_clear(&p4);
    cs2_mat44x_clear(&m4); cs2_mat33x_clear(&m3);
    cs2_vec4x_clear(&v4b); cs2_vec4x_clear(&v4a);
}

TEST_CASE(predg3x, predgnum3x_and_from_pquvc)
{
    struct cs2_predgctx3x_s ctx;
    struct cs2_predgnum3x_s a, b, c, ab, ba;
    mpz_t z0, z1, z2, z3;

    cs2_predgctx3x_init(&ctx);
    cs2_predgnum3x_init(&a); cs2_predgnum3x_init(&b); cs2_predgnum3x_init(&c);
    cs2_predgnum3x_init(&ab); cs2_predgnum3x_init(&ba);
    mpz_init(z0); mpz_init(z1); mpz_init(z2); mpz_init(z3);

    mpz_set_si(z0, 2); mpz_set_si(z1, 3);
    cs2_predgctx3x_set(&ctx, z0, z1);

    mpz_set_si(z0, 1); mpz_set_si(z1, 2); mpz_set_si(z2, -1); mpz_set_si(z3, 3);
    cs2_predgnum3x_set_basis(&a, z0, z1, z2, z3);

    mpz_set_si(z0, 5); mpz_set_si(z1, -3); mpz_set_si(z2, 2); mpz_set_si(z3, -1);
    cs2_predgnum3x_set_basis(&b, z0, z1, z2, z3);

    cs2_predgnum3x_mul(&ab, &ctx, &a, &b);
    cs2_predgnum3x_mul(&ba, &ctx, &b, &a);
    TEST_ASSERT_TRUE(cs2_predgnum3x_cmp(&ctx, &ab, &ba) == 0);

    /* exact sign check on zero expression: (1 + sqrt(2) - sqrt(3)) * ... == 0 iff diff is 0 */
    cs2_predgnum3x_sub(&c, &ab, &ba);
    TEST_ASSERT_TRUE(cs2_predgnum3x_is_zero(&ctx, &c));

    /* pure mpz_t from_pquvc preserves exact scaled p, q, u, v, a_sq, b_sq, c */
    {
        struct cs2_predg3x_s pg;
        struct cs2_predgparam3x_s pp;
        struct cs2_vec3x_s p, q, u, v, p2, q2, u2, v2;
        mpz_t c0, alpha, beta, lu2, lq2, m, m2, m3, expected_c;

        cs2_predg3x_init(&pg);
        cs2_predgparam3x_init(&pp);
        cs2_vec3x_init(&p); cs2_vec3x_init(&q); cs2_vec3x_init(&u); cs2_vec3x_init(&v);
        cs2_vec3x_init(&p2); cs2_vec3x_init(&q2); cs2_vec3x_init(&u2); cs2_vec3x_init(&v2);
        mpz_init(c0); mpz_init(alpha); mpz_init(beta);
        mpz_init(lu2); mpz_init(lq2); mpz_init(m); mpz_init(m2); mpz_init(m3); mpz_init(expected_c);

        cs2_vec3x_set_si(&p, 1, 0, 0);
        cs2_vec3x_set_si(&u, 0, 2, 0);
        cs2_vec3x_set_si(&q, 0, 0, 3);
        cs2_vec3x_set_si(&v, 1, 1, 0);
        mpz_set_si(c0, 7);
        mpz_set_si(alpha, 1);
        mpz_set_si(beta, -2);

        cs2_predg3x_from_pquvc(&pg, &p, &q, &u, &v, c0, alpha, beta);
        cs2_predg3x_pquv(&p2, &q2, &u2, &v2, &pg);

        cs2_vec3x_sqlen(lu2, &u);
        cs2_vec3x_sqlen(lq2, &q);
        mpz_mul(m, lu2, lq2);
        mpz_mul(m2, m, m);
        mpz_mul(m3, m2, m);

        mpz_mul(expected_c, c0, m3);
        TEST_ASSERT_TRUE(mpz_cmp(pg.c, expected_c) == 0);

        /* P' = M^2 * p, Q' = M * q, U' = M * u, V' = M^2 * v */
        cs2_vec3x_mul(&p, &p, m2);
        cs2_vec3x_mul(&q, &q, m);
        cs2_vec3x_mul(&u, &u, m);
        cs2_vec3x_mul(&v, &v, m2);
        TEST_ASSERT_TRUE(mpz_cmp(p.x, p2.x) == 0 && mpz_cmp(p.y, p2.y) == 0 && mpz_cmp(p.z, p2.z) == 0);
        TEST_ASSERT_TRUE(mpz_cmp(q.x, q2.x) == 0 && mpz_cmp(q.y, q2.y) == 0 && mpz_cmp(q.z, q2.z) == 0);
        TEST_ASSERT_TRUE(mpz_cmp(u.x, u2.x) == 0 && mpz_cmp(u.y, u2.y) == 0 && mpz_cmp(u.z, u2.z) == 0);
        TEST_ASSERT_TRUE(mpz_cmp(v.x, v2.x) == 0 && mpz_cmp(v.y, v2.y) == 0 && mpz_cmp(v.z, v2.z) == 0);

        cs2_predg3x_param(&pp, &pg);
        TEST_ASSERT_TRUE(pp.t == cs2_predg3x_param_type(&pg));

        mpz_clear(c0); mpz_clear(alpha); mpz_clear(beta);
        mpz_clear(lu2); mpz_clear(lq2); mpz_clear(m); mpz_clear(m2); mpz_clear(m3); mpz_clear(expected_c);
        cs2_vec3x_clear(&p); cs2_vec3x_clear(&q); cs2_vec3x_clear(&u); cs2_vec3x_clear(&v);
        cs2_vec3x_clear(&p2); cs2_vec3x_clear(&q2); cs2_vec3x_clear(&u2); cs2_vec3x_clear(&v2);
        cs2_predgparam3x_clear(&pp);
        cs2_predg3x_clear(&pg);
    }

    mpz_clear(z0); mpz_clear(z1); mpz_clear(z2); mpz_clear(z3);
    cs2_predgnum3x_clear(&ab); cs2_predgnum3x_clear(&ba);
    cs2_predgnum3x_clear(&c); cs2_predgnum3x_clear(&b); cs2_predgnum3x_clear(&a);
    cs2_predgctx3x_clear(&ctx);
}

TEST_CASE(predg3x, all_17_param_cases)
{
    _verify_predg3x_case(&test_predg3f_an_empty_set, cs2_predgparamtype3x_an_empty_set);
    _verify_predg3x_case(&test_predg3f_a_pair_of_points, cs2_predgparamtype3x_a_pair_of_points);
    _verify_predg3x_case(&test_predg3f_a_pair_of_separate_ellipsoids, cs2_predgparamtype3x_a_pair_of_separate_ellipsoids);
    _verify_predg3x_case(&test_predg3f_a_pair_of_y_touching_ellipsoids, cs2_predgparamtype3x_a_pair_of_y_touching_ellipsoids);
    _verify_predg3x_case(&test_predg3f_a_pair_of_yz_crossed_ellipsoids, cs2_predgparamtype3x_a_pair_of_yz_crossed_ellipsoids);
    _verify_predg3x_case(&test_predg3f_a_pair_of_z_touching_ellipsoids, cs2_predgparamtype3x_a_pair_of_z_touching_ellipsoids);
    _verify_predg3x_case(&test_predg3f_a_y_barrel, cs2_predgparamtype3x_a_y_barrel);
    _verify_predg3x_case(&test_predg3f_a_z_barrel, cs2_predgparamtype3x_a_z_barrel);
    _verify_predg3x_case(&test_predg3f_a_notched_y_barrel, cs2_predgparamtype3x_a_notched_y_barrel);
    _verify_predg3x_case(&test_predg3f_a_notched_z_barrel, cs2_predgparamtype3x_a_notched_z_barrel);
    _verify_predg3x_case(&test_predg3f_a_pair_of_separate_yz_caps, cs2_predgparamtype3x_a_pair_of_separate_yz_caps);
    _verify_predg3x_case(&test_predg3f_a_xy_zw_torus, cs2_predgparamtype3x_a_xy_zw_torus);
    _verify_predg3x_case(&test_predg3f_a_xy_circle, cs2_predgparamtype3x_a_xy_circle);
    _verify_predg3x_case(&test_predg3f_a_zw_circle, cs2_predgparamtype3x_a_zw_circle);
    _verify_predg3x_case(&test_predg3f_a_xz_yw_torus, cs2_predgparamtype3x_a_xz_yw_torus);
    _verify_predg3x_case(&test_predg3f_a_xz_circle, cs2_predgparamtype3x_a_xz_circle);
    _verify_predg3x_case(&test_predg3f_a_yw_circle, cs2_predgparamtype3x_a_yw_circle);
}
