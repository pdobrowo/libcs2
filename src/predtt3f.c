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
#include "cs2/predtt3f.h"
#include "cs2/preds3f.h"

void cs2_predtt3f_decomp(struct cs2_predttdecomp3f_s *pttd, const struct cs2_predtt3f_s *ptt)
{
    cs2_preds3f_set(&pttd->s[0][0], &ptt->k, &ptt->l, &ptt->a, &ptt->b);
    cs2_preds3f_set(&pttd->s[0][1], &ptt->k, &ptt->l, &ptt->b, &ptt->c);
    cs2_preds3f_set(&pttd->s[0][2], &ptt->k, &ptt->l, &ptt->c, &ptt->a);
    cs2_preds3f_set(&pttd->s[1][0], &ptt->l, &ptt->m, &ptt->a, &ptt->b);
    cs2_preds3f_set(&pttd->s[1][1], &ptt->l, &ptt->m, &ptt->b, &ptt->c);
    cs2_preds3f_set(&pttd->s[1][2], &ptt->l, &ptt->m, &ptt->c, &ptt->a);
    cs2_preds3f_set(&pttd->s[2][0], &ptt->m, &ptt->k, &ptt->a, &ptt->b);
    cs2_preds3f_set(&pttd->s[2][1], &ptt->m, &ptt->k, &ptt->b, &ptt->c);
    cs2_preds3f_set(&pttd->s[2][2], &ptt->m, &ptt->k, &ptt->c, &ptt->a);
}
