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
#include "cs2/mem.h"
#include "test/test.h"

static int g_err_called = 0;

static void test_err_handler(const char *file, int line, size_t size, const char *type)
{
    (void)file;
    (void)line;
    (void)size;
    (void)type;
    ++g_err_called;
}

TEST_SUITE(mem)

TEST_CASE(mem, alloc_free_and_error_hook)
{
    int *p;
    int *arr;
    cs2_mem_error_func_t prev;

    p = CS2_MEM_MALLOC(int);
    TEST_ASSERT_TRUE(p != NULL);
    *p = 42;
    TEST_ASSERT_TRUE(*p == 42);
    CS2_MEM_FREE(p);

    arr = CS2_MEM_MALLOC_N(int, 8);
    TEST_ASSERT_TRUE(arr != NULL);
    arr[7] = 99;
    TEST_ASSERT_TRUE(arr[7] == 99);
    CS2_MEM_FREE(arr);

    g_err_called = 0;
    prev = cs2_mem_at_error(test_err_handler);
    cs2_mem_trigger_error("test.c", 1, 16, "int");
    TEST_ASSERT_TRUE(g_err_called == 1);
    cs2_mem_at_error(prev);
}
