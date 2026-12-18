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
#include "cs2/plugin.h"
#include "cs2/arch.h"
#include "cs2/assert.h"
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#if defined(_WIN32)
#include <windows.h>
#else
#include <dlfcn.h>
#endif

#define PLUGIN_MAXPATH 1024

static char g_ldpath[PLUGIN_MAXPATH] = "";

int cs2_plugin_ldpath(const char *p)
{
    size_t l = strlen(p);

    if (l >= sizeof(g_ldpath))
        return -1;

    memcpy(g_ldpath, p, l + 1);

    return 0;
}

void *cs2_plugin_load(const char *f)
{
    size_t pl, fl;
    char *p, *r;
    void *d;

    /* real ld path */
#if defined(_WIN32)
    p = _fullpath(NULL, g_ldpath, 0);
#else
    p = realpath(g_ldpath, 0);
#endif

    if (!p)
        return 0;

    pl = strlen(p);

    /* file name */
    fl = strlen(f);

    /* full path */
    r = (char *)malloc(pl + fl + 2);

    if (!r)
    {
        free(p);
        return 0;
    }

    memcpy(r, p, pl);
    r[pl] = '/';
    memcpy(r + pl + 1, f, fl + 1);

#if defined(_WIN32)
    d = (void *)LoadLibraryA(r);
#else
    d = dlopen(r, RTLD_NOW);
#endif

    free(r);
    free(p);

    return d;
}

void *cs2_plugin_sym(void *p, const char *s)
{
#if defined(_WIN32)
    FARPROC proc = GetProcAddress((HMODULE)p, s);
    void *sym = NULL;
    CS2_ASSERT(sizeof(sym) == sizeof(proc));
    memcpy(&sym, &proc, sizeof(sym));
    return sym;
#else
    return dlsym(p, s);
#endif
}

void cs2_plugin_unload(void *p)
{
#if defined(_WIN32)
    (void)FreeLibrary((HMODULE)p);
#else
    (void)dlclose(p);
#endif
}

cs2_plugin_func_t cs2_plugin_func(void *p, const char *s)
{
    cs2_plugin_func_t fn;
    void *sym = cs2_plugin_sym(p, s);
    CS2_ASSERT(sizeof(fn) == sizeof(sym));
    memcpy(&fn, &sym, sizeof(fn));
    return fn;
}
