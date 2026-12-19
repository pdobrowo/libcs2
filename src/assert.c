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
#include "cs2/assert.h"
#include "cs2/arch.h"
#include "cs2/color.h"
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <ctype.h>
#if defined(CS2_ARCH_UNIX) && defined(CS2_HAVE_EXECINFO_H)
#include <execinfo.h>
#include <dlfcn.h>
#if defined(CS2_ARCH_LINUX) && defined(__GLIBC__)
#include <link.h>
#endif /* defined(CS2_ARCH_LINUX) && defined(__GLIBC__) */
#elif defined(_WIN32)
#include <windows.h>
#include <dbghelp.h>
#endif /* defined(CS2_ARCH_UNIX) && defined(CS2_HAVE_EXECINFO_H) */

static const char *_cs2_color_default = CS2_COLOR_DEFAULT;
static const char *_cs2_color_lib = CS2_COLOR_LIGHT_BLUE;
static const char *_cs2_color_assert = CS2_COLOR_LIGHT_PURPLE;
static const char *_cs2_color_panic = CS2_COLOR_LIGHT_RED;
static const char *_cs2_color_warn = CS2_COLOR_LIGHT_YELLOW;

#if defined(CS2_ARCH_UNIX) && defined(CS2_HAVE_EXECINFO_H)

#if defined(CS2_ARCH_LINUX) && defined(__GLIBC__)

static size_t convert_to_vma(size_t addr)
{
    Dl_info info;
    struct link_map *link_map = NULL;

    if (dladdr1((void *)addr, &info, (void **)&link_map, RTLD_DL_LINKMAP) && link_map)
        return addr - link_map->l_addr;

    return addr;
}

#else /* defined(CS2_ARCH_LINUX) && defined(__GLIBC__) */

static size_t convert_to_vma(size_t addr)
{
    return addr;
}

#endif /* defined(CS2_ARCH_LINUX) && defined(__GLIBC__) */

void dump_stacktrace(int omit) {
    void* frames[128];

    int i, count = backtrace(frames, sizeof(frames) / sizeof(frames[0]));
    char **symbols = backtrace_symbols(frames, count);

    fprintf(stderr, "%sstacktrace%s:\n", _cs2_color_lib, _cs2_color_default);

    for (i = omit; i < count; ++i)
    {
        Dl_info info;

        fprintf(stderr, "[%d] %s", i, symbols[i]);

        if (dladdr(frames[i], &info) && info.dli_fname)
        {
            char command[256];
            FILE *pipe;
            int ch;

            size_t vma_addr = convert_to_vma((size_t)frames[i]);
            vma_addr -= 1;

            snprintf(command, sizeof(command), "addr2line -e '%s' -Ci %zx", info.dli_fname, vma_addr);
            pipe = popen(command, "r");

            if (pipe) {
                fprintf(stderr, " @ ");

                while ((ch = fgetc(pipe)) != EOF)
                    if (isprint(ch))
                        fputc(ch, stderr);

                pclose(pipe);
            }
        }

        fputc('\n', stderr);
    }

    free(symbols);
}

#elif defined(_WIN32)

/* Windows XP / Server 2003 requires FramesToSkip + FramesToCapture < 63. */
#define CS2_WIN32_MAX_STACK_FRAMES 62

static void dump_stacktrace(int omit)
{
    void *frames[CS2_WIN32_MAX_STACK_FRAMES];
    HANDLE process = GetCurrentProcess();
    USHORT count;
    USHORT i;
    DWORD sym_disp_size = sizeof(SYMBOL_INFO) + MAX_SYM_NAME * sizeof(char);
    SYMBOL_INFO *symbol;
    IMAGEHLP_LINE64 line;
    BOOL syms_ready;

    if (omit < 0)
        omit = 0;

    {
        DWORD skip = (DWORD)omit + 1;
        DWORD max_frames = (skip < CS2_WIN32_MAX_STACK_FRAMES) ? (CS2_WIN32_MAX_STACK_FRAMES - skip) : 0;
        count = max_frames ? CaptureStackBackTrace(skip, max_frames, frames, NULL) : 0;
    }

    SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME);
    syms_ready = SymInitialize(process, NULL, TRUE);

    symbol = (SYMBOL_INFO *)calloc(1, sym_disp_size);
    if (symbol)
    {
        symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
        symbol->MaxNameLen = MAX_SYM_NAME;
    }

    line.SizeOfStruct = sizeof(IMAGEHLP_LINE64);

    fprintf(stderr, "%sstacktrace%s:\n", _cs2_color_lib, _cs2_color_default);

    for (i = 0; i < count; ++i)
    {
        DWORD64 addr = (DWORD64)(uintptr_t)frames[i];
        DWORD64 sym_disp = 0;
        DWORD line_disp = 0;

        if (syms_ready && symbol && SymFromAddr(process, addr, &sym_disp, symbol))
        {
            fprintf(stderr, "[%u] %s+0x%llx [0x%llx]",
                    (unsigned)i + (unsigned)omit,
                    symbol->Name,
                    (unsigned long long)sym_disp,
                    (unsigned long long)addr);

            if (SymGetLineFromAddr64(process, addr, &line_disp, &line))
                fprintf(stderr, " @ %s:%lu", line.FileName, (unsigned long)line.LineNumber);
        }
        else
        {
            fprintf(stderr, "[%u] [0x%llx]",
                    (unsigned)i + (unsigned)omit,
                    (unsigned long long)addr);
        }

        fputc('\n', stderr);
    }

    free(symbol);

    if (syms_ready)
        SymCleanup(process);
}

#else /* defined(CS2_ARCH_UNIX) && defined(CS2_HAVE_EXECINFO_H) */

static void dump_stacktrace(int omit) {
    (void)omit;
}

#endif /* defined(CS2_ARCH_UNIX) && defined(CS2_HAVE_EXECINFO_H) */

void cs2_assert(int value, const char *cond, const char *file, int line)
{
    if (value)
        return;

    fprintf(stderr, "%slibcs2:%s %sassertion '%s' failed at %s:%d%s\n",
           _cs2_color_lib, _cs2_color_default, _cs2_color_assert, cond, file, line, _cs2_color_default);

    dump_stacktrace(1);

    fflush(stderr);

    abort();
}

void cs2_assert_msg(int value, const char *cond, const char *file, int line, const char *msg, ...)
{
    va_list args;

    if (value)
        return;

    fprintf(stderr, "%slibcs2:%s %sassertion '%s' failed at %s:%d with message '",
           _cs2_color_lib, _cs2_color_default, _cs2_color_assert, cond, file, line);

    va_start(args, msg);
    vfprintf(stderr, msg, args);
    va_end(args);

    fprintf(stderr, "%s'\n", _cs2_color_default);

    dump_stacktrace(1);

    fflush(stderr);

    abort();
}

void cs2_panic_msg(const char *file, int line, const char *msg, ...)
{
    va_list args;

    fprintf(stderr, "%slibcs2:%s %spanic at %s:%d with message '",
           _cs2_color_lib, _cs2_color_default, _cs2_color_panic, file, line);

    va_start(args, msg);
    vfprintf(stderr, msg, args);
    va_end(args);

    fprintf(stderr, "%s'\n", _cs2_color_default);

    dump_stacktrace(1);

    fflush(stderr);

    abort();
}

void cs2_warn_msg(const char *file, int line, const char *msg, ...)
{
    va_list args;

    fprintf(stderr, "%slibcs2:%s %swarning at %s:%d with message '",
           _cs2_color_lib, _cs2_color_default, _cs2_color_warn, file, line);

    va_start(args, msg);
    vfprintf(stderr, msg, args);
    va_end(args);

    fprintf(stderr, "%s'\n", _cs2_color_default);

    dump_stacktrace(1);

    fflush(stderr);
}
