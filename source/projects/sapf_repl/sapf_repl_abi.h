// SPDX-License-Identifier: MIT
/* sapf_repl_abi.h -- the interface [sapf~] gives sapf_repl through A_CANT
 * methods. Included by both; bump SAPF_REPL_ABI on any change.
 *
 *   repl_abi       ()                          -> SAPF_REPL_ABI          any thread
 *   repl_run       (const char*, sapf_repl_sink*) -> SAPF_REPL_OK, ...   main thread
 *   repl_interrupt ()                          -> 0 queued, -1 idle      any thread
 *
 * Results are returned as (void*)(intptr_t). */

#ifndef SAPF_REPL_ABI_H
#define SAPF_REPL_ABI_H

#define SAPF_REPL_ABI 1

/* emit kinds: sapf_post text while running, compile and run errors, the stack after the run */
enum { SAPF_REPL_OUT, SAPF_REPL_ERR, SAPF_REPL_RESULT };

/* repl_run results */
enum { SAPF_REPL_OK, SAPF_REPL_ERROR, SAPF_REPL_INTERRUPTED, SAPF_REPL_BUSY, SAPF_REPL_REFUSED };

/* Receives UTF-8 text, valid only during the call. */
typedef struct sapf_repl_sink {
    long size; /* sizeof(sapf_repl_sink): sapf~ refuses a smaller struct */
    void* ctx;
    void (*emit)(void* ctx, long kind, const char* text, long len);
} sapf_repl_sink;

#endif
