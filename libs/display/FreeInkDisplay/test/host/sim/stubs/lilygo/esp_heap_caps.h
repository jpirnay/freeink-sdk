// Host stand-in for <esp_heap_caps.h>, for C too (squid's display.c). Only the real engine and the DMA need the
// alignment asked for, so an aligned block is a plain one. Defined in SquidStandIn.cpp.
#pragma once
#include <stdlib.h>
#include <string.h>
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
#define MALLOC_CAP_DMA 4
#define MALLOC_CAP_INTERNAL 8
#ifdef __cplusplus
inline bool fakeHeapCapsFail = false;  // Contract.h: the next allocations find no memory
extern "C" {
#endif
void* heap_caps_malloc(size_t size, int caps);
void* heap_caps_calloc(size_t count, size_t size, int caps);
void heap_caps_free(void* p);
size_t heap_caps_get_free_size(int caps);
#ifdef __cplusplus
}
#endif
#define heap_caps_aligned_alloc(alignment, size, caps) heap_caps_malloc((size), (caps))
#define heap_caps_aligned_calloc(alignment, count, size, caps) heap_caps_calloc((count), (size), (caps))
