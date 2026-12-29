#pragma once
#include <stdlib.h>
#define MALLOC_CAP_SPIRAM 0
inline void *heap_caps_calloc(size_t n, size_t s, int) { return calloc(n, s); }
#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_8BIT 0
inline void *heap_caps_malloc(size_t n, int) { return malloc(n); }
inline size_t heap_caps_get_free_size(int) { return 0; }
inline size_t heap_caps_get_minimum_free_size(int) { return 0; }
inline size_t heap_caps_get_largest_free_block(int) { return 0; }
