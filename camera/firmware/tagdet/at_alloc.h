// Force-included into the apriltag sources: hot buffers go to fast internal RAM when they
// fit (heap_caps), else to PSRAM.
#pragma once
#include <stdlib.h>
void *at_malloc(size_t n);
void *at_calloc(size_t n, size_t s);
void *at_realloc(void *p, size_t n);
void at_free(void *p);
#define malloc at_malloc
#define calloc at_calloc
#define realloc at_realloc
#define free at_free
