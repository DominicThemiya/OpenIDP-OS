#ifndef LIBIDP_STRING_H
#define LIBIDP_STRING_H

#include <stdint.h>
#include <stddef.h>

size_t strlen(const char* s);
size_t strnlen(const char* s, size_t max_len);
int strcmp(const char* a, const char* b);
int strncmp(const char* a, const char* b, size_t n);
char* strcpy(char* dst, const char* src);
size_t strlcpy(char* dst, const char* src, size_t dst_size);
int starts_with(const char* s, const char* prefix);

int parse_u64(const char* s, uint64_t* out_value);

/* GCC may emit calls to these even in freestanding code (struct copies, = {0}). */
void* memset(void* dst, int value, size_t n);
void* memcpy(void* dst, const void* src, size_t n);
void* memmove(void* dst, const void* src, size_t n);
int memcmp(const void* a, const void* b, size_t n);

#endif
