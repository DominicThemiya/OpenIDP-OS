#ifndef USERCOPY_H
#define USERCOPY_H

#include <stddef.h>
#include <stdint.h>

/*
 * Safe access to user memory from syscalls. Every user pointer is checked
 * against the current address space: the whole range must be in the lower
 * half and mapped present+user (and writable for copy_to_user).
 *
 * Processes are single-threaded, so a range validated here stays mapped for
 * the rest of the syscall.
 */

#define USER_ADDR_LIMIT 0x0000800000000000ULL

int user_range_ok(const void* ptr, size_t len, int write);
int copy_from_user(void* dst, const void* user_src, size_t len);
int copy_to_user(void* user_dst, const void* src, size_t len);

/*
 * Copies a NUL-terminated user string into dst (capacity cap, always
 * terminated on success). Returns 0 on success, -1 on a bad pointer, and
 * -2 if the string does not fit.
 */
int copy_string_from_user(char* dst, size_t cap, const char* user_src);

#endif
