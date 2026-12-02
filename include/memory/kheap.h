/* date = February 17th 2026 9:32 pm */

#ifndef KHEAP_H
#define KHEAP_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <utility/hhdm.h>

void kheap_init();
void* kmalloc(size_t size);
void kfree(void* ptr);

/*
 * Called by each CPU on every scheduler tick: flushes its TLB when heap
 * pages have been unmapped since its last flush, so their frames can be
 * reused safely.
 */
void kheap_tlb_sync(size_t cpu_index);

#endif //KHEAP_H
