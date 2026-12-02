#include <memory/kheap.h>
#include <memory/pmm.h>
#include <memory/vmm.h>
#include <multitasking/smp.h>
#include <drivers/com1.h>
#include <utility/align.h>
#include <utility/kstring.h>
#include <utility/spinlock.h>

/*
 * Kernel heap.
 *
 *  - Small allocations (<= 2048 bytes) come from per-size slab pages.
 *  - Large allocations get their own run of pages, mapped on demand and
 *    returned to the PMM when freed.
 *
 * Heap virtual address space is a bump region above the kernel image plus a
 * sorted, coalesced list of freed ranges that is reused first.
 *
 * Freeing a large block cannot hand its physical pages back immediately:
 * heap mappings are shared by every CPU and another CPU may still hold a
 * stale TLB entry for them. Instead the pages are unmapped (PRESENT cleared,
 * physical address kept in the PTE) and queued with a TLB generation number.
 * Every CPU flushes its TLB on its next scheduler tick once the generation
 * changes (kheap_tlb_sync); when all CPUs have caught up, the reclaimer
 * frees the frames and reuses the address range. This avoids synchronous
 * shootdown IPIs, which could deadlock because kfree is called with other
 * spinlocks held and interrupts disabled.
 *
 * All state is protected by heap_lock. Functions named *_locked expect it
 * to be held.
 */

#define KERNEL_HEAP_PADDING 0x200000
#define KHEAP_VA_LIMIT      0xFFFFFFFFFFC00000ULL   /* stay clear of the top of the address space */
#define KHEAP_MAX_ALLOC     (256ULL * 1024 * 1024)
#define KHEAP_MAX_CPUS      64

#define SLAB_MAGIC 0x534C4142u
#define LARGE_MAGIC 0x4C415247u
#define LARGE_FREED_MAGIC 0x46524545u
#define MAX_SLAB_CLASSES 8
#define KHEAP_ALIGN 16

static spinlock_t heap_lock = SPINLOCK_INIT;

typedef struct slab_page {
    uint32_t magic;
    uint16_t class_idx;
    uint16_t capacity;
    uint16_t used;
    uint16_t bitmap_words;
    uint32_t objects_offset;   /* 16-byte aligned start of the objects */
    struct slab_page* next;
} slab_page_t;

typedef struct {
    size_t object_size;
    slab_page_t* pages;
} slab_class_t;

/* Header at the start of a large block; sized to keep user data 16-aligned. */
typedef struct large_alloc_header {
    uint32_t magic;
    uint32_t page_count;
    size_t requested_size;
    struct large_alloc_header* prev;
    struct large_alloc_header* next;
} large_alloc_header_t;

_Static_assert(sizeof(large_alloc_header_t) % KHEAP_ALIGN == 0, "large header must keep 16-byte alignment");

/* A range of heap virtual address space: free, or waiting for reclaim. */
typedef struct va_range {
    virt_addr_t base;
    size_t pages;
    uint64_t gen;
    struct va_range* next;
} va_range_t;

/* va_range_t nodes come from the 32-byte slab class (index 1). */
#define VA_NODE_CLASS 1
_Static_assert(sizeof(va_range_t) <= 32, "va_range_t must fit the 32-byte slab class");

static const size_t slab_sizes[MAX_SLAB_CLASSES] = {
    16, 32, 64, 128, 256, 512, 1024, 2048
};

static slab_class_t slab_classes[MAX_SLAB_CLASSES];
static virt_addr_t kheap_start;
static virt_addr_t heap_current_max;

static va_range_t* va_free_list = NULL;       /* sorted by base, coalesced */
static va_range_t* pending_list = NULL;       /* unmapped, frames not yet freed */
static large_alloc_header_t* live_large = NULL;

static volatile uint64_t tlb_gen = 0;
static volatile uint64_t cpu_seen_gen[KHEAP_MAX_CPUS];

extern virt_addr_t* kernel_pml4;
extern virt_addr_t kernel_virt_base;
extern uint64_t kernel_size;

static void* slab_alloc_locked(uint16_t class_idx);
static void slab_free_locked(void* ptr);

static __attribute__((noreturn)) void kheap_panic(const char* msg) {
    serial_printf("[KHEAP] Panic: %s\n", msg);
    for (;;) {
        asm volatile ("cli; hlt");
    }
}

static inline virt_addr_t page_align_down(virt_addr_t addr) {
    return addr & ~(virt_addr_t)(PAGE_SIZE - 1);
}

/* ---------------------------------------------------------------------- */
/* Virtual address space                                                   */
/* ---------------------------------------------------------------------- */

/* Takes `pages` pages of heap address space. Returns 0 if exhausted. */
static virt_addr_t va_take_locked(size_t pages) {
    va_range_t** prev = &va_free_list;
    for (va_range_t* r = va_free_list; r != NULL; prev = &r->next, r = r->next) {
        if (r->pages < pages) {
            continue;
        }

        virt_addr_t base = r->base;
        r->base += pages * PAGE_SIZE;
        r->pages -= pages;
        if (r->pages == 0) {
            *prev = r->next;
            slab_free_locked(r);
        }
        return base;
    }

    if (pages > (KHEAP_VA_LIMIT - heap_current_max) / PAGE_SIZE) {
        return 0;
    }

    virt_addr_t base = heap_current_max;
    heap_current_max += pages * PAGE_SIZE;
    return base;
}

/* Returns a range (described by `node`, which this takes ownership of). */
static void va_give_locked(va_range_t* node) {
    va_range_t* prev = NULL;
    va_range_t* cur = va_free_list;
    while (cur != NULL && cur->base < node->base) {
        prev = cur;
        cur = cur->next;
    }

    node->next = cur;
    if (prev) {
        prev->next = node;
    } else {
        va_free_list = node;
    }

    /* Merge with the following range. */
    if (cur != NULL && node->base + node->pages * PAGE_SIZE == cur->base) {
        node->pages += cur->pages;
        node->next = cur->next;
        slab_free_locked(cur);
    }

    /* Merge with the preceding range. */
    if (prev != NULL && prev->base + prev->pages * PAGE_SIZE == node->base) {
        prev->pages += node->pages;
        prev->next = node->next;
        slab_free_locked(node);
        node = prev;
    }

    /* A free range at the very top just lowers the bump pointer. */
    if (node->next == NULL && node->base + node->pages * PAGE_SIZE == heap_current_max) {
        heap_current_max = node->base;
        if (va_free_list == node) {
            va_free_list = NULL;
        } else {
            va_range_t* it = va_free_list;
            while (it->next != node) {
                it = it->next;
            }
            it->next = NULL;
        }
        slab_free_locked(node);
    }
}

/* ---------------------------------------------------------------------- */
/* Page mapping and deferred reclaim                                       */
/* ---------------------------------------------------------------------- */

/* Maps and zeroes fresh frames for [base, base + pages). Undoes itself on failure. */
static int map_pages_locked(virt_addr_t base, size_t pages) {
    for (size_t i = 0; i < pages; i++) {
        virt_addr_t va = base + i * PAGE_SIZE;
        phys_addr_t phys = pmm_alloc(1);

        if (phys == 0 || vmm_map_page((phys_addr_t*)kernel_pml4, va, phys, PT_FLAG_PRESENT | PT_FLAG_WRITE) != 0) {
            if (phys != 0) {
                pmm_free(phys, 1);
            }
            /* These pages were only ever touched by this CPU, which invlpg's them. */
            for (size_t j = 0; j < i; j++) {
                virt_addr_t undo = base + j * PAGE_SIZE;
                uint64_t* pte = vmm_get_pte((phys_addr_t*)kernel_pml4, undo);
                if (pte != NULL) {
                    pmm_free(*pte & PTE_ADDR_MASK, 1);
                    *pte = 0;
                    asm volatile("invlpg (%0)" :: "r"(undo) : "memory");
                }
            }
            return -1;
        }

        memset((void*)va, 0, PAGE_SIZE);
    }
    return 0;
}

/* Lowest TLB generation that every CPU has flushed past. */
static uint64_t min_seen_gen(void) {
    size_t cpus = smp_get_cpu_count();
    if (cpus == 0) cpus = 1;
    if (cpus > KHEAP_MAX_CPUS) cpus = KHEAP_MAX_CPUS;

    uint64_t min = __atomic_load_n(&cpu_seen_gen[0], __ATOMIC_ACQUIRE);
    for (size_t i = 1; i < cpus; i++) {
        uint64_t seen = __atomic_load_n(&cpu_seen_gen[i], __ATOMIC_ACQUIRE);
        if (seen < min) min = seen;
    }
    return min;
}

/* Frees the frames of pending ranges that no CPU can still have cached. */
static void reclaim_locked(void) {
    if (pending_list == NULL) {
        return;
    }

    uint64_t safe_gen = min_seen_gen();
    va_range_t** prev = &pending_list;
    va_range_t* r = pending_list;

    while (r != NULL) {
        va_range_t* next = r->next;

        if (r->gen > safe_gen) {
            prev = &r->next;
            r = next;
            continue;
        }

        *prev = next;
        for (size_t i = 0; i < r->pages; i++) {
            uint64_t* pte = vmm_get_pte((phys_addr_t*)kernel_pml4, r->base + i * PAGE_SIZE);
            if (pte != NULL && (*pte & PTE_ADDR_MASK) != 0) {
                pmm_free(*pte & PTE_ADDR_MASK, 1);
                *pte = 0;
            }
        }
        va_give_locked(r);
        r = next;
    }
}

void kheap_tlb_sync(size_t cpu_index) {
    if (cpu_index >= KHEAP_MAX_CPUS) {
        return;
    }

    uint64_t gen = __atomic_load_n(&tlb_gen, __ATOMIC_ACQUIRE);
    if (__atomic_load_n(&cpu_seen_gen[cpu_index], __ATOMIC_RELAXED) == gen) {
        return;
    }

    /* Reloading CR3 drops every non-global TLB entry, heap mappings included. */
    write_cr3(read_cr3());
    __atomic_store_n(&cpu_seen_gen[cpu_index], gen, __ATOMIC_RELEASE);
}

/* ---------------------------------------------------------------------- */
/* Slab allocator                                                          */
/* ---------------------------------------------------------------------- */

static inline uint64_t* slab_bitmap(slab_page_t* page) {
    return (uint64_t*)((uintptr_t)page + sizeof(slab_page_t));
}

static uint16_t slab_layout_for_class(size_t object_size, uint16_t* out_words, uint32_t* out_offset) {
    size_t header_size = sizeof(slab_page_t);

    for (size_t cap = (PAGE_SIZE - header_size) / object_size; cap > 0; cap--) {
        uint16_t words = (uint16_t)((cap + 63) / 64);
        size_t offset = ALIGN_UP(header_size + (size_t)words * sizeof(uint64_t), KHEAP_ALIGN);

        if (offset + cap * object_size <= PAGE_SIZE) {
            *out_words = words;
            *out_offset = (uint32_t)offset;
            return (uint16_t)cap;
        }
    }

    return 0;
}

static slab_page_t* slab_new_page_locked(uint16_t class_idx) {
    uint16_t words = 0;
    uint32_t offset = 0;
    uint16_t capacity = slab_layout_for_class(slab_classes[class_idx].object_size, &words, &offset);
    if (!capacity) {
        kheap_panic("invalid slab class layout");
    }

    virt_addr_t base = va_take_locked(1);
    if (base == 0) {
        return NULL;
    }
    if (map_pages_locked(base, 1) != 0) {
        /* Out of memory; this one page of address space is not reused. */
        return NULL;
    }

    slab_page_t* page = (slab_page_t*)base;
    page->magic = SLAB_MAGIC;
    page->class_idx = class_idx;
    page->capacity = capacity;
    page->used = 0;
    page->bitmap_words = words;
    page->objects_offset = offset;
    page->next = slab_classes[class_idx].pages;

    slab_classes[class_idx].pages = page;
    return page;
}

static int slab_first_free_idx(slab_page_t* page) {
    uint64_t* bitmap = slab_bitmap(page);

    for (uint16_t word_idx = 0; word_idx < page->bitmap_words; word_idx++) {
        if (bitmap[word_idx] == UINT64_MAX) {
            continue;
        }

        for (uint16_t bit = 0; bit < 64; bit++) {
            uint16_t idx = (uint16_t)(word_idx * 64 + bit);
            if (idx >= page->capacity) {
                return -1;
            }
            if (!(bitmap[word_idx] & (1ULL << bit))) {
                return idx;
            }
        }
    }

    return -1;
}

static void* slab_alloc_locked(uint16_t class_idx) {
    slab_page_t* page = slab_classes[class_idx].pages;

    while (page && page->used == page->capacity) {
        page = page->next;
    }

    if (!page) {
        page = slab_new_page_locked(class_idx);
        if (!page) {
            return NULL;
        }
    }

    int idx = slab_first_free_idx(page);
    if (idx < 0) {
        kheap_panic("corrupt slab bitmap");
    }

    uint64_t* bitmap = slab_bitmap(page);
    bitmap[idx / 64] |= (1ULL << (idx % 64));
    page->used++;

    return (void*)((uintptr_t)page + page->objects_offset + (size_t)idx * slab_classes[class_idx].object_size);
}

/* 1 if `page` is a slab page this heap created (not just data that looks like one). */
static int slab_page_is_registered_locked(const slab_page_t* page) {
    if (page->magic != SLAB_MAGIC || page->class_idx >= MAX_SLAB_CLASSES) {
        return 0;
    }
    for (slab_page_t* it = slab_classes[page->class_idx].pages; it != NULL; it = it->next) {
        if (it == page) {
            return 1;
        }
    }
    return 0;
}

static void slab_free_locked(void* ptr) {
    slab_page_t* page = (slab_page_t*)page_align_down((virt_addr_t)ptr);
    uintptr_t objects_start = (uintptr_t)page + page->objects_offset;
    size_t object_size = slab_classes[page->class_idx].object_size;
    uintptr_t ptr_addr = (uintptr_t)ptr;

    if (ptr_addr < objects_start || (ptr_addr - objects_start) % object_size != 0) {
        serial_printf("[KHEAP](kfree) Bad slab pointer 0x%x\n", (uint64_t)ptr);
        return;
    }

    size_t idx = (ptr_addr - objects_start) / object_size;
    if (idx >= page->capacity) {
        serial_printf("[KHEAP](kfree) Slab pointer out of range 0x%x\n", (uint64_t)ptr);
        return;
    }

    uint64_t* bitmap = slab_bitmap(page);
    uint64_t bit = 1ULL << (idx % 64);
    if (!(bitmap[idx / 64] & bit)) {
        serial_printf("[KHEAP](kfree) Double free detected for 0x%x\n", (uint64_t)ptr);
        return;
    }

    bitmap[idx / 64] &= ~bit;
    page->used--;
}

/* ---------------------------------------------------------------------- */
/* Large allocations                                                       */
/* ---------------------------------------------------------------------- */

static void* large_alloc_locked(size_t size) {
    size_t pages = (size + sizeof(large_alloc_header_t) + PAGE_SIZE - 1) / PAGE_SIZE;

    virt_addr_t base = va_take_locked(pages);
    if (base == 0) {
        return NULL;
    }

    if (map_pages_locked(base, pages) != 0) {
        va_range_t* node = slab_alloc_locked(VA_NODE_CLASS);
        if (node != NULL) {
            node->base = base;
            node->pages = pages;
            va_give_locked(node);
        }
        return NULL;
    }

    large_alloc_header_t* header = (large_alloc_header_t*)base;
    header->magic = LARGE_MAGIC;
    header->page_count = (uint32_t)pages;
    header->requested_size = size;
    header->prev = NULL;
    header->next = live_large;
    if (live_large) live_large->prev = header;
    live_large = header;

    return (void*)(base + sizeof(large_alloc_header_t));
}

static int large_is_live_locked(const large_alloc_header_t* header) {
    for (large_alloc_header_t* it = live_large; it != NULL; it = it->next) {
        if (it == header) {
            return 1;
        }
    }
    return 0;
}

static void large_free_locked(large_alloc_header_t* header) {
    va_range_t* node = slab_alloc_locked(VA_NODE_CLASS);
    if (node == NULL) {
        /* Can't track it for reclaim: keep the block allocated rather than risk reuse. */
        serial_printf("[KHEAP](kfree) Out of memory; leaking large block 0x%x\n", (uint64_t)header);
        return;
    }

    if (header->prev) header->prev->next = header->next; else live_large = header->next;
    if (header->next) header->next->prev = header->prev;

    virt_addr_t base = (virt_addr_t)header;
    size_t pages = header->page_count;
    header->magic = LARGE_FREED_MAGIC;

    /* Unmap now (keeping the frame address in the PTE); free frames after every CPU flushes. */
    for (size_t i = 0; i < pages; i++) {
        virt_addr_t va = base + i * PAGE_SIZE;
        uint64_t* pte = vmm_get_pte((phys_addr_t*)kernel_pml4, va);
        if (pte != NULL) {
            *pte &= ~PT_FLAG_PRESENT;
            asm volatile("invlpg (%0)" :: "r"(va) : "memory");
        }
    }

    node->base = base;
    node->pages = pages;
    node->gen = __atomic_add_fetch(&tlb_gen, 1, __ATOMIC_ACQ_REL);
    node->next = pending_list;
    pending_list = node;
}

/* ---------------------------------------------------------------------- */
/* Public interface                                                        */
/* ---------------------------------------------------------------------- */

void kheap_init() {
    if (!kernel_virt_base || !kernel_size) {
        kheap_panic("kernel address and size not set; initialize the PMM first");
    }

    virt_addr_t kernel_end = kernel_virt_base + ALIGN_UP(kernel_size, PAGE_SIZE);
    kheap_start = ALIGN_UP(kernel_end + KERNEL_HEAP_PADDING, PAGE_SIZE);
    heap_current_max = kheap_start;

    for (uint16_t i = 0; i < MAX_SLAB_CLASSES; i++) {
        slab_classes[i].object_size = slab_sizes[i];
        slab_classes[i].pages = NULL;
    }

    serial_printf("[KHEAP](kheap_init) Heap initialized at 0x%x\n", kheap_start);
}

void* kmalloc(size_t size) {
    if (size == 0 || size > KHEAP_MAX_ALLOC) {
        return NULL;
    }

    uint64_t flags = spinlock_lock_irqsave(&heap_lock);
    reclaim_locked();

    void* result = NULL;
    uint16_t class_idx = MAX_SLAB_CLASSES;
    for (uint16_t i = 0; i < MAX_SLAB_CLASSES; i++) {
        if (size <= slab_classes[i].object_size) {
            class_idx = i;
            break;
        }
    }

    if (class_idx < MAX_SLAB_CLASSES) {
        result = slab_alloc_locked(class_idx);
    } else {
        result = large_alloc_locked(size);
    }

    spinlock_unlock_irqrestore(&heap_lock, flags);

    if (result == NULL) {
        serial_printf("[KHEAP](kmalloc) Out of memory for %u bytes\n", (uint64_t)size);
    }
    return result;
}

void kfree(void* ptr) {
    if (!ptr) {
        return;
    }

    virt_addr_t addr = (virt_addr_t)ptr;
    if (addr < kheap_start || addr >= KHEAP_VA_LIMIT) {
        serial_printf("[KHEAP](kfree) Pointer outside the heap 0x%x\n", (uint64_t)ptr);
        return;
    }

    uint64_t flags = spinlock_lock_irqsave(&heap_lock);

    virt_addr_t page_base = page_align_down(addr);
    large_alloc_header_t* header = (large_alloc_header_t*)page_base;

    /* Never read a page that isn't mapped (e.g. a large block already freed). */
    uint64_t* pte = vmm_get_pte((phys_addr_t*)kernel_pml4, page_base);
    if (pte == NULL || !(*pte & PT_FLAG_PRESENT)) {
        spinlock_unlock_irqrestore(&heap_lock, flags);
        serial_printf("[KHEAP](kfree) Not a live allocation (unmapped): 0x%x\n", (uint64_t)ptr);
        return;
    }

    if (addr == page_base + sizeof(large_alloc_header_t) &&
        header->magic == LARGE_MAGIC && large_is_live_locked(header)) {
        large_free_locked(header);
    } else if (slab_page_is_registered_locked((const slab_page_t*)page_base)) {
        slab_free_locked(ptr);
    } else {
        serial_printf("[KHEAP](kfree) Not a live allocation: 0x%x\n", (uint64_t)ptr);
    }

    reclaim_locked();
    spinlock_unlock_irqrestore(&heap_lock, flags);
}
