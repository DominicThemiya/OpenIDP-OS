#include <memory/pmm.h>
#include <drivers/com1.h>
#include <utility/kstring.h>
#include <utility/spinlock.h>
#include <limine.h>

__attribute__((used, section(".limine_requests")))
static volatile struct limine_memmap_request memmap_request = {
    .id = LIMINE_MEMMAP_REQUEST_ID,
    .revision = 0
};

__attribute__((used, section(".limine_requests")))
static volatile struct limine_executable_address_request executable_address_request = {
    .id = LIMINE_EXECUTABLE_ADDRESS_REQUEST_ID,
    .revision = 0
};

__attribute__((used, section(".limine_requests")))
static volatile struct limine_executable_file_request executable_file_request = {
    .id = LIMINE_EXECUTABLE_FILE_REQUEST_ID,
    .revision = 0
};

static spinlock_t pmm_lock = SPINLOCK_INIT;

static inline uint64_t bitmap_idx(uint64_t x, uint64_t y) {
    return ((x * BITS_PER_ROW) + y);
}

static inline uint64_t bitmap_addr(uint64_t x, uint64_t y) {
    return (bitmap_idx(x, y) * PAGE_SIZE);
}

static inline uint64_t bitmap_location(phys_addr_t addr) {
    return (addr / PAGE_SIZE);
}

static inline uint64_t bitmap_addr_row(phys_addr_t addr) {
    return (bitmap_location(addr) / BITS_PER_ROW);
}

static inline uint64_t bitmap_addr_col(phys_addr_t addr) {
    return (bitmap_location(addr) % BITS_PER_ROW);
}

static inline uint64_t pages_to_mib(uint64_t pages) {
    return pages >> 8;
}

uint64_t kernel_size;
virt_addr_t kernel_virt_base;

/* PMM */
static virt_addr_t* bitmap;
static uint64_t total_pages;
static uint64_t used_pages;

/*
 * used_pages only changes when a bit actually flips, so marking an
 * already-used page (e.g. the kernel, which sits in non-usable memory)
 * doesn't skew the count.
 */
void pmm_free_page(uint64_t addr) {
    if (bitmap_location(addr) >= total_pages) return;
    uint64_t row = bitmap_addr_row(addr);
    uint64_t bit = 1ULL << bitmap_addr_col(addr);
    if (bitmap[row] & bit) {
        bitmap[row] &= ~bit;
        used_pages--;
    }
}

void pmm_set_page(uint64_t addr) {
    if (bitmap_location(addr) >= total_pages) return;
    uint64_t row = bitmap_addr_row(addr);
    uint64_t bit = 1ULL << bitmap_addr_col(addr);
    if (!(bitmap[row] & bit)) {
        bitmap[row] |= bit;
        used_pages++;
    }
}

bool pmm_page_taken(uint64_t addr) {
    uint64_t row = bitmap_addr_row(addr);
    uint64_t col = bitmap_addr_col(addr);
    return (bitmap[row] & (1ULL << col)) != 0;
}

void bitmap_unset(uint64_t idx) {
    uint64_t row = idx / BITS_PER_ROW;
    uint64_t bit = 1ULL << (idx % BITS_PER_ROW);
    if (bitmap[row] & bit) {
        bitmap[row] &= ~bit;
        used_pages--;
    }
}

void bitmap_set(uint64_t idx) {
    uint64_t row = idx / BITS_PER_ROW;
    uint64_t bit = 1ULL << (idx % BITS_PER_ROW);
    if (!(bitmap[row] & bit)) {
        bitmap[row] |= bit;
        used_pages++;
    }
}

bool bitmap_test(uint64_t idx) {
    uint64_t row = idx / BITS_PER_ROW;
    uint64_t col = idx % BITS_PER_ROW;
    return (bitmap[row] & (1ULL << col)) != 0;
}

void pmm_init() {
    struct limine_memmap_response* memmap = memmap_request.response;
    
    if (memmap == NULL || memmap->entry_count < 1) {
        serial_write_str("[PMM](pmm_init) Error getting memmap from Limine.\n");
        serial_write_str("[PMM](pmm_init) Hanging\n");
        while(1);
    }
    
    phys_addr_t max_addr = 0;
    for (uint64_t i = 0; i < memmap->entry_count; i++) {
        struct limine_memmap_entry* entry = memmap->entries[i];
        
        if (entry->type == LIMINE_MEMMAP_USABLE
            /* || entry->type == LIMINE_MEMMAP_BOOTLOADER_RECLAIMABLE*/) {
            phys_addr_t top = entry->base + entry->length;
            if (top > max_addr) {
                max_addr = top;
            }
        }
    }

    total_pages = max_addr / PAGE_SIZE;
    serial_printf(
        "[PMM](pmm_init) Total pages detected: %u (%u.%u MiB)\n", 
        total_pages, pages_to_mib(total_pages), ((total_pages % 256) * 4)
    );
    
    /* Whole 64-bit words: the bitmap is read and written a word at a time. */
    uint64_t bytes_needed = ((total_pages + BITS_PER_ROW - 1) / BITS_PER_ROW) * sizeof(uint64_t);
    serial_printf("[PMM](pmm_init) Bytes needed for bitmap: %u\n", bytes_needed);

    phys_addr_t bitmap_phys = 0;
    for (uint64_t i = 0; i < memmap->entry_count; i++) {
        struct limine_memmap_entry* entry = memmap->entries[i];
        
        if (entry->type == LIMINE_MEMMAP_USABLE) {
            if (entry->length >= bytes_needed) {
                bitmap_phys = entry->base;
                bitmap = (virt_addr_t*)phys_to_virt(entry->base);
                serial_printf("[PMM](pmm_init) Bitmap placed at (PHYS)0x%x @ (VIRT)0x%x\n", 
                    bitmap_phys, (uint64_t)bitmap
                );

                memset(bitmap, 0xFF, bytes_needed);
                break;
            }
        }
    }

    used_pages = total_pages;

    for (uint64_t i = 0; i < memmap->entry_count; i++) {
        struct limine_memmap_entry* entry = memmap->entries[i];

        /* Only walk usable entries: reserved/MMIO ranges can be enormous. */
        if (entry->type != LIMINE_MEMMAP_USABLE) {
            continue;
        }

        uint64_t start = (entry->base + PAGE_SIZE - 1) & ~(uint64_t)(PAGE_SIZE - 1);
        uint64_t end = (entry->base + entry->length) & ~(uint64_t)(PAGE_SIZE - 1);
        for (uint64_t j = start; j < end; j += PAGE_SIZE) {
            pmm_free_page(j);
        }
    }

    /* Physical page 0 is never handed out: pmm_alloc uses 0 to mean failure. */
    pmm_set_page(0);

    uint64_t free_pages = total_pages - used_pages;
    uint64_t mib_free = pages_to_mib(free_pages);
    serial_printf(
        "[PMM](pmm_init) Usable pages marked free: %u (%u.%u MiB)\n",
        free_pages, mib_free, ((used_pages % 256) * 4)
    );

    for (uint64_t i = 0; i < bytes_needed; i += PAGE_SIZE) {
        pmm_set_page(bitmap_phys + i);
    }
    serial_printf("[PMM](pmm_init) Locked bitmap pages.\n");

    kernel_size = executable_file_request.response->executable_file->size;
    kernel_virt_base = executable_address_request.response->virtual_base;
    uint64_t kernel_base = executable_address_request.response->physical_base;
    serial_printf("[PMM](pmm_init) Kernel base found at (PHYS)0x%x of (SIZE)%d bytes\n", kernel_base, kernel_size);

    for (uint64_t i = 0; i < kernel_size; i+= PAGE_SIZE) {
        pmm_set_page(kernel_base + i);
    }
    serial_printf("[PMM](pmm_init) Locked kernel pages.\n");

    serial_printf("[PMM](pmm_init) [TODO]: Lock other important memory.\n");

    serial_printf(
        "[PMM](pmm_init) Usage after initialization: (%u pages/%u pages) (%u.%u MiB/%u.%u MiB)\n",
        used_pages, total_pages, pages_to_mib(used_pages), 
        ((used_pages % 256) * 4), pages_to_mib(total_pages), ((total_pages % 256) * 4)
    );
}

/* Lowest page index that might be free; scans start here instead of at 0. */
static uint64_t search_hint = 0;

/* Finds frame_count contiguous free pages in [from, to). Caller holds pmm_lock. */
static int64_t pmm_find_run(uint64_t from, uint64_t to, size_t frame_count) {
    uint64_t start_bit = 0;
    uint64_t free_count = 0;

    for (uint64_t i = from; i < to; i++) {
        /* Skip fully used 64-page words quickly. */
        if (free_count == 0 && (i % BITS_PER_ROW) == 0 && i + BITS_PER_ROW <= to &&
            bitmap[i / BITS_PER_ROW] == ~0ULL) {
            i += BITS_PER_ROW - 1;
            continue;
        }

        if (!bitmap_test(i)) {
            if (free_count == 0) {
                start_bit = i;
            }
            if (++free_count == frame_count) {
                return (int64_t)start_bit;
            }
        } else {
            free_count = 0;
        }
    }
    return -1;
}

phys_addr_t pmm_alloc(size_t frame_count) {
    if (frame_count == 0) {
        return 0x0;
    }

    uint64_t flags = spinlock_lock_irqsave(&pmm_lock);

    int64_t start = pmm_find_run(search_hint, total_pages, frame_count);
    if (start < 0 && search_hint > 0) {
        start = pmm_find_run(0, total_pages, frame_count);
    }

    if (start < 0) {
        spinlock_unlock_irqrestore(&pmm_lock, flags);
        return 0x0;
    }

    for (uint64_t j = 0; j < frame_count; j++) {
        bitmap_set((uint64_t)start + j);
    }
    search_hint = (uint64_t)start + frame_count;

    spinlock_unlock_irqrestore(&pmm_lock, flags);
    return (phys_addr_t)start * PAGE_SIZE;
}

void pmm_free(phys_addr_t addr, size_t frame_count) {
    uint64_t flags = spinlock_lock_irqsave(&pmm_lock);
    uint64_t start_idx = bitmap_location(addr);

    for (uint64_t i = 0; i < frame_count; i++) {
        uint64_t idx = start_idx + i;
        /* Ignore double frees so used_pages stays accurate. */
        if (idx < total_pages && bitmap_test(idx)) {
            bitmap_unset(idx);
        }
    }

    if (start_idx < search_hint) {
        search_hint = start_idx;
    }

    spinlock_unlock_irqrestore(&pmm_lock, flags);
}

uint64_t pmm_get_total_pages(void) {
    return total_pages;
}

uint64_t pmm_get_used_pages(void) {
    return used_pages;
}