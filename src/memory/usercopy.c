#include <memory/usercopy.h>
#include <memory/pmm.h>
#include <memory/vmm.h>
#include <utility/hhdm.h>
#include <utility/kstring.h>

static phys_addr_t* current_pml4(void) {
    return (phys_addr_t*)phys_to_virt(read_cr3() & CR3_ADDR_MASK);
}

int user_range_ok(const void* ptr, size_t len, int write) {
    uint64_t start = (uint64_t)ptr;

    if (len == 0) {
        return 1;
    }
    if (start == 0 || start >= USER_ADDR_LIMIT || len > USER_ADDR_LIMIT - start) {
        return 0;
    }

    phys_addr_t* pml4 = current_pml4();
    uint64_t end = start + len;
    for (uint64_t page = start & ~(uint64_t)(PAGE_SIZE - 1); page < end; page += PAGE_SIZE) {
        if (!vmm_user_page_accessible(pml4, page, write)) {
            return 0;
        }
    }
    return 1;
}

int copy_from_user(void* dst, const void* user_src, size_t len) {
    if (!user_range_ok(user_src, len, 0)) {
        return -1;
    }
    memcpy(dst, user_src, len);
    return 0;
}

int copy_to_user(void* user_dst, const void* src, size_t len) {
    if (!user_range_ok(user_dst, len, 1)) {
        return -1;
    }
    memcpy(user_dst, src, len);
    return 0;
}

int copy_string_from_user(char* dst, size_t cap, const char* user_src) {
    if (dst == NULL || cap == 0) {
        return -1;
    }

    uint64_t addr = (uint64_t)user_src;
    if (addr == 0 || addr >= USER_ADDR_LIMIT) {
        return -1;
    }

    phys_addr_t* pml4 = current_pml4();
    uint64_t checked_page = UINT64_MAX;

    for (size_t i = 0; i < cap; i++, addr++) {
        if (addr >= USER_ADDR_LIMIT) {
            return -1;
        }

        uint64_t page = addr & ~(uint64_t)(PAGE_SIZE - 1);
        if (page != checked_page) {
            if (!vmm_user_page_accessible(pml4, page, 0)) {
                return -1;
            }
            checked_page = page;
        }

        char c = *(const char*)addr;
        dst[i] = c;
        if (c == '\0') {
            return 0;
        }
    }

    dst[cap - 1] = '\0';
    return -2;
}
