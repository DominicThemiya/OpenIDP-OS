#include <memory/vmm.h>
#include <memory/pmm.h>
#include <drivers/com1.h>
#include <utility/kstring.h>

virt_addr_t* kernel_pml4 = NULL;

static inline phys_addr_t cr3_phys_addr(uint64_t pte) {
    return (pte & CR3_ADDR_MASK);
}

void vmm_init() {
    phys_addr_t pml4_phys = pmm_alloc(1);
    kernel_pml4 = (virt_addr_t*)phys_to_virt(pml4_phys);
    memset(kernel_pml4, 0, PAGE_SIZE);

    phys_addr_t current_cr3 = read_cr3();
    virt_addr_t* current_pml4 = (virt_addr_t*)phys_to_virt(cr3_phys_addr(current_cr3));

    for (uint64_t i = 256; i < 512; i++) {
        kernel_pml4[i] = current_pml4[i];
    }

    uint64_t new_cr3 =
    (pml4_phys & CR3_ADDR_MASK) |
    (current_cr3 & ~CR3_ADDR_MASK);

    write_cr3(new_cr3);
    serial_printf("[VMM](vmm_init) Initialized. Switched to new PML4 @(PHYS)0x%x\n", pml4_phys);
}

static inline size_t pml4_idx(virt_addr_t addr) {
    return ((addr >> 39) & BITS_9_MASK);
}

static inline size_t pdpr_idx(virt_addr_t addr) {
    return ((addr >> 30) & BITS_9_MASK);
}

static inline size_t pd_idx(virt_addr_t addr) {
    return ((addr >> 21) & BITS_9_MASK);
}

static inline size_t pt_idx(virt_addr_t addr) {
    return ((addr >> 12) & BITS_9_MASK);
}

static inline phys_addr_t pte_phys_addr(uint64_t pte) {
    return (pte & PTE_ADDR_MASK);
}

#define VMM_USER_HALF_END 0x0000800000000000ULL

/*
 * Returns the next-level table for entry `idx`, allocating it if needed.
 * Intermediate entries only get the USER bit for lower-half (user) addresses,
 * so kernel-half tables shared by every process never become user-reachable.
 */
static virt_addr_t* vmm_next_level(virt_addr_t* table, size_t idx, int user_half) {
    if (!(table[idx] & PT_FLAG_PRESENT)) {
        phys_addr_t new_phys = pmm_alloc(1);
        if (new_phys == 0) {
            return NULL;
        }
        virt_addr_t* new_virt = (virt_addr_t*)phys_to_virt(new_phys);
        memset(new_virt, 0, PAGE_SIZE);

        uint64_t flags = PT_FLAG_PRESENT | PT_FLAG_WRITE;
        if (user_half) {
            flags |= PT_FLAG_USER;
        }
        table[idx] = new_phys | flags;
    }
    return (virt_addr_t*)phys_to_virt(pte_phys_addr(table[idx]));
}

int vmm_map_page(phys_addr_t* pml4, virt_addr_t virt, phys_addr_t phys, uint64_t flags) {
    int user_half = virt < VMM_USER_HALF_END;

    virt_addr_t* pdpr = vmm_next_level((virt_addr_t*)pml4, pml4_idx(virt), user_half);
    if (pdpr == NULL) return -1;
    virt_addr_t* pd = vmm_next_level(pdpr, pdpr_idx(virt), user_half);
    if (pd == NULL) return -1;
    virt_addr_t* pt = vmm_next_level(pd, pd_idx(virt), user_half);
    if (pt == NULL) return -1;

    pt[pt_idx(virt)] = phys | flags | PT_FLAG_PRESENT;

    __asm__ volatile("invlpg (%0)" :: "r" (virt) : "memory");
    return 0;
}

uint64_t* vmm_get_pte(phys_addr_t* pml4, virt_addr_t virt) {
    uint64_t e = pml4[pml4_idx(virt)];
    if (!(e & PT_FLAG_PRESENT)) return NULL;
    virt_addr_t* pdpr = (virt_addr_t*)phys_to_virt(pte_phys_addr(e));

    e = pdpr[pdpr_idx(virt)];
    if (!(e & PT_FLAG_PRESENT) || (e & PT_FLAG_HUGE)) return NULL;
    virt_addr_t* pd = (virt_addr_t*)phys_to_virt(pte_phys_addr(e));

    e = pd[pd_idx(virt)];
    if (!(e & PT_FLAG_PRESENT) || (e & PT_FLAG_HUGE)) return NULL;
    virt_addr_t* pt = (virt_addr_t*)phys_to_virt(pte_phys_addr(e));

    return (uint64_t*)&pt[pt_idx(virt)];
}

int vmm_user_page_accessible(phys_addr_t* pml4, virt_addr_t virt, int write) {
    if (virt >= VMM_USER_HALF_END) {
        return 0;
    }

    uint64_t need = PT_FLAG_PRESENT | PT_FLAG_USER | (write ? PT_FLAG_WRITE : 0);

    uint64_t e = pml4[pml4_idx(virt)];
    if ((e & need) != need) return 0;
    virt_addr_t* pdpr = (virt_addr_t*)phys_to_virt(pte_phys_addr(e));

    e = pdpr[pdpr_idx(virt)];
    if ((e & need) != need || (e & PT_FLAG_HUGE)) return 0;
    virt_addr_t* pd = (virt_addr_t*)phys_to_virt(pte_phys_addr(e));

    e = pd[pd_idx(virt)];
    if ((e & need) != need || (e & PT_FLAG_HUGE)) return 0;
    virt_addr_t* pt = (virt_addr_t*)phys_to_virt(pte_phys_addr(e));

    e = pt[pt_idx(virt)];
    return (e & need) == need;
}

void vmm_unmap_page(phys_addr_t* pml4, virt_addr_t virt) {
    uint64_t* pte = vmm_get_pte(pml4, virt);
    if (pte == NULL) {
        return;
    }

    *pte = 0;

    __asm__ volatile("invlpg (%0)" :: "r" (virt) : "memory");
}

virt_addr_t* vmm_create_new_pml4() {
    phys_addr_t pml4_phys = pmm_alloc(1);
    if (pml4_phys == 0) {
        return NULL;
    }

    virt_addr_t* new_pml4 = (virt_addr_t*)phys_to_virt(pml4_phys);
    memset(new_pml4, 0, PAGE_SIZE / 2); 

    for (uint64_t i = 256; i < 512; i++) {
        new_pml4[i] = kernel_pml4[i];
    }

    return new_pml4;
}

phys_addr_t vmm_get_phys(virt_addr_t* virt_pml4) {
    return (phys_addr_t)virt_pml4 - (phys_addr_t)phys_to_virt(0);
}

uint64_t convert_x86_64_vm_flags(size_t flags) {
    uint64_t value = PT_FLAG_PRESENT;
    if (flags & VM_FLAG_WRITE)
        value |= PT_FLAG_WRITE;
    if (flags & VM_FLAG_USER)
        value |= PT_FLAG_USER;
    if ((flags & VM_FLAG_EXEC) == 0)
        value |= PT_FLAG_NX;
    return value;
}

void vmm_destroy_user_address_space(virt_addr_t* pml4) {
    if (pml4 == NULL) {
        return;
    }

    for (size_t pml4_i = 0; pml4_i < 256; ++pml4_i) {
        if ((pml4[pml4_i] & PT_FLAG_PRESENT) == 0) {
            continue;
        }

        virt_addr_t* pdpr = (virt_addr_t*)phys_to_virt(pte_phys_addr(pml4[pml4_i]));

        for (size_t pdpr_i = 0; pdpr_i < 512; ++pdpr_i) {
            if ((pdpr[pdpr_i] & PT_FLAG_PRESENT) == 0) {
                continue;
            }

            virt_addr_t* pd = (virt_addr_t*)phys_to_virt(pte_phys_addr(pdpr[pdpr_i]));

            for (size_t pd_i = 0; pd_i < 512; ++pd_i) {
                if ((pd[pd_i] & PT_FLAG_PRESENT) == 0) {
                    continue;
                }

                virt_addr_t* pt = (virt_addr_t*)phys_to_virt(pte_phys_addr(pd[pd_i]));

                for (size_t pt_i = 0; pt_i < 512; ++pt_i) {
                    if ((pt[pt_i] & PT_FLAG_PRESENT) == 0) {
                        continue;
                    }

                    phys_addr_t page = pte_phys_addr(pt[pt_i]);
                    if (page != 0) {
                        pmm_free(page, 1);
                    }
                }

                pmm_free(pte_phys_addr(pd[pd_i]), 1);
            }

            pmm_free(pte_phys_addr(pdpr[pdpr_i]), 1);
        }

        pmm_free(pte_phys_addr(pml4[pml4_i]), 1);
    }

    pmm_free(vmm_get_phys(pml4), 1);
}

#define CR4_SMEP (1ULL << 20)

int vmm_enable_cpu_protections(void) {
    uint32_t eax, ebx, ecx, edx;

    asm volatile("cpuid" : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx) : "a"(0), "c"(0));
    if (eax < 7) {
        return 0;
    }

    asm volatile("cpuid" : "=a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx) : "a"(7), "c"(0));
    if ((ebx & (1U << 7)) == 0) {
        return 0;
    }

    /* SMEP: the kernel faults if it ever executes a user page. */
    uint64_t cr4;
    asm volatile("mov %%cr4, %0" : "=r"(cr4));
    cr4 |= CR4_SMEP;
    asm volatile("mov %0, %%cr4" :: "r"(cr4) : "memory");
    return 1;
}
