/* date = February 15th 2026 10:15 pm */

#ifndef VMM_H
#define VMM_H

#include <stdint.h>
#include <stddef.h>
#include <utility/hhdm.h>

#define BITS_9_MASK   0x1FF
#define PTE_ADDR_MASK 0x000FFFFFFFFFF000ULL
#define CR3_ADDR_MASK 0x000FFFFFFFFFF000ULL

void vmm_init();
/* Returns 0 on success, -1 if a page-table page could not be allocated. */
int vmm_map_page(phys_addr_t* pml4, virt_addr_t virt, phys_addr_t phys, uint64_t flags);
/* Pointer to the 4 KiB leaf PTE for virt, or NULL if any level is not present. */
uint64_t* vmm_get_pte(phys_addr_t* pml4, virt_addr_t virt);
/* 1 if virt is a lower-half page mapped present+user (+write if requested). */
int vmm_user_page_accessible(phys_addr_t* pml4, virt_addr_t virt, int write);
void vmm_unmap_page(phys_addr_t* pml4, virt_addr_t virt);
virt_addr_t* vmm_create_new_pml4();
phys_addr_t vmm_get_phys(virt_addr_t* virt_pml4);
void vmm_destroy_user_address_space(virt_addr_t* pml4);
/* Enables SMEP on the calling CPU if supported. Returns 1 if enabled. */
int vmm_enable_cpu_protections(void);

static inline phys_addr_t read_cr3() {
    phys_addr_t cr3;
    __asm__ volatile("mov %%cr3, %0" : "=r" (cr3));
    return cr3;
}

static inline void write_cr3(phys_addr_t val) {
    __asm__ volatile("mov %0, %%cr3" :: "r" (val) : "memory");
}

#define PT_FLAG_PRESENT (1ULL << 0)
#define PT_FLAG_WRITE   (1ULL << 1)
#define PT_FLAG_USER    (1ULL << 2)
#define PT_FLAG_PWT     (1ULL << 3)
#define PT_FLAG_PCD     (1ULL << 4)
#define PT_FLAG_HUGE    (1ULL << 7)
#define PT_FLAG_NX      (1ULL << 63)

#define VM_FLAG_NONE   0
#define VM_FLAG_WRITE (1 << 0)
#define VM_FLAG_EXEC  (1 << 1)
#define VM_FLAG_USER  (1 << 2)

typedef struct vm_object {
    uintptr_t base;
    size_t length;
    size_t flags;
    struct vm_object* next;
} vm_object_t;

#endif //VMM_H
