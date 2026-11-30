#include <elf/elf_loader.h>
#include <memory/pmm.h>
#include <memory/vmm.h>
#include <utility/align.h>
#include <utility/kstring.h>

#define EI_NIDENT 16
#define ELFCLASS64 2
#define ELFDATA2LSB 1
#define EV_CURRENT 1
#define ET_EXEC 2
#define ET_DYN 3
#define EM_X86_64 62
#define PT_LOAD 1

#define PF_X 0x1
#define PF_W 0x2
#define PF_R 0x4

typedef struct {
    uint8_t e_ident[EI_NIDENT];
    uint16_t e_type;
    uint16_t e_machine;
    uint32_t e_version;
    uint64_t e_entry;
    uint64_t e_phoff;
    uint64_t e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize;
    uint16_t e_phentsize;
    uint16_t e_phnum;
    uint16_t e_shentsize;
    uint16_t e_shnum;
    uint16_t e_shstrndx;
} __attribute__((packed)) elf64_header_t;

typedef struct {
    uint32_t p_type;
    uint32_t p_flags;
    uint64_t p_offset;
    uint64_t p_vaddr;
    uint64_t p_paddr;
    uint64_t p_filesz;
    uint64_t p_memsz;
    uint64_t p_align;
} __attribute__((packed)) elf64_program_header_t;

static int validate_elf64_header(const elf64_header_t* hdr, size_t image_size) {
    if (hdr == NULL || image_size < sizeof(elf64_header_t)) {
        return 0;
    }

    if (hdr->e_ident[0] != 0x7F || hdr->e_ident[1] != 'E' || hdr->e_ident[2] != 'L' || hdr->e_ident[3] != 'F') {
        return 0;
    }

    if (hdr->e_ident[4] != ELFCLASS64 || hdr->e_ident[5] != ELFDATA2LSB || hdr->e_ident[6] != EV_CURRENT) {
        return 0;
    }

    if (hdr->e_machine != EM_X86_64 || (hdr->e_type != ET_EXEC && hdr->e_type != ET_DYN)) {
        return 0;
    }

    if (hdr->e_phoff >= image_size) {
        return 0;
    }

    if (hdr->e_phentsize != sizeof(elf64_program_header_t)) {
        return 0;
    }

    uint64_t ph_table_end = hdr->e_phoff + ((uint64_t)hdr->e_phnum * (uint64_t)hdr->e_phentsize);
    if (ph_table_end > image_size) {
        return 0;
    }

    return 1;
}

static uint64_t elf_pflags_to_pt_flags(uint32_t p_flags) {
    uint64_t flags = PT_FLAG_USER;

    if (p_flags & PF_W) {
        flags |= PT_FLAG_WRITE;
    }

    if ((p_flags & PF_X) == 0) {
        flags |= PT_FLAG_NX;
    }

    return flags;
}

/*
 * Maps one page of a segment, or merges permissions if an earlier segment
 * already mapped it (segments may share a boundary page). Returns the
 * kernel (HHDM) address of the page's frame, or NULL on failure.
 */
static uint8_t* elf_map_segment_page(process_t* process, virt_addr_t page, uint64_t pt_flags) {
    phys_addr_t* pml4 = (phys_addr_t*)process->pml4;
    uint64_t* pte = vmm_get_pte(pml4, page);

    if (pte != NULL && (*pte & PT_FLAG_PRESENT)) {
        uint64_t entry = *pte;
        entry |= (pt_flags & PT_FLAG_WRITE);
        if ((pt_flags & PT_FLAG_NX) == 0) {
            entry &= ~PT_FLAG_NX;
        }
        *pte = entry;
        return (uint8_t*)phys_to_virt(entry & PTE_ADDR_MASK);
    }

    phys_addr_t phys = pmm_alloc(1);
    if (phys == 0) {
        return NULL;
    }

    uint8_t* frame = (uint8_t*)phys_to_virt(phys);
    memset(frame, 0, PAGE_SIZE);

    if (vmm_map_page(pml4, page, phys, pt_flags) != 0) {
        pmm_free(phys, 1);
        return NULL;
    }

    return frame;
}

int elf64_load_process_image(process_t* process, const void* image, size_t image_size, uint64_t* out_entry_point) {
    if (process == NULL || process->pml4 == NULL || image == NULL || out_entry_point == NULL) {
        return -1;
    }

    const elf64_header_t* hdr = (const elf64_header_t*)image;
    if (!validate_elf64_header(hdr, image_size)) {
        return -1;
    }

    if (hdr->e_entry < USER_IMAGE_MIN || hdr->e_entry >= USER_IMAGE_LIMIT) {
        return -1;
    }

    const uint8_t* image_bytes = (const uint8_t*)image;
    const elf64_program_header_t* program_headers = (const elf64_program_header_t*)(image_bytes + hdr->e_phoff);

    for (uint16_t i = 0; i < hdr->e_phnum; i++) {
        const elf64_program_header_t* phdr = &program_headers[i];

        if (phdr->p_type != PT_LOAD || phdr->p_memsz == 0) {
            continue;
        }

        /* File data must lie inside the image and fit inside the segment. */
        if (phdr->p_filesz > phdr->p_memsz ||
            phdr->p_offset > image_size ||
            phdr->p_filesz > image_size - phdr->p_offset) {
            return -1;
        }

        /* The whole segment must be in the user image region. */
        if (phdr->p_vaddr < USER_IMAGE_MIN ||
            phdr->p_vaddr >= USER_IMAGE_LIMIT ||
            phdr->p_memsz > USER_IMAGE_LIMIT - phdr->p_vaddr) {
            return -1;
        }

        virt_addr_t seg_start = (virt_addr_t)ALIGN_DOWN(phdr->p_vaddr, PAGE_SIZE);
        virt_addr_t seg_end = (virt_addr_t)ALIGN_UP(phdr->p_vaddr + phdr->p_memsz, PAGE_SIZE);
        uint64_t pt_flags = elf_pflags_to_pt_flags(phdr->p_flags);

        uint64_t file_start = phdr->p_vaddr;
        uint64_t file_end = phdr->p_vaddr + phdr->p_filesz;

        for (virt_addr_t page = seg_start; page < seg_end; page += PAGE_SIZE) {
            uint8_t* frame = elf_map_segment_page(process, page, pt_flags);
            if (frame == NULL) {
                return -1;
            }

            /* Copy the part of the file data that falls in this page. */
            uint64_t copy_start = (page > file_start) ? page : file_start;
            uint64_t copy_end = (page + PAGE_SIZE < file_end) ? page + PAGE_SIZE : file_end;
            if (copy_start < copy_end) {
                memcpy(frame + (copy_start - page),
                       image_bytes + phdr->p_offset + (copy_start - file_start),
                       copy_end - copy_start);
            }
        }
    }

    *out_entry_point = hdr->e_entry;
    return 0;
}
