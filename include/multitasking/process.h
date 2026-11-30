/* date = February 23rd 2026 4:49 pm */

#ifndef PROCESS_H
#define PROCESS_H

#include <stdint.h>
#include <utility/cpu_state.h>
#include <utility/hhdm.h>

#define PROC_NAME_LEN 64
#define PROCESS_MAX_FDS 64

/* User address-space layout. */
#define USER_IMAGE_MIN   0x0000000000001000ULL  /* never map the null page */
#define USER_IMAGE_LIMIT 0x0000600000000000ULL  /* ELF segments end below this */
#define USER_SHM_BASE    0x0000600000000000ULL  /* shared memory mapped from here */

typedef enum {
    THREAD_READY,
    THREAD_RUNNING,
    THREAD_DEAD
} thread_status_t;

struct thread_t;
struct shm_mapping_t;
struct vfs_file;

typedef struct process_t {
    size_t pid;
    size_t parent_pid;
    char name[PROC_NAME_LEN];
    int exited;
    int exit_code;
    int waited;              /* parent has collected exit_code */
    int resources_released;  /* memory and fds freed by the reaper */
    virt_addr_t* pml4;
    struct thread_t* threads;
    struct shm_mapping_t* shm_mappings;
    virt_addr_t shm_next_base;
    struct process_t* parent;
    struct process_t* first_child;
    struct process_t* next_sibling;
    struct process_t* next;
    struct vfs_file* fd_table[PROCESS_MAX_FDS];
    char cwd[256];
} process_t;

typedef struct process_user_info_t {
    uint64_t pid;
    uint64_t parent_pid;
    uint32_t exited;
    uint32_t thread_count;
    uint32_t running_thread_count;
    uint32_t running_tid_count;
    uint64_t cpu_mask;
    uint64_t running_tids[8];
    uint64_t running_cpus[8];
    char name[64];
} process_user_info_t;

typedef struct thread_t {
    size_t tid;
    thread_status_t status;
    cpu_status_t* context;
    void* stack_base;
    void (*entry)(void*);
    void* entry_arg;
    uint8_t* simd_state_alloc;
    uint8_t* simd_state;
    uint8_t simd_state_valid;
    uint32_t quantum_ticks;
    int32_t last_cpu_slot;
    uint8_t is_user_thread;
    process_t* parent;
    struct thread_t* next;
    struct thread_t* sibling;
} thread_t;

#endif
