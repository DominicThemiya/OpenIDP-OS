#include <syscall/syscall.h>
#include <drivers/com1.h>
#include <drivers/framebuffer.h>
#include <drivers/keyboard.h>
#include <drivers/mouse.h>
#include <multitasking/scheduler.h>
#include <multitasking/smp.h>
#include <memory/shm.h>
#include <memory/pmm.h>
#include <memory/kheap.h>
#include <memory/usercopy.h>
#include <utility/kstring.h>
#include <fs/vfs.h>

#define ERR_SUCCESS 0
#define ERR_FAIL -1

#define SYSCALL_PATH_MAX   256
#define SYSCALL_PRINT_MAX  512
#define SYSCALL_IO_MAX     (1024 * 1024)  /* larger reads/writes return short counts */
#define SYSCALL_ARGV_MAX   16
#define SYSCALL_ARG_LEN    64
#define SYSCALL_PROC_LIST_MAX 256

/*
 * Every pointer argument below comes from user space. It is never
 * dereferenced directly: it goes through copy_from_user / copy_to_user /
 * copy_string_from_user, or is checked with user_range_ok before a driver
 * writes into it.
 */

static process_t* current_process(void) {
    thread_t* t = scheduler_current_thread();
    return (t != NULL) ? t->parent : NULL;
}

static int alloc_fd(process_t* proc, vfs_file_t* file) {
    for (int i = 3; i < PROCESS_MAX_FDS; i++) {
        if (proc->fd_table[i] == NULL) {
            proc->fd_table[i] = file;
            return i;
        }
    }
    return -1; // Process FD table is full
}

static vfs_file_t* get_fd(process_t* proc, int64_t fd) {
    if (proc == NULL || fd < 0 || fd >= PROCESS_MAX_FDS) return NULL;
    return proc->fd_table[fd];
}

static int copy_user_argv(const char* const* user_argv, char kernel_argv[SYSCALL_ARGV_MAX][SYSCALL_ARG_LEN], int* out_argc) {
    *out_argc = 0;
    if (user_argv == NULL) {
        return 0;
    }

    for (int i = 0; i < SYSCALL_ARGV_MAX; i++) {
        const char* arg = NULL;
        if (copy_from_user(&arg, &user_argv[i], sizeof(arg)) != 0) {
            return -1;
        }
        if (arg == NULL) {
            break;
        }

        /* Over-long arguments are truncated, as before; bad pointers fail. */
        if (copy_string_from_user(kernel_argv[i], SYSCALL_ARG_LEN, arg) == -1) {
            return -1;
        }
        (*out_argc)++;
    }
    return 0;
}

cpu_status_t* syscall_dispatch(cpu_status_t* context) {
    uint64_t syscall_num = context->rax;

    switch (syscall_num) {
        case SYS_YIELD:  {
            context->rax = ERR_SUCCESS;
            return schedule(context);
        }

        case SYS_PRINT: {
            char msg[SYSCALL_PRINT_MAX];
            /* Over-long messages are printed truncated. */
            if (copy_string_from_user(msg, sizeof(msg), (const char*)context->rdi) == -1) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }
            serial_printf("[USER] %s\n", msg);
            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_EXIT: {
            uint64_t exit_code = context->rdi;
            size_t current_pid = scheduler_current_pid();
            if (current_pid != 0) {
                scheduler_kill_process_tree(current_pid, (int)exit_code);
            }
            
            return schedule(context);
        }

        case SYS_SHM_CREATE: {
            uint64_t size_bytes = context->rdi;
            uint64_t handle = 0;
            context->rax = (shm_create((size_t)size_bytes, &handle) == ERR_SUCCESS) ? handle : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_SHM_MAP: {
            /*
             * Any process may map a segment by handle: this is how the window
             * manager hands window buffers to its clients.
             */
            process_t* proc = current_process();
            uint64_t mapped_address = 0;

            if (proc == NULL || shm_map(proc, context->rdi, &mapped_address) != ERR_SUCCESS) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = mapped_address;
            break;
        }

        case SYS_SHM_UNMAP: {
            process_t* proc = current_process();
            if (proc == NULL) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = (uint64_t)shm_unmap(proc, context->rdi);
            break;
        }

        case SYS_SHM_DESTROY: {
            /* shm_destroy only lets the creating process destroy a segment. */
            context->rax = (uint64_t)shm_destroy(context->rdi);
            break;
        }

        case SYS_FRAMEBUFFER_GET_INFO: {
            framebuffer_user_info_t info;
            if (framebuffer_get_user_info(&info) != 0 ||
                copy_to_user((void*)context->rdi, &info, sizeof(info)) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }
            context->rax = ERR_SUCCESS;
            break;
        }
        
        case SYS_KEYBOARD_POLL: {
            context->rax = keyboard_poll() ? 1 : 0;
            break;
        }

        case SYS_KEYBOARD_READ: {
            void* out_event = (void*)context->rdi;
            /* Check the buffer before consuming an event so none is lost. */
            if (!user_range_ok(out_event, sizeof(key_event_t), 1) || !keyboard_poll()) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            key_event_t event = keyboard_read();
            context->rax = (copy_to_user(out_event, &event, sizeof(event)) == 0) ? ERR_SUCCESS : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_MOUSE_POLL: {
            context->rax = mouse_poll() ? 1 : 0;
            break;
        }

        case SYS_MOUSE_READ: {
            void* out_event = (void*)context->rdi;
            if (!user_range_ok(out_event, sizeof(syscall_mouse_event_t), 1) || !mouse_poll()) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            mouse_event_t event = mouse_read();
            syscall_mouse_event_t out;
            memset(&out, 0, sizeof(out));
            out.delta_x = event.delta_x;
            out.delta_y = event.delta_y;
            out.buttons = event.buttons;
            context->rax = (copy_to_user(out_event, &out, sizeof(out)) == 0) ? ERR_SUCCESS : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_GETPID: {
            context->rax = scheduler_current_pid();
            break;
        }

        case SYS_SPAWN: {
            char path[SYSCALL_PATH_MAX];
            char kernel_argv[SYSCALL_ARGV_MAX][SYSCALL_ARG_LEN];
            int argc = 0;
            size_t child_pid = 0;

            if (copy_string_from_user(path, sizeof(path), (const char*)context->rdi) != 0 ||
                copy_user_argv((const char* const*)context->rsi, kernel_argv, &argc) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            int st = scheduler_spawn_process(path, argc, kernel_argv, scheduler_current_pid(), &child_pid);
            context->rax = (st == ERR_SUCCESS) ? child_pid : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_WAIT: {
            void* user_exit = (void*)context->rsi;
            int exit_code = 0;

            if (!user_range_ok(user_exit, sizeof(int), 1)) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            int st = scheduler_wait_process(scheduler_current_pid(), context->rdi, &exit_code);
            if (st == 0 && copy_to_user(user_exit, &exit_code, sizeof(exit_code)) != 0) {
                st = ERR_FAIL;
            }
            context->rax = (uint64_t)(int64_t)st;
            break;
        }

        case SYS_KILL: {
            /* Only the caller itself or its descendants can be killed. */
            context->rax = (uint64_t)(int64_t)scheduler_kill_process_tree_from(scheduler_current_pid(), context->rdi, 137);
            break;
        }

        case SYS_FS_OPEN: {
            char path[SYSCALL_PATH_MAX];
            uint32_t flags = (uint32_t)context->rsi;
            vfs_file_t* file = NULL;
            process_t* proc = current_process();

            if (proc == NULL ||
                copy_string_from_user(path, sizeof(path), (const char*)context->rdi) != 0 ||
                vfs_open(path, flags, &file) != VFS_OK || file == NULL) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            int fd = alloc_fd(proc, file);
            if (fd < 0) {
                vfs_close(file);
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = (uint64_t)fd;
            break;
        }

        case SYS_FS_READ: {
            vfs_file_t* file = get_fd(current_process(), (int64_t)context->rdi);
            void* buffer = (void*)context->rsi;
            size_t bytes = (size_t)context->rdx;
            void* user_out_read = (void*)(uintptr_t)context->r10;
            size_t rd = 0;

            if (bytes > SYSCALL_IO_MAX) {
                bytes = SYSCALL_IO_MAX;
            }

            if (file == NULL || buffer == NULL ||
                !user_range_ok(buffer, bytes, 1) ||
                !user_range_ok(user_out_read, sizeof(size_t), 1) || user_out_read == NULL) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            if (vfs_read(file, buffer, bytes, &rd) != VFS_OK ||
                copy_to_user(user_out_read, &rd, sizeof(rd)) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_FS_READDIR: {
            vfs_file_t* file = get_fd(current_process(), (int64_t)context->rdi);
            void* user_entry = (void*)(uintptr_t)context->rsi;
            idp_dirent_t entry;
            memset(&entry, 0, sizeof(entry));

            if (file == NULL || !user_range_ok(user_entry, sizeof(entry), 1) || user_entry == NULL ||
                vfs_readdir(file, &entry) != VFS_OK ||
                copy_to_user(user_entry, &entry, sizeof(entry)) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_FS_CLOSE: {
            process_t* proc = current_process();
            int64_t fd = (int64_t)context->rdi;
            vfs_file_t* file = get_fd(proc, fd);
            
            if (file == NULL) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            proc->fd_table[fd] = NULL;
            context->rax = (vfs_close(file) == VFS_OK) ? ERR_SUCCESS : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_PIPE: {
            void* user_r = (void*)context->rdi;
            void* user_w = (void*)context->rsi;
            vfs_file_t *r_file = NULL, *w_file = NULL;
            process_t* proc = current_process();

            /* Check both output pointers before creating anything. */
            if (proc == NULL || user_r == NULL || user_w == NULL ||
                !user_range_ok(user_r, sizeof(uint64_t), 1) ||
                !user_range_ok(user_w, sizeof(uint64_t), 1)) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            if (vfs_create_pipe(&r_file, &w_file) != VFS_OK) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            int fd_r = alloc_fd(proc, r_file);
            int fd_w = (fd_r >= 0) ? alloc_fd(proc, w_file) : -1;

            uint64_t out_r = (uint64_t)fd_r;
            uint64_t out_w = (uint64_t)fd_w;
            if (fd_r < 0 || fd_w < 0 ||
                copy_to_user(user_r, &out_r, sizeof(out_r)) != 0 ||
                copy_to_user(user_w, &out_w, sizeof(out_w)) != 0) {
                if (fd_r >= 0) proc->fd_table[fd_r] = NULL;
                if (fd_w >= 0) proc->fd_table[fd_w] = NULL;
                vfs_close(r_file);
                vfs_close(w_file);
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_FS_WRITE: {
            vfs_file_t* file = get_fd(current_process(), (int64_t)context->rdi);
            const void* buffer = (const void*)context->rsi;
            size_t bytes = (size_t)context->rdx;
            void* user_out_written = (void*)(uintptr_t)context->r10;
            size_t wr = 0;

            if (bytes > SYSCALL_IO_MAX) {
                bytes = SYSCALL_IO_MAX;
            }

            if (file == NULL || buffer == NULL || user_out_written == NULL ||
                !user_range_ok(buffer, bytes, 0) ||
                !user_range_ok(user_out_written, sizeof(size_t), 1)) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            if (vfs_write(file, buffer, bytes, &wr) != VFS_OK ||
                copy_to_user(user_out_written, &wr, sizeof(wr)) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_SYSINFO: {
            extern volatile uint64_t system_uptime_ms;

            sysinfo_t info;
            memset(&info, 0, sizeof(info));
            info.uptime_ms = system_uptime_ms;
            info.total_ram = pmm_get_total_pages() * PAGE_SIZE;
            info.free_ram = (pmm_get_total_pages() - pmm_get_used_pages()) * PAGE_SIZE;
            info.procs = (uint32_t)scheduler_get_process_count();
            info.cpus = (uint32_t)smp_get_cpu_count();

            context->rax = (copy_to_user((void*)context->rdi, &info, sizeof(info)) == 0) ? ERR_SUCCESS : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_PROC_LIST: {
            void* user_entries = (void*)context->rdi;
            size_t capacity = (size_t)context->rsi;
            void* user_count = (void*)(uintptr_t)context->rdx;

            if (user_entries == NULL) {
                capacity = 0;
            }
            if (capacity > SYSCALL_PROC_LIST_MAX) {
                capacity = SYSCALL_PROC_LIST_MAX;
            }

            size_t bytes = capacity * sizeof(process_snapshot_entry_t);
            if (user_count == NULL ||
                !user_range_ok(user_count, sizeof(uint64_t), 1) ||
                !user_range_ok(user_entries, bytes, 1)) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            process_snapshot_entry_t* snapshot = NULL;
            if (capacity > 0) {
                snapshot = kmalloc(bytes);
                if (snapshot == NULL) {
                    context->rax = (uint64_t)ERR_FAIL;
                    break;
                }
            }

            uint64_t total_count = (uint64_t)scheduler_copy_process_snapshot(snapshot, capacity);
            size_t copied = (total_count < capacity) ? (size_t)total_count : capacity;

            int ok = copy_to_user(user_count, &total_count, sizeof(total_count)) == 0 &&
                     (copied == 0 || copy_to_user(user_entries, snapshot, copied * sizeof(*snapshot)) == 0);
            if (snapshot != NULL) {
                kfree(snapshot);
            }

            context->rax = ok ? ERR_SUCCESS : (uint64_t)ERR_FAIL;
            break;
        }

        case SYS_DUP2: {
            process_t* proc = current_process();
            int64_t oldfd = (int64_t)context->rdi;
            int64_t newfd = (int64_t)context->rsi;
            vfs_file_t* file = get_fd(proc, oldfd);

            if (file == NULL || newfd < 0 || newfd >= PROCESS_MAX_FDS) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            if (oldfd == newfd) {
                context->rax = ERR_SUCCESS;
                break;
            }

            /* Take the new reference before dropping the old one. */
            vfs_file_inc_ref(file);
            vfs_file_t* previous = proc->fd_table[newfd];
            proc->fd_table[newfd] = file;
            if (previous != NULL) {
                vfs_close(previous);
            }

            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_GETCWD: {
            process_t* proc = current_process();
            void* user_buf = (void*)context->rdi;
            size_t size = (size_t)context->rsi;

            if (proc == NULL) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            if (proc->cwd[0] == '\0') {
                proc->cwd[0] = '/';
                proc->cwd[1] = '\0';
            }

            size_t needed = strlen(proc->cwd) + 1;
            if (needed > size || copy_to_user(user_buf, proc->cwd, needed) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            context->rax = ERR_SUCCESS;
            break;
        }

        case SYS_CHDIR: {
            process_t* proc = current_process();
            char path[SYSCALL_PATH_MAX];

            if (proc == NULL || copy_string_from_user(path, sizeof(path), (const char*)context->rdi) != 0) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }

            vfs_file_t* test_dir = NULL;
            if (vfs_open(path, IDP_O_DIRECTORY | IDP_O_RDONLY, &test_dir) != VFS_OK) {
                context->rax = (uint64_t)ERR_FAIL;
                break;
            }
            vfs_close(test_dir);

            /* path fits: SYSCALL_PATH_MAX == sizeof(proc->cwd) */
            strncpy(proc->cwd, path, sizeof(proc->cwd) - 1);
            proc->cwd[sizeof(proc->cwd) - 1] = '\0';

            context->rax = ERR_SUCCESS;
            break;
        }

        default:
            serial_printf("[SYSCALL] Unknown syscall number: %u\n", (uint32_t)syscall_num);
            context->rax = (uint64_t)ERR_FAIL; 
            break;
    }

    return context;
}
