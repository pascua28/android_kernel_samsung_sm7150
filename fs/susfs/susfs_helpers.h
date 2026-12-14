/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SUSFS_HELPERS_H
#define __SUSFS_HELPERS_H

#include <linux/types.h>
#include <linux/string.h>
#include <linux/err.h>
#include <linux/mm.h>
#include <linux/version.h>	/* LINUX_VERSION_CODE for the pre-5.10 shims below */
#include <asm/ptrace.h>
#include <linux/ratelimit.h>

/* ---- pre-5.10 portability shims (legacy branch; see LEGACY_PORTING.md) ----
 *
 * This branch exists so that somebody with a pre-5.10 non-GKI kernel (4.14/4.19/5.4) can
 * port this module themselves.  Nothing below 5.10 is built or tested here - there is no
 * DDK image and no device for it, and no binary is provided - so the shims are kept to
 * what can be named from the upstream sources at the release that changed it, and the
 * rest of what such a port needs is the porter's own verification problem, listed area by
 * area in LEGACY_PORTING.md.
 *
 * Everything here sits inside one explicit < 5.10 gate, so on every kernel this module is
 * built and tested against (5.10 and up) the token stream is unchanged: the macros do not
 * exist there and every gate below is false.
 */
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 10, 0)
/* struct proc_ops does not exist before 5.6: proc_create() takes a file_operations
 * (v5.5 include/linux/proc_fs.h:49) and proc_ops appears in v5.6 (:15) with the changed
 * prototype (:64).  Only the fields this module uses are mapped. */
# if LINUX_VERSION_CODE < KERNEL_VERSION(5, 6, 0)
#  define proc_ops	file_operations
#  define proc_read	read
#  define proc_write	write
#  define proc_open	open
#  define proc_release	release
#  define proc_lseek	llseek
# endif
/* The nofault accessors are probe_kernel_read()/probe_kernel_write() before 5.8
 * (include/linux/uaccess.h, same call shape; this module only ever calls them directly). */
# if LINUX_VERSION_CODE < KERNEL_VERSION(5, 8, 0)
#  define copy_from_kernel_nofault(dst, src, size)	probe_kernel_read(dst, src, size)
#  define copy_to_kernel_nofault(dst, src, size)	probe_kernel_write(dst, src, size)

static inline unsigned long regs_get_kernel_argument(
        struct pt_regs *regs, unsigned int n)
{
    return regs->regs[n];
}
# endif
/* Symbol namespaces (and with them MODULE_IMPORT_NS) arrived in 5.4
 * (v5.4 include/linux/module.h:276); before that the import cannot exist. */
# if LINUX_VERSION_CODE < KERNEL_VERSION(5, 4, 0)
#  define MODULE_IMPORT_NS(ns)
# endif
/* __nocfi comes with CFI_CLANG, which is an ACK 5.10 addition (its
 * include/linux/compiler_types.h:240 is the definition this module relies on; upstream at
 * that tag has none).  Without CFI there is nothing to disable, so defining it away is
 * correct - but it also means the prototype rules that exist FOR CFI (see sus_path.c's
 * static_asserts) stop being enforced at runtime, which LEGACY_PORTING.md states. */
# ifndef __nocfi
#  define __nocfi
# endif
#endif /* < 5.10 */

/* regs_set_return_value() is per-arch and only appeared in 5.5; arm64 4.19 has no such
 * helper (arch/arm64/include/asm/syscall.h defines only syscall_get/set_return_value).
 * Used by sus_map / sus_path / susfs_hide_syms, all of which include this header. */
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 5, 0) && defined(CONFIG_ARM64)
static inline void regs_set_return_value(struct pt_regs *regs, unsigned long val)
{
	regs->regs[0] = val;
}
#endif

/* task_work_add() took a bool ("notify") before the TWA_* enum; the enum value TWA_RESUME
 * (1) equals the old notify=true. Used by susfs_supercall.c. */
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 7, 0) && !defined(TWA_RESUME)
#define TWA_RESUME true
#endif

/* regs_get_kernel_argument() is 5.5+; on arm64 the syscall arguments are simply the
 * first registers. Used by sus_path.c and susfs_hide_syms.c. */
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 5, 0) && !defined(regs_get_kernel_argument)
#define regs_get_kernel_argument(regs, n)	((regs)->regs[n])
#endif

/* A kernel pointer taken out of a kprobe register, checked before dereference: single_open()'s fake inode is (void *)1
 * and a kretprobe hands that sentinel over as "the argument" - the sus_map vma probe panicked on exactly that (fault
 * address 0xa1) until this test existed.  Every kernel object lives above the first page, so "< PAGE_SIZE" covers a
 * sentinel and a garbage register too, and IS_ERR() covers error pointers; user pointers must NOT go through it. */
static inline bool susfs_ptr_plausible(const void *p)
{
	return (unsigned long)p >= PAGE_SIZE && !IS_ERR(p);
}

/* Bind a fixed-size ABI pathname field to a C string safely: char[N] pathname fields a caller need not NUL-terminate, and
 * strlen()/strcmp()/kern_path() on one walks off the end of the struct, which lives on OUR kernel stack.  Every consumer of
 * an ABI pathname goes through this first. */
static inline bool susfs_abi_path_ok(const char *field, size_t size)
{
	return strnlen(field, size) < size;
}

#endif /* __SUSFS_HELPERS_H */
