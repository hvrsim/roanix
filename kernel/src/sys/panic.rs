//!
//! # Kernel Panic Handling
//!
//! Stops the machine, reports why, and unwinds the failing stack.
//!
//! The first CPU to claim panic ownership asks its peers to stop through the
//! architecture IPI path and waits a bounded time. Report lines go directly
//! through [`klog::emergency`] so a stopped CPU can still own a console lock.

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicUsize, Ordering};

use limine::request::ExecutableFileRequest;
use xmas_elf::{ElfFile, sections::*, symbol_table::*};

use crate::{
    arch,
    sys::{klog, smp},
};

#[used]
#[doc(hidden)]
#[unsafe(link_section = ".requests")]
static KERNEL_FILE: ExecutableFileRequest = ExecutableFileRequest::new();

const NO_PANIC_OWNER: usize = usize::MAX;
static PANIC_OWNER: AtomicUsize = AtomicUsize::new(NO_PANIC_OWNER);
static PANIC_STOPPED_CPUS: AtomicUsize = AtomicUsize::new(0);
const BACKTRACE_STACK_WINDOW: usize = 256 * 1024;
const PANIC_SHOOTDOWN_SPINS: usize = 1_000_000;

/// Writes one panic line straight to the console sinks.
///
/// This deliberately skips the log filters and the record ring's normal entry
/// point: by the time a panic reports itself the machine may be holding the
/// very locks a regular log call would need.
macro_rules! plog {
    ($($arg:tt)*) => {
        klog::emergency(format_args!($($arg)*))
    };
}

/// Walks up to 32 frames, using the architecture's saved frame layout.
fn perform_bt(symtab: Option<&[Entry64]>, kfile: Option<&ElfFile>) {
    let mut fp: usize;
    let sp: usize;
    const WORD: usize = size_of::<usize>();

    // SAFETY: these instructions only snapshot the current frame and stack
    // pointers into declared output registers.
    unsafe {
        #[cfg(target_arch = "x86_64")]
        core::arch::asm!("mov {}, rbp", "mov {}, rsp", out(reg) fp, out(reg) sp);
        #[cfg(target_arch = "riscv64")]
        core::arch::asm!("mv {}, fp", "mv {}, sp", out(reg) fp, out(reg) sp);
    }

    if !frame_ptr_in_bounds(fp, sp) {
        return;
    }

    plog!("BACKTRACE:");
    for depth in 0..32 {
        #[cfg(target_arch = "x86_64")]
        let slots = (fp.checked_add(WORD), Some(fp));
        #[cfg(target_arch = "riscv64")]
        let slots = (fp.checked_sub(WORD), fp.checked_sub(2 * WORD));
        let (Some(ip_slot), Some(fp_slot)) = slots else {
            break;
        };
        if !frame_ptr_in_bounds(ip_slot, sp) || !frame_ptr_in_bounds(fp_slot, sp) {
            break;
        }

        // SAFETY: both slots are aligned and inside the current stack window.
        let (rip, next_fp) = unsafe { (*(ip_slot as *const usize), *(fp_slot as *const usize)) };
        if rip == 0 {
            break;
        }

        let name = if let (Some(symtab), Some(kfile)) = (symtab, kfile) {
            symtab
                .iter()
                .find(|data| {
                    let value = data.value() as usize;
                    let size = data.size() as usize;
                    rip >= value && rip < value.saturating_add(size)
                })
                .and_then(|data| data.get_name(kfile).ok())
                .map(|raw| rustc_demangle::demangle(raw))
        } else {
            None
        };

        if let Some(name) = name {
            plog!("{:>2}: 0x{:016x} - {:#}", depth, rip, name);
        } else {
            plog!("{depth:>2}: 0x{rip:016x} - <unknown>");
        }

        if next_fp <= fp || !frame_ptr_in_bounds(next_fp, sp) {
            break;
        }
        fp = next_fp;
    }
}

/// Checks whether an aligned frame slot can be read within the stack bounds.
#[inline(always)]
fn frame_ptr_in_bounds(ptr: usize, stack_ptr: usize) -> bool {
    if ptr == 0 || !ptr.is_multiple_of(core::mem::align_of::<usize>()) || ptr < stack_ptr {
        return false;
    }

    // Prefer the running thread's real stack extent so a corrupt frame chain
    // can never dereference unmapped memory and fault while reporting the
    // original panic.
    //
    // The bounds come from the core-local `kernel_stack` value the scheduler
    // publishes in `activate_current`. Reading it takes no lock, which matters
    // because panics frequently originate inside a scheduler critical section
    // whose spinlock is still held.
    if let Some(cpu) = arch::thiscpu_opt() {
        let top = cpu.kernel_stack as usize;
        let base = top.saturating_sub(crate::mem::kstack::STACK_SIZE);
        if top != 0
            && crate::mem::kstack::contains_address(top.saturating_sub(1) as u64)
            && (base..top).contains(&stack_ptr)
        {
            return (base..top).contains(&ptr);
        }
    }

    // For boot and early-trap stacks, fall back to a bounded
    // window above the current stack pointer.
    ptr.saturating_sub(stack_ptr) < BACKTRACE_STACK_WINDOW
}

#[inline(always)]
fn panic_loop() -> ! {
    arch::irqset(false);

    loop {
        core::hint::spin_loop();
    }
}

/// Stops a peer that takes a trap after a CPU has claimed panic ownership.
pub(crate) fn halt_if_panicking() {
    let owner = PANIC_OWNER.load(Ordering::Acquire);
    if owner == NO_PANIC_OWNER || arch::thiscpu_opt().map_or(0, |cpu| cpu.id) == owner {
        return;
    }

    PANIC_STOPPED_CPUS.fetch_add(1, Ordering::AcqRel);
    panic_loop();
}

/// Waits briefly for peers to acknowledge the panic.
fn wait_for_other_cpus() {
    let expected = smp::online_cpus().saturating_sub(1);
    for _ in 0..PANIC_SHOOTDOWN_SPINS {
        if PANIC_STOPPED_CPUS.load(Ordering::Acquire) >= expected {
            break;
        }

        core::hint::spin_loop();
    }
}

/// Nudges peers into their trap entry points without using the IPI registry.
fn prepare_panic_output() {
    klog::enter_panic_mode();
    if smp::online_cpus() > 1 {
        arch::send_ipi_all_excluding_self();
        wait_for_other_cpus();
    }
}

/// Prints the panic banner.
///
/// The cow is not decoration. A panic can arrive in the middle of unrelated
/// console traffic, and a block of art that cannot be mistaken for anything
/// else marks exactly where the machine stopped being trustworthy.
fn print_banner() {
    plog!("");
    plog!("  _________________________  ");
    plog!("< uh oh, kernel panicked... >");
    plog!("  -------------------------  ");
    plog!("          \\   ^__^          ");
    plog!("           \\  (oo)\\_______  ");
    plog!("              (__)\\       )\\/\\\\");
    plog!("                  ||----w |  ");
    plog!("                  ||     ||  ");
    plog!("");
}

/// Prints where and on what the kernel stopped.
fn print_context(info: &PanicInfo<'_>) {
    plog!("\x1b[1;31m{}\x1b[0m", info.message());

    match info.location() {
        Some(location) => plog!(
            "panicked at {}:{}:{}",
            location.file(),
            location.line(),
            location.column()
        ),
        None => plog!("panicked at an unknown location"),
    }

    match arch::thiscpu_opt() {
        Some(cpu) => plog!("cpu {} thread {}", cpu.id, cpu.current_thread),
        None => plog!("cpu unknown, core-local state is not established"),
    }

    let uptime = crate::sys::clock::monotonic_ns_or_zero();
    plog!(
        "uptime {}.{:06}s, {} of {} CPU(s) stopped",
        uptime / 1_000_000_000,
        (uptime % 1_000_000_000) / 1_000,
        PANIC_STOPPED_CPUS.load(Ordering::Acquire),
        smp::online_cpus()
    );
    plog!("");
}

/// Elects the panic owner, reports the failure, and stops the machine.
#[doc(hidden)]
#[panic_handler]
fn rust_panic(info: &PanicInfo) -> ! {
    arch::irqset(false);
    let cpu_id = arch::thiscpu_opt().map_or(0, |cpu| cpu.id);
    if PANIC_OWNER
        .compare_exchange(NO_PANIC_OWNER, cpu_id, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        halt_if_panicking();
        panic_loop();
    }

    prepare_panic_output();
    print_banner();
    print_context(info);

    if let Some(resp) = KERNEL_FILE.get_response() {
        let file = resp.file();
        // SAFETY: Limine keeps the kernel image mapped and reports its exact
        // byte length for the kernel lifetime.
        let slice = unsafe { core::slice::from_raw_parts(file.addr(), file.size() as usize) };
        if let Ok(efile) = ElfFile::new(slice) {
            let symtab = efile
                .section_iter()
                .find(|s| s.get_type() == Ok(ShType::SymTab))
                .and_then(|s| s.get_data(&efile).ok())
                .and_then(|d| match d {
                    SectionData::SymbolTable64(st) => Some(st),
                    _ => None,
                });

            perform_bt(symtab, Some(&efile));
        } else {
            perform_bt(None, None);
        }
    } else {
        perform_bt(None, None);
    }

    plog!("");
    plog!("system halted.");

    panic_loop()
}
