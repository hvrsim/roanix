//! Clock, scheduling, and system-control syscall implementations.
//!
//! Handlers validate the native ABI and translate userspace memory before
//! calling the clock and scheduler. Relative waits share a monotonic deadline
//! path. Absolute realtime waits also observe clock changes. Final machine
//! transitions are serialized and require a privileged PID 1.

use alloc::{sync::Arc, vec};
use core::{
    sync::atomic::{AtomicUsize, Ordering},
    time::Duration,
};

use crate::{
    arch, fs,
    mem::{VirtAddr, VmSpace},
    proc::{self, PriorityWhich, Process},
    sys::{
        clock, sched,
        smp::{self, IrqSpinLock},
        sync::Mutex,
    },
    syscall::{
        Errno, current_process, map_fs_error, map_memory_error, map_process_error,
        read_user_timespec,
    },
};

const CLOCK_REALTIME: u64 = 0;
const CLOCK_MONOTONIC: u64 = 1;
const CLOCK_MONOTONIC_RAW: u64 = 4;
const CLOCK_BOOTTIME: u64 = 7;
const TIMER_ABSTIME: u64 = 1;
const UTSNAME_FIELD_SIZE: usize = 65;
const UTSNAME_FIELD_COUNT: usize = 6;
const NSEC_PER_SEC: u64 = 1_000_000_000;

static HOSTNAME: IrqSpinLock<Option<[u8; UTSNAME_FIELD_SIZE]>> = IrqSpinLock::new(None);

const HALT: u64 = 0;
const REBOOT: u64 = 1;
const POWER_OFF: u64 = 2;
const HALT_TIMEOUT_NS: u64 = 1_000_000_000;

static TRANSITION: Mutex<()> = Mutex::new(());
static HALTED_CPUS: AtomicUsize = AtomicUsize::new(0);

const PRIO_PROCESS: u64 = 0;
const PRIO_PGRP: u64 = 1;
const PRIO_USER: u64 = 2;

crate::syscall_handler! {
    syscall_system_power(_frame, action: u64 = 0) {
        let process = current_process()?;
        if process.pid() != 1 || !process.credentials().is_root() {
            return Err(Errno::Permission);
        }
        transition_power(action)?;
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_file_sync(_frame) {
        fs::sync_all().map_err(map_fs_error)?;
        Ok(0)
    }
}

/// Userspace nice values are biased by this so `getpriority` never returns a
/// negative value, which the syscall ABI reserves for errors.
const PRIO_BIAS: i64 = 20;

fn priority_which(which: u64) -> Result<PriorityWhich, Errno> {
    match which {
        PRIO_PROCESS => Ok(PriorityWhich::Process),
        PRIO_PGRP => Ok(PriorityWhich::ProcessGroup),
        PRIO_USER => Ok(PriorityWhich::User),
        _ => Err(Errno::Invalid),
    }
}

crate::syscall_handler! {
    syscall_process_setpriority(_frame, which: u64 = 0, who: u64 = 1, value: i64 = 2) {
        let which = priority_which(which)?;
        let nice = i8::try_from(value.clamp(
            i64::from(sched::NICE_MIN),
            i64::from(sched::NICE_MAX),
        ))
        .map_err(|_| Errno::Invalid)?;

        proc::set_priority(which, who, nice).map_err(map_process_error)?;
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_process_getpriority(_frame, which: u64 = 0, who: u64 = 1) {
        let which = priority_which(which)?;
        let nice = proc::get_priority(which, who).map_err(map_process_error)?;
        Ok((PRIO_BIAS - i64::from(nice)) as u64)
    }
}

crate::syscall_handler! {
    syscall_clock_get(
        _frame,
        clock_id: u64 = 0,
        seconds: u64 = 1,
        nanoseconds: u64 = 2,
    ) {
        let now = match clock_id {
            CLOCK_REALTIME => clock::realtime_ns(),
            CLOCK_MONOTONIC | CLOCK_MONOTONIC_RAW | CLOCK_BOOTTIME => clock::monotonic_ns(),
            _ => return Err(Errno::Invalid),
        };
        write_timespec(&current_process()?.address_space(), seconds, nanoseconds, now)?;
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_clock_getres(_frame, clock_id: u64 = 0, seconds: u64 = 1, nanoseconds: u64 = 2) {
        if !matches!(clock_id, CLOCK_REALTIME | CLOCK_MONOTONIC | CLOCK_MONOTONIC_RAW | CLOCK_BOOTTIME) {
            return Err(Errno::Invalid);
        }
        if seconds != 0 || nanoseconds != 0 {
            write_timespec(&current_process()?.address_space(), seconds, nanoseconds, clock::resolution_ns())?;
        }
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_clock_set(_frame, clock_id: u64 = 0, seconds: i64 = 1, nanoseconds: i64 = 2) {
        if !current_process()?.credentials().is_root() {
            return Err(Errno::Permission);
        }
        if clock_id != CLOCK_REALTIME || seconds < 0 || !(0..NSEC_PER_SEC as i64).contains(&nanoseconds) {
            return Err(Errno::Invalid);
        }
        let target = seconds
            .checked_mul(NSEC_PER_SEC as i64)
            .and_then(|value| value.checked_add(nanoseconds))
            .ok_or(Errno::Overflow)?;
        clock::set_realtime_ns(target as u64);
        Ok(0)
    }
}

/// Copies an ABI timespec with either adjacent or independent fields.
fn write_timespec(
    space: &VmSpace,
    seconds: u64,
    nanoseconds: u64,
    value: u64,
) -> Result<(), Errno> {
    let seconds_value = ((value / NSEC_PER_SEC) as i64).to_ne_bytes();
    let nanos_value = ((value % NSEC_PER_SEC) as i64).to_ne_bytes();
    if seconds.checked_add(8) == Some(nanoseconds) {
        let mut timespec = [0u8; 16];
        timespec[..8].copy_from_slice(&seconds_value);
        timespec[8..].copy_from_slice(&nanos_value);
        space
            .write_user(VirtAddr::new(seconds), &timespec)
            .map_err(map_memory_error)
    } else {
        space
            .write_user(VirtAddr::new(seconds), &seconds_value)
            .map_err(map_memory_error)?;
        space
            .write_user(VirtAddr::new(nanoseconds), &nanos_value)
            .map_err(map_memory_error)
    }
}

crate::syscall_handler! {
    syscall_clock_sleep(_frame, seconds: u64 = 0, nanoseconds: u64 = 1) {
        if nanoseconds >= NSEC_PER_SEC {
            return Err(Errno::Invalid);
        }
        let duration = seconds.checked_mul(NSEC_PER_SEC)
            .and_then(|value| value.checked_add(nanoseconds)).ok_or(Errno::Overflow)?;
        let process = current_process()?;
        sleep_relative(&process, duration, 0)?;
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_clock_nanosleep(_frame, clock_id: u64 = 0, flags: u64 = 1, request: u64 = 2, remainder: u64 = 3) {
        if !matches!(flags, 0 | TIMER_ABSTIME) {
            return Err(Errno::Invalid);
        }
        match clock_id {
            CLOCK_REALTIME | CLOCK_MONOTONIC | CLOCK_BOOTTIME => {}
            CLOCK_MONOTONIC_RAW => return Err(Errno::NotSupported),
            _ => return Err(Errno::Invalid),
        }

        let process = current_process()?;
        let duration = u64::try_from(read_user_timespec(&process, request)?.as_nanos())
            .map_err(|_| Errno::Overflow)?;
        if flags == TIMER_ABSTIME {
            sleep_until(&process, duration, clock_id == CLOCK_REALTIME, 0)?;
        } else {
            sleep_relative(&process, duration, remainder)?;
        }
        Ok(0)
    }
}

fn sleep_relative(process: &Process, duration: u64, remainder: u64) -> Result<(), Errno> {
    let deadline = clock::monotonic_ns()
        .checked_add(duration)
        .ok_or(Errno::Overflow)?;
    sleep_until(process, deadline, false, remainder)
}

/// Waits for a deadline or signal, resampling realtime after a clock step.
fn sleep_until(
    process: &Process,
    deadline: u64,
    realtime: bool,
    remainder: u64,
) -> Result<(), Errno> {
    loop {
        let listeners = [
            process.interrupt_event().listen(),
            clock::realtime_changed().listen(),
        ];
        let now = if realtime {
            clock::realtime_ns()
        } else {
            clock::monotonic_ns()
        };
        if now >= deadline {
            return Ok(());
        }
        if process.is_exited() || process.prepare_interrupt_wait() {
            if remainder != 0 {
                let nanoseconds = remainder.checked_add(8).ok_or(Errno::Fault)?;
                write_timespec(
                    &process.address_space(),
                    remainder,
                    nanoseconds,
                    deadline.saturating_sub(clock::monotonic_ns()),
                )?;
            }
            return Err(Errno::Interrupted);
        }
        let count = if realtime { 2 } else { 1 };
        clock::wait_listeners_timeout(&listeners[..count], Duration::from_nanos(deadline - now));
    }
}

/// Resolves a syscall target in the shared userspace task ID space.
fn affinity_tid(id: i32) -> Result<usize, Errno> {
    let id = usize::try_from(id).map_err(|_| Errno::NoProcess)?;
    if id == 0 {
        let _preempt = smp::disable_preemption();
        return Ok(arch::thiscpu().current_thread);
    }
    // A surviving secondary thread that calls exec retains its TID and
    // becomes the process leader. The process ID still names that leader.
    Ok(proc::find(id).map_or(id, |process| process.main_thread()))
}

fn affinity_mask_size() -> usize {
    smp::cpu_count().div_ceil(usize::BITS as usize) * size_of::<usize>()
}

crate::syscall_handler! {
    syscall_sched_getaffinity(_frame, id: i32 = 0, size: usize = 1, output: u64 = 2) {
        let mask_size = affinity_mask_size();
        if size < mask_size || !size.is_multiple_of(size_of::<usize>()) {
            return Err(Errno::Invalid);
        }
        let affinity = sched::thread_affinity(affinity_tid(id)?).ok_or(Errno::NoProcess)?;
        let mut mask = vec![0; mask_size];
        for cpu in 0..smp::cpu_count() {
            if smp::is_online(cpu) && affinity.as_deref().is_none_or(|mask| sched::mask_contains(mask, cpu)) {
                mask[cpu / 8] |= 1 << (cpu % 8);
            }
        }
        current_process()?.address_space().write_user(VirtAddr::new(output), &mask).map_err(map_memory_error)?;
        Ok(mask_size as u64)
    }
}

crate::syscall_handler! {
    syscall_sched_setaffinity(_frame, id: i32 = 0, size: usize = 1, input: u64 = 2) {
        let tid = affinity_tid(id)?;
        let caller = current_process()?;
        let credentials = caller.credentials();
        if !credentials.is_root() && !sched::thread_belongs_to(tid, caller.pid()) {
            let target = sched::thread_process(tid).ok_or(Errno::NoProcess)?;
            let target = target.credentials();
            if credentials.users.effective != target.users.real
                && credentials.users.effective != target.users.effective
            {
                return Err(Errno::Permission);
            }
        }
        let mut mask = vec![0; size.min(affinity_mask_size())];
        if mask.is_empty() {
            return Err(Errno::Invalid);
        }
        current_process()?.address_space().read_user(VirtAddr::new(input), &mut mask).map_err(map_memory_error)?;
        if !(0..smp::cpu_count()).any(|cpu| smp::is_online(cpu) && sched::mask_contains(&mask, cpu)) {
            return Err(Errno::Invalid);
        }
        if !sched::set_thread_affinity(tid, Arc::from(mask)) {
            return Err(Errno::NoProcess);
        }
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_system_getcpu(_frame, cpu: u64 = 0, node: u64 = 1) {
        let cpu_id = u32::try_from(arch::thiscpu().id).map_err(|_| Errno::Overflow)?;
        let space = current_process()?.address_space();
        if cpu != 0 {
            space.write_user(VirtAddr::new(cpu), &cpu_id.to_ne_bytes())
                .map_err(map_memory_error)?;
        }
        if node != 0 {
            // CPU topology currently has a single memory node.
            space.write_user(VirtAddr::new(node), &0u32.to_ne_bytes())
                .map_err(map_memory_error)?;
        }
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_system_sethostname(_frame, name: u64 = 0, length: u64 = 1) {
        if !current_process()?.credentials().is_root() {
            return Err(Errno::Permission);
        }
        if length >= UTSNAME_FIELD_SIZE as u64 {
            return Err(Errno::Invalid);
        }
        let mut hostname = [0; UTSNAME_FIELD_SIZE];
        if length != 0 {
            current_process()?.address_space()
                .read_user(VirtAddr::new(name), &mut hostname[..length as usize])
                .map_err(map_memory_error)?;
        }
        *HOSTNAME.lock() = Some(hostname);
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_system_uname(_frame, output: u64 = 0) {
        #[cfg(target_arch = "x86_64")]
        const MACHINE: &[u8] = b"x86_64";
        #[cfg(target_arch = "riscv64")]
        const MACHINE: &[u8] = b"riscv64";

        let mut record = [0u8; UTSNAME_FIELD_SIZE * UTSNAME_FIELD_COUNT];
        write_utsname_field(&mut record, 0, b"Roanix");
        if let Some(hostname) = *HOSTNAME.lock() {
            record[UTSNAME_FIELD_SIZE..2 * UTSNAME_FIELD_SIZE].copy_from_slice(&hostname);
        } else {
            write_utsname_field(&mut record, 1, b"local");
        }
        write_utsname_field(&mut record, 2, env!("CARGO_PKG_VERSION").as_bytes());
        write_utsname_field(
            &mut record,
            3,
            concat!("#1 ", env!("ROANIX_GIT_HASH")).as_bytes(),
        );
        write_utsname_field(&mut record, 4, MACHINE);
        write_utsname_field(&mut record, 5, b"(none)");

        current_process()?
            .address_space()
            .write_user(VirtAddr::new(output), &record)
            .map_err(map_memory_error)?;
        Ok(0)
    }
}

fn write_utsname_field(record: &mut [u8], index: usize, value: &[u8]) {
    assert!(
        index < UTSNAME_FIELD_COUNT && value.len() < UTSNAME_FIELD_SIZE,
        "uname: invalid field"
    );
    let start = index * UTSNAME_FIELD_SIZE;
    record[start..start + value.len()].copy_from_slice(value);
}

/// Serializes machine transitions and flushes filesystem state first.
fn transition_power(action: u64) -> Result<(), Errno> {
    if !matches!(action, HALT | REBOOT | POWER_OFF) {
        return Err(Errno::Invalid);
    }
    #[cfg(target_arch = "x86_64")]
    if action != HALT {
        return Err(Errno::NotSupported);
    }

    let _transition = TRANSITION.try_lock().ok_or(Errno::Busy)?;
    fs::sync_all().map_err(map_fs_error)?;
    if action == HALT {
        halt_machine();
    }

    #[cfg(target_arch = "riscv64")]
    {
        // SBI SRST operates on the whole system and returns only on failure.
        let status = arch::system_reset(action == REBOOT);
        Err(if status == -2 {
            Errno::NotSupported
        } else {
            Errno::Io
        })
    }
    #[cfg(target_arch = "x86_64")]
    unreachable!("only halt is supported")
}

/// Requests that peer CPUs halt and waits a bounded time for acknowledgements.
fn halt_machine() -> ! {
    let _pin = smp::disable_preemption();
    let expected = smp::online_cpus().saturating_sub(1);
    let _ = smp::send_ipi(halt_cpu, smp::IpiTarget::All);
    let start = clock::monotonic_ns();
    let message = loop {
        if HALTED_CPUS.load(Ordering::Acquire) == expected {
            break b"power: system halted\n".as_slice();
        }
        if clock::monotonic_ns().saturating_sub(start) >= HALT_TIMEOUT_NS {
            break b"power: halt timed out waiting for CPUs\n".as_slice();
        }
        core::hint::spin_loop();
    };
    arch::irqset(false);
    arch::console_write(message);
    idle_forever();
}

/// Acknowledges the request and stops the target CPU.
fn halt_cpu() {
    arch::irqset(false);
    HALTED_CPUS.fetch_add(1, Ordering::Release);
    idle_forever();
}

fn idle_forever() -> ! {
    #[cfg(target_arch = "riscv64")]
    arch::mask_halt_interrupts();
    loop {
        arch::wfi();
    }
}
