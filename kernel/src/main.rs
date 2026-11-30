#![no_std]
#![no_main]
#![feature(alloc_error_handler, allocator_api, arbitrary_self_types)]
#![doc = include_str!("../../README.md")]

extern crate alloc;

use core::time::Duration;
use limine::{
    BaseRevision,
    request::{RequestsEndMarker, RequestsStartMarker},
};
use log::{error, info};

pub mod arch;
mod device;
pub mod fs;
pub mod mem;
pub mod proc;
pub mod sys;
mod syscall;

#[used]
#[doc(hidden)]
#[unsafe(link_section = ".requests")]
static BASE_REVISION: BaseRevision = BaseRevision::with_revision(5);

#[used]
#[doc(hidden)]
#[unsafe(link_section = ".requests_start_marker")]
static _START_MARKER: RequestsStartMarker = RequestsStartMarker::new();

#[used]
#[doc(hidden)]
#[unsafe(link_section = ".requests_end_marker")]
static _END_MARKER: RequestsEndMarker = RequestsEndMarker::new();

/// Kernel entrypoint.
///
/// Validates the boot protocol and enters early kernel initialization.
#[unsafe(no_mangle)]
unsafe extern "C" fn rmain() -> ! {
    assert!(BASE_REVISION.is_supported());

    sys::klog::init();
    sys::cmdline::init();
    arch::init_boot_cpu();

    info!("welcome to roanix!");

    let boot_time_ns = sys::firmware::boot_time_ns();
    let initramfs = sys::initramfs::archive().expect("boot: no initramfs supplied by Limine");

    mem::init();
    sys::smp::discover();
    device::init_early();

    device::load_boot_modules(initramfs).expect("boot: failed to load required boot modules");
    arch::init_platform();

    if let Some(boot_time_ns) = boot_time_ns {
        sys::clock::init_realtime(boot_time_ns);
    }

    #[cfg(target_arch = "riscv64")]
    if let Some(source) = sys::firmware::dtb_source() {
        info!("device tree source: {source}");
    }

    sys::sched::bootstrap(move || init_thread(initramfs));
    sys::sched::start()
}

/// Completes kernel initialization in scheduled CPU0 thread context.
fn init_thread(initramfs: &[u8]) {
    mem::start_page_daemon();
    sys::random::init();
    fs::init();
    device::init_devfs();
    sys::initramfs::populate(initramfs).expect("boot: failed to import initramfs");

    // The import is serial. Keep the other CPUs offline until it finishes
    // so retiring temporary heap mappings needs no remote TLB invalidations.
    sys::smp::start_secondary_cpus();
    device::load_packaged_modules().expect("boot: failed to load packaged driver modules");

    info!(
        target: "boot",
        "kernel startup complete in {}ms",
        sys::clock::monotonic_ns() / 1_000_000
    );

    match mount_boot_root() {
        Ok(()) => {
            if let Err(error) = proc::spawn_init(false) {
                error!(target: "boot", "cannot start /sbin/init: {error}");
                proc::spawn_init(true).expect("boot: failed to start the serial rescue shell");
            }
        }
        Err(error) => {
            error!(target: "boot", "cannot mount the system root: {error}");
            proc::spawn_init(true).expect("boot: failed to start the serial rescue shell");
        }
    }

    // Keep the user's terminal quiet and retain runtime diagnostics in /dev/kmsg.
    sys::klog::set_console_level(sys::klog::Level::Error);
    sys::klog::set_record_level(sys::klog::Level::Debug);
}

/// Waits for the configured block device before replacing the bootstrap root.
fn mount_boot_root() -> fs::Result<()> {
    let source = sys::cmdline::get()
        .split(u8::is_ascii_whitespace)
        .rev()
        .find_map(|arg| arg.strip_prefix(b"root="))
        .and_then(|value| core::str::from_utf8(value).ok())
        .filter(|value| !value.is_empty())
        .ok_or(fs::Error::InvalidArgument)?;

    if source == "initramfs" {
        return fs::prepare_runtime_root();
    }

    let read_only = sys::cmdline::get()
        .split(u8::is_ascii_whitespace)
        .rev()
        .find_map(|arg| match arg {
            b"ro" => Some(true),
            b"rw" => Some(false),
            _ => None,
        })
        .unwrap_or(false);
    let access = if read_only { "read-only" } else { "read-write" };
    info!(target: "boot", "mounting {access} ext4 root from {source}");

    let name = source.strip_prefix("/dev/").unwrap_or(source);
    let mut lookup = None;

    if let Some(uuid) = source.strip_prefix("PARTUUID=") {
        lookup = Some(parse_partition_uuid(uuid).ok_or(fs::Error::InvalidArgument)?);
    }

    let find_root = || match lookup {
        Some(uuid) => device::block::find_partition(uuid),
        None => device::block::find(name),
    };

    for _ in 0..9 {
        match find_root() {
            Ok(device) => return fs::mount_block_device(device, source, b"/", "ext4", read_only),
            Err(device::Error::NotFound) => sys::clock::sleep(Duration::from_secs(1)),
            Err(error) => return Err(error.into()),
        }
    }

    let device = find_root().map_err(fs::Error::from)?;
    fs::mount_block_device(device, source, b"/", "ext4", read_only)
}

/// Decodes a canonical GPT GUID, reversing the fields stored little-endian.
fn parse_partition_uuid(value: &str) -> Option<[u8; 16]> {
    let bytes = value.as_bytes();

    if bytes.len() != 36 || [8, 13, 18, 23].iter().any(|&i| bytes[i] != b'-') {
        return None;
    }

    let mut digits = bytes.iter().copied();
    let mut result = [0u8; 16];

    for (index, byte) in result.iter_mut().enumerate() {
        if [4, 6, 8, 10].contains(&index) {
            digits.next();
        }

        let high = char::from(digits.next()?).to_digit(16)?;
        let low = char::from(digits.next()?).to_digit(16)?;

        *byte = (high * 16 + low) as u8;
    }

    result[..4].reverse();
    result[4..6].reverse();
    result[6..8].reverse();
    Some(result)
}
