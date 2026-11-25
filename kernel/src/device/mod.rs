//! Device discovery, loadable drivers, and kernel-owned device services.
//!
//! Firmware enumerators and bus drivers publish devices in one tree. Drivers
//! bind to them and publish versioned interfaces. The block and terminal
//! layers adapt driver callbacks for devfs, which also hosts software devices.

mod abi;
pub(crate) mod block;
mod bus;
mod console;
mod control;
mod dma;
mod driver;
mod drm;
mod error;
mod handle;
mod iface;
pub(crate) mod irq;
mod match_table;
mod mmio;
mod module;
mod name;
mod obj;
mod probe;
mod property;
mod pty;
mod resource;
mod special;
mod tree;
pub(crate) mod tty;
mod work;

pub(crate) use error::{Error, Result};
pub(crate) use tree::{UsbInterface, usb_generation, usb_interfaces};

/// Modules that publish x86 firmware devices and interrupt routing before the VFS starts.
#[cfg(target_arch = "x86_64")]
const BOOT_MODULES: [&str; 2] = ["acpi", "ioapic"];

/// Modules that publish RISC-V firmware devices and interrupt routing before the VFS starts.
#[cfg(target_arch = "riscv64")]
const BOOT_MODULES: [&str; 2] = ["fdt", "plic"];

/// Initializes the driver framework.
///
/// Runs after memory services are available and before any address space other
/// than the kernel's exists, which is what lets the register window's page
/// tables be shared by every process created later.
pub fn init_early() {
    obj::init();
    module::init();
    tree::init();
    driver::init();
    bus::init();
    iface::init();
    probe::init();
    irq::init();
    mmio::init();
    dma::init();
    work::init();
    // Firmware enumerators share this bus for devices described by physical
    // address. Loadable modules supply its devices and their hardware drivers.
    // SAFETY: this kernel-owned bus installs no callbacks.
    unsafe { bus::register(None, "platform", bus::BusOps::default()) }
        .expect("driver: failed to register the platform bus");
}

/// Loads the architecture-specific modules needed during early platform boot.
///
/// The archive is scanned directly, so this path does not depend on the VFS or
/// scheduler. Every listed module is required. A missing or broken image is a
/// boot failure.
pub fn load_boot_modules(initramfs: &[u8]) -> Result<()> {
    let mut images: [Option<&[u8]>; BOOT_MODULES.len()] = [None; BOOT_MODULES.len()];
    for file in crate::sys::initramfs::regular_files(initramfs) {
        let (path, bytes) = match file {
            Ok(file) => file,
            Err(error) => {
                log::error!("boot: failed to scan initramfs for boot modules: {error}");
                return Err(Error::InvalidArgument);
            }
        };

        let Some(name) = path
            .as_bytes()
            .strip_prefix(b"usr/lib/roanix/drivers/")
            .and_then(|path| path.strip_suffix(b".ko"))
        else {
            continue;
        };
        let Some(index) = BOOT_MODULES
            .iter()
            .position(|module| module.as_bytes() == name)
        else {
            continue;
        };
        if images[index].replace(bytes).is_some() {
            log::error!(
                "boot: duplicate required boot module {}",
                BOOT_MODULES[index]
            );
            return Err(Error::InvalidArgument);
        }
    }

    for (name, bytes) in BOOT_MODULES.into_iter().zip(images) {
        let Some(bytes) = bytes else {
            log::error!("boot: required {name} boot module is absent from initramfs");
            return Err(Error::NotFound);
        };
        match abi::loader::load_bytes(bytes, true) {
            Ok(module) => log::info!("boot: loaded required module {}", module.name()),
            Err(error) => {
                log::error!("boot: failed to load required {name} module: {error:?}");
                return Err(error);
            }
        }
    }
    Ok(())
}

/// Loads the modules packaged in the initial filesystem.
pub fn load_packaged_modules() -> Result<()> {
    let loaded = abi::loader::load_directory(b"/usr/lib/roanix/drivers")?;
    log::info!("loaded {loaded} driver module(s)");
    probe::report_unbound();
    Ok(())
}

/// Initializes kernel-owned device services and publishes nodes on devfs.
pub fn init_devfs() {
    block::init();

    let devfs = crate::fs::devfs::global().expect("device: devfs root");
    devfs
        .create_dir(
            crate::fs::devfs::OwnerId::KERNEL,
            devfs.root_id(),
            b"input",
            0o755,
        )
        .expect("device: failed to publish input directory");
    drm::publish().expect("device: failed to publish boot DRM device");
    special::init().expect("device: failed to publish special devices");
    pty::init().expect("device: failed to initialize pseudo terminals");
}
