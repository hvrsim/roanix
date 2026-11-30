// Included by `api.rs` to implement its export list. Each shim checks handles
// and sizes, dispatches the framework operation, and translates its result.
// Callers must supply readable C records and writable output storage as
// documented by the driver ABI. A receipt identifies a resource until the
// matching release or module teardown consumes it.

/// Upgrades a module identity, treating null as the kernel owner.
fn module_ref(handle: *const c_void) -> Result<Option<Arc<Module>>> {
    if handle.is_null() {
        return Ok(None);
    }
    obj::upgrade::<Module>(handle).map(Some)
}

/// Retains a typed framework object for the duration of an ABI call.
fn object<T: Object>(handle: *const c_void) -> Result<Arc<T>> {
    obj::upgrade::<T>(handle)
}

/// Retains a typed object when the ABI supplies a nonnull handle.
fn optional_object<T: Object>(handle: *const c_void) -> Result<Option<Arc<T>>> {
    if handle.is_null() {
        return Ok(None);
    }
    object::<T>(handle).map(Some)
}

/// Returns the stable ABI status and discards any successful Rust value.
fn status<T>(result: Result<T>) -> i32 {
    match result {
        Ok(_) => STATUS_OK,
        Err(error) => error.to_status(),
    }
}

// --- Diagnostics and memory -------------------------------------------------

/// Appends a module message if its severity passes the kernel log filter.
unsafe extern "C" fn shim_log(level: u32, module: *const c_char, message: *const c_char) {
    let level = clamp_level(level);
    if level > klog::record_level() {
        return;
    }

    // SAFETY: the ABI requires both arguments to be NUL-terminated strings.
    let name = unsafe { borrow_opt_str(module) }
        .ok()
        .flatten()
        .unwrap_or("driver");
    // SAFETY: as above.
    let Ok(text) = (unsafe { borrow_str(message) }) else {
        return;
    };
    klog::emit(level, name, format_args!("{text}"));
}

/// Builds the allocator layout shared by the driver allocation and free calls.
fn layout(size: usize, align: usize) -> Option<core::alloc::Layout> {
    let align = align.max(1);
    core::alloc::Layout::from_size_align(size.max(1), align.next_power_of_two()).ok()
}

/// Allocates driver memory and returns null if the allocation fails.
unsafe extern "C" fn shim_alloc(size: usize, align: usize) -> *mut c_void {
    let Some(layout) = layout(size, align) else {
        return core::ptr::null_mut();
    };
    // SAFETY: the layout has a non-zero size and a power-of-two alignment.
    unsafe { alloc::alloc::alloc(layout) }.cast()
}

/// Allocates zero-filled driver memory using the regular driver allocation layout.
unsafe extern "C" fn shim_alloc_zeroed(size: usize, align: usize) -> *mut c_void {
    let Some(layout) = layout(size, align) else {
        return core::ptr::null_mut();
    };
    // SAFETY: as above.
    unsafe { alloc::alloc::alloc_zeroed(layout) }.cast()
}

/// Releases driver memory using the size and alignment supplied at allocation.
unsafe extern "C" fn shim_free(pointer: *mut c_void, size: usize, align: usize) {
    if pointer.is_null() {
        return;
    }
    let Some(layout) = layout(size, align) else {
        return;
    };
    // SAFETY: the ABI requires the caller to pass the layout the allocation was
    // made with.
    unsafe { alloc::alloc::dealloc(pointer.cast(), layout) };
}

// --- Modules ----------------------------------------------------------------

/// Returns the module's borrowed C name or null if its identity has expired.
unsafe extern "C" fn shim_module_name(handle: *const c_void) -> *const c_char {
    // The calling module keeps its own name live through the enclosing callback.
    obj::with::<Module, _>(handle, Module::name_c_ptr).unwrap_or(core::ptr::null())
}

/// Writes the opaque identity of a loaded module with the given name.
unsafe extern "C" fn shim_module_find(name: *const c_char, out: *mut *const c_void) -> i32 {
    status((|| -> Result<()> {
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let module = super::super::module::find(name)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&module)) };
        Ok(())
    })())
}

// --- Device construction ----------------------------------------------------

/// Allocates an unpublished device builder that the caller must add or discard.
unsafe extern "C" fn shim_device_new(
    module: *const c_void,
    name: *const c_char,
    out: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let builder = DeviceBuilder::new(owner.as_ref(), name)?;
        let boxed = alloc::boxed::Box::new(builder);
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, alloc::boxed::Box::into_raw(boxed).cast()) };
        Ok(())
    })())
}

/// Borrows a live device builder for one operation on its exclusive handle.
fn builder<'a>(handle: *mut c_void) -> Result<&'a mut DeviceBuilder> {
    if handle.is_null() {
        return Err(Error::InvalidArgument);
    }
    // SAFETY: the handle came from `shim_device_new` and the ABI forbids using
    // it after it is consumed or discarded.
    Ok(unsafe { &mut *handle.cast::<DeviceBuilder>() })
}

/// Selects the existing device that will contain the new device.
unsafe extern "C" fn shim_device_set_parent(handle: *mut c_void, parent: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        let parent = object::<Device>(parent)?;
        target.set_parent(parent);
        Ok(())
    })())
}

/// Selects the bus on which the constructed device will be offered for binding.
unsafe extern "C" fn shim_device_set_bus(handle: *mut c_void, bus: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        let bus = object::<Bus>(bus)?;
        target.set_bus(bus);
        Ok(())
    })())
}

/// Validates optional firmware strings and records the node kind and token.
unsafe extern "C" fn shim_device_set_fwnode(
    handle: *mut c_void,
    kind: u32,
    token: u64,
    provider: *const c_char,
    path: *const c_char,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI requires NUL-terminated strings or null.
        unsafe { borrow_opt_str(provider) }?;
        // SAFETY: as above.
        unsafe { borrow_opt_str(path) }?;
        target.set_fwnode(kind, token)
    })())
}

/// Sets the maximum DMA address supported by the new device.
unsafe extern "C" fn shim_device_set_dma_mask(handle: *mut c_void, mask: u64) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        target.set_dma_mask(mask);
        Ok(())
    })())
}

/// Property width selectors used by the integer entry points.
const WIDTH32: u32 = 0;

/// Adds a scalar property and checks that a requested 32-bit value fits.
unsafe extern "C" fn shim_device_add_int(
    handle: *mut c_void,
    name: *const c_char,
    value: u64,
    width: u32,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let property = if width == WIDTH32 {
            PropValue::U32(u32::try_from(value).map_err(|_| Error::InvalidArgument)?)
        } else {
            PropValue::U64(value)
        };
        target.property(name, property)
    })())
}

/// Copies one string property into the builder's owned storage.
unsafe extern "C" fn shim_device_add_string(
    handle: *mut c_void,
    name: *const c_char,
    value: *const c_char,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI requires NUL-terminated strings.
        let name = unsafe { borrow_str(name) }?;
        // SAFETY: as above.
        let value = unsafe { borrow_str(value) }?;
        target.property(
            name,
            PropValue::Str(alloc::string::String::from(value).into()),
        )
    })())
}

/// Copies an array of C strings into an owned list property.
unsafe extern "C" fn shim_device_add_strings(
    handle: *mut c_void,
    name: *const c_char,
    values: *const *const c_char,
    count: usize,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        // SAFETY: the ABI requires `count` readable pointers.
        let entries = unsafe { borrow_slice(values, count) }?;
        let mut list = Vec::with_capacity(count);
        for entry in entries {
            // SAFETY: each element is required to be a NUL-terminated string.
            list.push(alloc::string::String::from(unsafe { borrow_str(*entry) }?).into());
        }
        target.property(name, PropValue::StrList(list.into_boxed_slice()))
    })())
}

/// Copies integer cells and checks every conversion to the requested width.
unsafe extern "C" fn shim_device_add_cells(
    handle: *mut c_void,
    name: *const c_char,
    values: *const u64,
    count: usize,
    width: u32,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        // SAFETY: the ABI requires `count` readable elements.
        let cells = unsafe { borrow_slice(values, count) }?;
        let property = if width == WIDTH32 {
            let mut narrow = Vec::with_capacity(count);
            for value in cells {
                narrow.push(u32::try_from(*value).map_err(|_| Error::InvalidArgument)?);
            }
            PropValue::U32List(narrow.into_boxed_slice())
        } else {
            PropValue::U64List(cells.to_vec().into_boxed_slice())
        };
        target.property(name, property)
    })())
}

/// Copies a byte sequence into an owned device property.
unsafe extern "C" fn shim_device_add_bytes(
    handle: *mut c_void,
    name: *const c_char,
    values: *const u8,
    count: usize,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        // SAFETY: the ABI requires `count` readable bytes.
        let bytes = unsafe { borrow_slice(values, count) }?;
        target.property(name, PropValue::Bytes(bytes.to_vec().into_boxed_slice()))
    })())
}

/// Adds a validated resource range with an optional display name.
unsafe extern "C" fn shim_device_add_resource(
    handle: *mut c_void,
    kind: u32,
    flags: u32,
    start: u64,
    size: u64,
    name: *const c_char,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        let mut resource = Resource::new(kind, flags, start, size)?;
        // SAFETY: the ABI requires a NUL-terminated string or null.
        if let Some(label) = unsafe { borrow_opt_str(name) }? {
            resource = resource.with_name(label);
        }
        target.add_resource(resource)
    })())
}

/// Records an interrupt specifier with an optional controller domain.
unsafe extern "C" fn shim_device_add_irq(
    handle: *mut c_void,
    domain: *const c_void,
    cells: *const u32,
    count: usize,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        let domain = optional_object::<IrqDomain>(domain)?;
        // SAFETY: the ABI requires `count` readable cells.
        let cells = unsafe { borrow_slice(cells, count) }?;
        target.irq(domain, cells).map(|_| ())
    })())
}

/// Records an interrupt specifier whose controller is identified by a firmware phandle.
unsafe extern "C" fn shim_device_add_firmware_irq(
    handle: *mut c_void,
    phandle: u32,
    cells: *const u32,
    count: usize,
) -> i32 {
    status((|| -> Result<()> {
        let target = builder(handle)?;
        // SAFETY: the ABI supplies count readable specifier cells.
        let cells = unsafe { borrow_slice(cells, count) }?;
        target.firmware_irq(phandle, cells).map(|_| ())
    })())
}

/// Associates a registered interrupt controller with its device.
unsafe extern "C" fn shim_irq_domain_set_device(
    domain: *const c_void,
    device: *const c_void,
) -> i32 {
    status((|| -> Result<()> {
        irq::set_domain_device(&object(domain)?, &object(device)?)
    })())
}

/// Consumes the builder and publishes the device for probing.
unsafe extern "C" fn shim_device_add(handle: *mut c_void, out: *mut *const c_void) -> i32 {
    status((|| -> Result<()> {
        if handle.is_null() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the handle came from `shim_device_new` and is consumed here.
        let builder = unsafe { alloc::boxed::Box::from_raw(handle.cast::<DeviceBuilder>()) };
        let device = tree::add(*builder)?;
        // SAFETY: the ABI requires a writable output pointer or null.
        unsafe { write_out(out, obj::handle(&device)) };
        Ok(())
    })())
}

/// Consumes an unpublished builder and releases its staged resources.
unsafe extern "C" fn shim_device_discard(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    // SAFETY: the handle came from `shim_device_new` and is consumed here.
    drop(unsafe { alloc::boxed::Box::from_raw(handle.cast::<DeviceBuilder>()) });
}

/// Requests withdrawal of a registered device and its dependent bindings.
unsafe extern "C" fn shim_device_remove(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        tree::remove(&device)
    })())
}

// --- Device inspection ------------------------------------------------------

/// Writes the identity of the device hierarchy's permanent root.
unsafe extern "C" fn shim_device_root(out: *mut *const c_void) -> i32 {
    status((|| -> Result<()> {
        let root = tree::root()?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&root)) };
        Ok(())
    })())
}

/// Returns the device's borrowed C name or null for an invalid identity.
unsafe extern "C" fn shim_device_name(handle: *const c_void) -> *const c_char {
    // SAFETY: the handle came from the framework.
    match obj::upgrade::<Device>(handle) {
        Ok(device) => device.name_c_ptr(),
        Err(_) => core::ptr::null(),
    }
}

/// Returns the parent identity or null when no parent is available.
unsafe extern "C" fn shim_device_parent(handle: *const c_void) -> *const c_void {
    // SAFETY: the handle came from the framework.
    let Ok(device) = obj::upgrade::<Device>(handle) else {
        return core::ptr::null();
    };
    match device.parent() {
        Some(parent) => obj::handle(&parent),
        None => core::ptr::null(),
    }
}

/// Counts currently published children and returns zero for an expired device identity.
unsafe extern "C" fn shim_device_child_count(handle: *const c_void) -> usize {
    // SAFETY: the handle came from the framework.
    obj::upgrade::<Device>(handle).map_or(0, |device| device.children().len())
}

/// Returns the identity of the child at the given index or null when unavailable.
unsafe extern "C" fn shim_device_child(handle: *const c_void, index: usize) -> *const c_void {
    // SAFETY: the handle came from the framework.
    let Ok(device) = obj::upgrade::<Device>(handle) else {
        return core::ptr::null();
    };
    match device.children().get(index) {
        Some(child) => obj::handle(child),
        None => core::ptr::null(),
    }
}

/// Returns the driver-defined pointer stored on the device.
unsafe extern "C" fn shim_device_data(handle: *const c_void) -> *mut c_void {
    obj::with::<Device, _>(handle, |device| device.drvdata() as *mut c_void)
        .unwrap_or(core::ptr::null_mut())
}

/// Stores a driver-defined pointer through the legacy entry point that discards errors.
unsafe extern "C" fn shim_device_set_data(handle: *const c_void, value: *mut c_void) {
    // Retain the original infallible import for existing C modules.
    let _ = obj::with::<Device, _>(handle, |device| device.set_drvdata(value as usize));
}

/// Stores a driver-defined pointer and reports an invalid device identity.
unsafe extern "C" fn shim_device_set_data_checked(
    handle: *const c_void,
    value: *mut c_void,
) -> i32 {
    status(obj::with::<Device, _>(handle, |device| {
        device.set_drvdata(value as usize)
    }))
}

/// Reads a scalar integer property into the caller's output slot.
unsafe extern "C" fn shim_device_int(
    handle: *const c_void,
    name: *const c_char,
    out: *mut u64,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let value = device
            .properties()
            .get(name)
            .and_then(PropValue::as_u64)
            .ok_or(Error::NotFound)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, value) };
        Ok(())
    })())
}

/// Reads one indexed element of an integer property.
unsafe extern "C" fn shim_device_cell(
    handle: *const c_void,
    name: *const c_char,
    index: usize,
    out: *mut u64,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let value = device
            .properties()
            .get(name)
            .and_then(|property| property.cell_at(index))
            .ok_or(Error::NotFound)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, value) };
        Ok(())
    })())
}

/// Copies one indexed string property as a NUL-terminated value.
unsafe extern "C" fn shim_device_string(
    handle: *const c_void,
    name: *const c_char,
    index: usize,
    buffer: *mut u8,
    capacity: usize,
    written: *mut usize,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let value = device
            .properties()
            .get(name)
            .and_then(|property| property.string_at(index))
            .ok_or(Error::NotFound)?;
        // The result is NUL-terminated so C callers can use it directly.
        let mut bytes = Vec::with_capacity(value.len() + 1);
        bytes.extend_from_slice(value.as_bytes());
        bytes.push(0);
        // SAFETY: the ABI requires `capacity` writable bytes.
        unsafe { copy_out(&bytes, buffer, capacity, written) }
    })())
}

/// Copies the raw bytes of a device property into caller-provided storage.
unsafe extern "C" fn shim_device_bytes(
    handle: *const c_void,
    name: *const c_char,
    buffer: *mut u8,
    capacity: usize,
    written: *mut usize,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let value = device
            .properties()
            .get(name)
            .and_then(PropValue::bytes)
            .ok_or(Error::NotFound)?;
        // SAFETY: the ABI requires `capacity` writable bytes.
        unsafe { copy_out(value, buffer, capacity, written) }
    })())
}

/// Returns the property's element count or zero when the property is missing.
unsafe extern "C" fn shim_device_property_len(handle: *const c_void, name: *const c_char) -> usize {
    // SAFETY: the handle came from the framework.
    let Ok(device) = obj::upgrade::<Device>(handle) else {
        return 0;
    };
    // SAFETY: the ABI requires a NUL-terminated string.
    let Ok(name) = (unsafe { borrow_str(name) }) else {
        return 0;
    };
    device.properties().get(name).map_or(0, PropValue::len)
}

/// Writes the address, size, and flags of the indexed resource of the requested kind.
unsafe extern "C" fn shim_device_resource(
    handle: *const c_void,
    kind: u32,
    index: usize,
    start: *mut u64,
    size: *mut u64,
    flags: *mut u32,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        let resource = device.resource(kind, index).ok_or(Error::NotFound)?;
        // SAFETY: the ABI requires writable output pointers or null.
        unsafe {
            write_out(start, resource.start);
            write_out(size, resource.size);
            write_out(flags, resource.flags);
        }
        Ok(())
    })())
}

/// Looks up a resource by kind and name and writes the selected metadata.
unsafe extern "C" fn shim_device_resource_named(
    handle: *const c_void,
    kind: u32,
    name: *const c_char,
    start: *mut u64,
    size: *mut u64,
    flags: *mut u32,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        // SAFETY: the ABI requires a NUL-terminated resource name.
        let name = unsafe { borrow_str(name) }?;
        let resource = device.resource_named(kind, name).ok_or(Error::NotFound)?;
        // SAFETY: the caller supplies writable output slots or null.
        unsafe {
            write_out(start, resource.start);
            write_out(size, resource.size);
            write_out(flags, resource.flags);
        }
        Ok(())
    })())
}

/// Writes the firmware kind and opaque firmware node token.
unsafe extern "C" fn shim_device_fwnode(
    handle: *const c_void,
    kind: *mut u32,
    token: *mut u64,
) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(handle)?;
        let node = device.fwnode().ok_or(Error::NotFound)?;
        // SAFETY: the ABI requires writable output pointers or null.
        unsafe {
            write_out(kind, node.kind);
            write_out(token, node.token);
        }
        Ok(())
    })())
}

// --- Buses and drivers ------------------------------------------------------

/// Publishes a named bus after validating the callback record's declared size.
unsafe extern "C" fn shim_bus_register(
    module: *const c_void,
    name: *const c_char,
    registration: *const BusRegistration,
    out: *mut *const c_void,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        if registration.is_null() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the ABI requires a readable registration record.
        let registration = unsafe { &*registration };
        if (registration.size as usize) < size_of::<BusRegistration>() {
            return Err(Error::InvalidArgument);
        }
        let ops = BusOps {
            match_device: registration.match_device,
            prepare: registration.prepare,
            cleanup: registration.cleanup,
            context: registration.context,
        };
        // SAFETY: the module contract requires these callbacks to stay
        // executable until the bus is unregistered.
        let bus = unsafe { bus::register(owner.as_ref(), name, ops) }?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&bus)) };
        Ok(())
    })())
}

/// Requests withdrawal of a registered bus through its live identity.
unsafe extern "C" fn shim_bus_unregister(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let bus = object::<Bus>(handle)?;
        bus::unregister(&bus)
    })())
}

/// Looks up a bus by name and writes its framework identity.
unsafe extern "C" fn shim_bus_find(name: *const c_char, out: *mut *const c_void) -> i32 {
    status((|| -> Result<()> {
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let bus = bus::find(name)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&bus)) };
        Ok(())
    })())
}

/// Installs the persistent DMA operation table for a bus.
unsafe extern "C" fn shim_bus_set_dma_ops(handle: *const c_void, ops: *const dma::DmaOps) -> i32 {
    status((|| -> Result<()> {
        let bus = object::<Bus>(handle)?;
        // SAFETY: the module contract requires the table to stay valid until
        // the bus is unregistered.
        unsafe { bus.set_dma_ops(ops.cast()) }
    })())
}

/// Copies the supported registration prefix and match entries before offering the driver to
/// devices.
unsafe extern "C" fn shim_driver_register(
    module: *const c_void,
    definition: *const DriverDef,
    out: *mut *const c_void,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        if definition.is_null() {
            return Err(Error::InvalidArgument);
        }
        // Read only the declared, complete prefix. Legacy ABI v2 records end
        // at byte 80. Avoid constructing a reference beyond that readable extent.
        // SAFETY: size is the first mandatory field of a readable ABI record.
        let declared = unsafe { definition.cast::<u32>().read() } as usize;
        if declared < 80 {
            return Err(Error::InvalidArgument);
        }
        let extent = if declared >= size_of::<DriverDef>() {
            size_of::<DriverDef>()
        } else {
            80
        };
        let mut copied = core::mem::MaybeUninit::<DriverDef>::zeroed();
        // SAFETY: extent includes only complete fields in the declared record.
        // zero initializes the optional callback in older registrations.
        let definition = unsafe {
            core::ptr::copy_nonoverlapping(
                definition.cast::<u8>(),
                copied.as_mut_ptr().cast::<u8>(),
                extent,
            );
            copied.assume_init()
        };
        if definition.remove.is_some() && definition.try_remove.is_some() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(definition.name) }?;
        let probe = definition.probe.ok_or(Error::InvalidArgument)?;
        // SAFETY: the ABI requires `match_count` readable entries.
        let entries = unsafe { borrow_slice(definition.matches, definition.match_count) }?;

        let mut matches = Vec::with_capacity(entries.len());
        for entry in entries {
            // SAFETY: the ABI requires NUL-terminated strings or null.
            let key = unsafe { borrow_opt_str(entry.key) }?;
            // SAFETY: as above.
            let value = unsafe { borrow_opt_str(entry.value) }?;
            matches.push(MatchEntry {
                kind: entry.kind,
                flags: entry.flags,
                key: key.map(|text| alloc::string::String::from(text).into()),
                value: value.map(|text| alloc::string::String::from(text).into()),
                id0: entry.id0,
                mask0: entry.mask0,
                id1: entry.id1,
                mask1: entry.mask1,
                data: entry.data,
                score: entry.score,
            });
        }

        let bus = optional_object::<Bus>(definition.bus)?;
        let registration: Registration = driver::registration(
            name,
            bus,
            definition.priority,
            matches,
            DriverOps {
                probe,
                remove: definition.remove,
                try_remove: definition.try_remove,
                context: definition.context,
            },
        )?;
        // SAFETY: the module contract requires these callbacks to stay
        // executable until the driver is unregistered.
        let driver = unsafe { driver::register(owner.as_ref(), registration) }?;
        // SAFETY: the ABI requires a writable output pointer or null.
        unsafe { write_out(out, obj::handle(&driver)) };
        Ok(())
    })())
}

/// Withdraws a driver and requests removal of its active bindings.
unsafe extern "C" fn shim_driver_unregister(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let driver = object::<Driver>(handle)?;
        driver::unregister(&driver)
    })())
}

// --- Interfaces -------------------------------------------------------------

/// Publishes a versioned operation table on a device or at global scope.
#[allow(clippy::too_many_arguments)]
unsafe extern "C" fn shim_iface_publish(
    module: *const c_void,
    device: *const c_void,
    name: *const c_char,
    version: u32,
    flags: u32,
    ops: *const c_void,
    ops_size: usize,
    context: *mut c_void,
    out: *mut *const c_void,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let publication = Publication {
            name: alloc::string::String::from(name).into(),
            version,
            flags,
            ops,
            ops_size,
            context,
        };
        let interface = match optional_object::<Device>(device)? {
            // SAFETY: the module contract requires the operation table to stay
            // valid until the interface is withdrawn.
            Some(device) => unsafe { iface::publish_device(owner.as_ref(), &device, publication) }?,
            // SAFETY: the same operation-table lifetime contract applies to a
            // global interface.
            None => unsafe { iface::publish_global(owner.as_ref(), publication) }?,
        };
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&interface)) };
        Ok(())
    })())
}

/// Requests withdrawal of an interface and reports any outstanding consumers.
unsafe extern "C" fn shim_iface_withdraw(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let interface = object::<Interface>(handle)?;
        iface::withdraw(&interface)
    })())
}

/// Retains a compatible interface from the selected scope and returns its table and context.
#[allow(clippy::too_many_arguments)]
unsafe extern "C" fn shim_iface_bind(
    module: *const c_void,
    device: *const c_void,
    bind_scope: u32,
    name: *const c_char,
    min_version: u32,
    binding: *mut *mut c_void,
    ops: *mut *mut c_void,
    context: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        let consumer = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let reference = match bind_scope {
            scope::GLOBAL => iface::bind_global(consumer.as_ref(), name, min_version)?,
            scope::DEVICE => {
                let device = object::<Device>(device)?;
                iface::bind_device(consumer.as_ref(), &device, name, min_version)?
            }
            scope::ANCESTOR => {
                let device = object::<Device>(device)?;
                iface::bind_ancestor(consumer.as_ref(), &device, name, min_version)?
            }
            _ => return Err(Error::InvalidArgument),
        };
        let (table, call_context) = reference.ops();
        let boxed = alloc::boxed::Box::new(reference);
        // SAFETY: the ABI requires writable output pointers or null.
        unsafe {
            write_out(ops, table.cast_mut());
            write_out(context, call_context);
            write_out(binding, alloc::boxed::Box::into_raw(boxed).cast::<c_void>());
        }
        Ok(())
    })())
}

/// Selects a global interface within an inclusive version range and returns binding metadata.
unsafe extern "C" fn shim_iface_bind_global(
    module: *const c_void,
    name: *const c_char,
    min_version: u32,
    max_version: u32,
    binding: *mut *mut c_void,
    info: *mut InterfaceBindingInfo,
) -> i32 {
    status((|| -> Result<()> {
        if binding.is_null() || info.is_null() {
            return Err(Error::InvalidArgument);
        }
        let consumer = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated name.
        let name = unsafe { borrow_str(name) }?;
        let reference =
            iface::bind_global_range(consumer.as_ref(), name, min_version, max_version)?;
        let interface = reference.interface();
        let metadata = InterfaceBindingInfo {
            ops: interface.ops(),
            context: interface.context(),
            ops_size: interface.ops_size(),
            version: interface.version(),
            flags: interface.flags(),
        };
        let boxed = alloc::boxed::Box::new(reference);
        // SAFETY: the caller supplies writable output storage for both records.
        unsafe {
            info.write(metadata);
            binding.write(alloc::boxed::Box::into_raw(boxed).cast());
        }
        Ok(())
    })())
}

/// Consumes a binding and releases its retained provider.
unsafe extern "C" fn shim_iface_unbind(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    // SAFETY: the handle came from `shim_iface_bind` and is consumed here.
    drop(unsafe { alloc::boxed::Box::from_raw(handle.cast::<InterfaceRef>()) });
}

/// Reports whether the named interface has a compatible provider.
unsafe extern "C" fn shim_iface_available(name: *const c_char, min_version: u32) -> i32 {
    // SAFETY: the ABI requires a NUL-terminated string.
    let Ok(name) = (unsafe { borrow_str(name) }) else {
        return 0;
    };
    i32::from(iface::available(name, min_version))
}

/// Counts published providers that meet the minimum interface version.
unsafe extern "C" fn shim_iface_count(name: *const c_char, min_version: u32) -> usize {
    // SAFETY: the ABI requires a NUL-terminated string.
    let Ok(name) = (unsafe { borrow_str(name) }) else {
        return 0;
    };
    iface::enumerate(name, min_version).map_or(0, |entries| entries.len())
}

/// Returns the indexed compatible interface identity without creating a binding.
unsafe extern "C" fn shim_iface_provider(
    name: *const c_char,
    min_version: u32,
    index: usize,
) -> *const c_void {
    // SAFETY: the ABI requires a NUL-terminated string.
    let Ok(name) = (unsafe { borrow_str(name) }) else {
        return core::ptr::null();
    };
    let Ok(entries) = iface::enumerate(name, min_version) else {
        return core::ptr::null();
    };
    match entries.get(index) {
        Some(interface) => obj::handle(interface),
        None => core::ptr::null(),
    }
}

/// Requests a rescan of devices whose probes were deferred.
unsafe extern "C" fn shim_probe_retrigger() {
    probe::retrigger();
}

// --- Interrupts -------------------------------------------------------------

/// Validates and registers an interrupt controller callback table and its line count.
unsafe extern "C" fn shim_irq_domain_register(
    module: *const c_void,
    name: *const c_char,
    flags: u32,
    hwirq_count: u32,
    registration: *const DomainRegistration,
    out: *mut *const c_void,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        if registration.is_null() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the ABI requires a readable registration record.
        let registration = unsafe { &*registration };
        if (registration.size as usize) < size_of::<DomainRegistration>() {
            return Err(Error::InvalidArgument);
        }
        let ops = DomainOps {
            translate: registration.translate,
            setup: registration.setup,
            teardown: registration.teardown,
            mask: registration.mask,
            unmask: registration.unmask,
            eoi: registration.eoi,
            set_affinity: registration.set_affinity,
            claim: registration.claim,
            #[cfg(target_arch = "riscv64")]
            complete: registration.complete,
            compose_message: registration.compose_message,
            context: registration.context,
        };
        // SAFETY: the module contract requires these callbacks to stay
        // executable until the domain is unregistered.
        let domain =
            unsafe { irq::register_domain(owner.as_ref(), name, flags, hwirq_count, ops) }?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&domain)) };
        Ok(())
    })())
}

/// Requests withdrawal of the interrupt controller represented by the handle.
unsafe extern "C" fn shim_irq_domain_unregister(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let domain = object::<IrqDomain>(handle)?;
        irq::unregister_domain(&domain)
    })())
}

/// Creates a domain mapping and writes the resulting virtual interrupt number.
unsafe extern "C" fn shim_irq_map(
    domain: *const c_void,
    hwirq: u64,
    flags: u32,
    out: *mut u32,
) -> i32 {
    status((|| -> Result<()> {
        let domain = object::<IrqDomain>(domain)?;
        let virq = irq::create_mapping(&domain, hwirq, flags)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, virq) };
        Ok(())
    })())
}

/// Requests retirement of the mapping for a controller hardware line.
unsafe extern "C" fn shim_irq_unmap(domain: *const c_void, hwirq: u64) -> i32 {
    status((|| -> Result<()> {
        let domain = object::<IrqDomain>(domain)?;
        irq::destroy_mapping(&domain, hwirq)
    })())
}

/// Resolves the indexed firmware interrupt of a device to a virtual interrupt number.
unsafe extern "C" fn shim_irq_of_device(device: *const c_void, index: usize, out: *mut u32) -> i32 {
    status((|| -> Result<()> {
        let device = object::<Device>(device)?;
        let virq = irq::device_virq(&device, index)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, virq) };
        Ok(())
    })())
}

/// Registers a primary handler and optional deferred callback and returns an action receipt.
#[allow(clippy::too_many_arguments)]
unsafe extern "C" fn shim_irq_request(
    module: *const c_void,
    device: *const c_void,
    virq: u32,
    name: *const c_char,
    flags: u32,
    handler: Option<HandlerFn>,
    thread: Option<ThreadFn>,
    context: *mut c_void,
    out: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let owner = module_ref(module)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        let device = optional_object::<Device>(device)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let handler = handler.ok_or(Error::InvalidArgument)?;
        // SAFETY: the module contract requires these callbacks to stay
        // executable until the interrupt is released.
        let action = unsafe {
            irq::request(
                owner.as_ref(),
                device.as_ref(),
                virq,
                name,
                flags,
                handler,
                thread,
                context,
            )
        }?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, receipt(owner.as_ref(), action)) };
        Ok(())
    })())
}

/// Consumes the action receipt and releases the registered interrupt handler.
unsafe extern "C" fn shim_irq_release(handle: *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let action = claim_receipt::<IrqAction>(handle)?;
        irq::release(&action)
    })())
}

/// Disables delivery for the mapped interrupt.
unsafe extern "C" fn shim_irq_mask(virq: u32) -> i32 {
    status(irq::mask(virq))
}

/// Enables delivery for the mapped interrupt.
unsafe extern "C" fn shim_irq_unmask(virq: u32) -> i32 {
    status(irq::unmask(virq))
}

/// Requests routing of a mapped interrupt to the given kernel CPU index.
unsafe extern "C" fn shim_irq_set_affinity(virq: u32, cpu: u32) -> i32 {
    status(irq::set_affinity(virq, cpu))
}

/// Allocates an architecture interrupt vector for the given virtual interrupt.
unsafe extern "C" fn shim_irq_alloc_vector(virq: u32, out: *mut u32) -> i32 {
    status((|| -> Result<()> {
        let vector = irq::allocate_vector(virq)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, vector) };
        Ok(())
    })())
}

/// Returns an architecture interrupt vector to the allocator.
unsafe extern "C" fn shim_irq_free_vector(vector: u32) -> i32 {
    status(irq::free_vector(vector))
}

/// Writes the controller address and payload needed to raise the selected interrupt.
unsafe extern "C" fn shim_irq_compose_message(
    domain: *const c_void,
    hwirq: u64,
    address: *mut u64,
    data: *mut u32,
) -> i32 {
    status((|| -> Result<()> {
        let domain = object::<IrqDomain>(domain)?;
        let (message_address, message_data) = domain.compose_message(hwirq)?;
        // SAFETY: the ABI requires writable output pointers or null.
        unsafe {
            write_out(address, message_address);
            write_out(data, message_data);
        }
        Ok(())
    })())
}

// --- Register windows, ports, and DMA ---------------------------------------

/// Maps a physical register range and writes its virtual window and unmap receipt.
unsafe extern "C" fn shim_mmio_map(
    module: *const c_void,
    physical: u64,
    length: usize,
    flags: u32,
    out: *mut MmioWindow,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let mapping = mmio::map(owner.as_ref(), physical, length, flags)?;
        let window = MmioWindow {
            base: mapping.address().as_mut_ptr::<c_void>(),
            length: mapping.len(),
            token: receipt(owner.as_ref(), mapping),
        };
        // SAFETY: the ABI requires a writable output record.
        unsafe { out.write(window) };
        Ok(())
    })())
}

/// Consumes the mapping receipt and clears the caller's window record.
unsafe extern "C" fn shim_mmio_unmap(window: *mut MmioWindow) -> i32 {
    status((|| -> Result<()> {
        if window.is_null() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the ABI requires a readable and writable window record.
        let token = unsafe { (*window).token };
        let mapping = claim_receipt::<Mapping>(token)?;
        let result = mmio::unmap(&mapping);
        // SAFETY: as above.
        unsafe {
            (*window).base = core::ptr::null_mut();
            (*window).length = 0;
            (*window).token = core::ptr::null_mut();
        }
        result
    })())
}

/// Returns the kernel's direct mapping for an eligible physical address.
unsafe extern "C" fn shim_mmio_direct(physical: u64, out: *mut *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let address = mmio::direct_map(physical)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, address.as_mut_ptr::<c_void>()) };
        Ok(())
    })())
}

/// Allocates coherent DMA storage and writes its CPU address, device address, and receipt.
unsafe extern "C" fn shim_dma_alloc(
    module: *const c_void,
    device: *const c_void,
    size: usize,
    align: usize,
    flags: u32,
    out: *mut DmaWindow,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        let device = optional_object::<Device>(device)?;
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let buffer = dma::alloc_coherent(owner.as_ref(), device.as_ref(), size, align, flags)?;
        let window = DmaWindow {
            cpu: buffer.address().as_mut_ptr::<c_void>(),
            device: buffer.device_address(),
            length: buffer.len(),
            token: receipt(owner.as_ref(), buffer),
        };
        // SAFETY: the ABI requires a writable output record.
        unsafe { out.write(window) };
        Ok(())
    })())
}

/// Consumes a coherent allocation and clears the caller's DMA window.
unsafe extern "C" fn shim_dma_free(window: *mut DmaWindow) -> i32 {
    status((|| -> Result<()> {
        if window.is_null() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the ABI requires a readable and writable window record.
        let token = unsafe { (*window).token };
        let buffer = claim_receipt::<DmaBuffer>(token)?;
        let result = dma::free_coherent(&buffer);
        // SAFETY: as above.
        unsafe {
            (*window).cpu = core::ptr::null_mut();
            (*window).device = 0;
            (*window).length = 0;
            (*window).token = core::ptr::null_mut();
        }
        result
    })())
}

/// Translates a CPU buffer into a streaming DMA address for the requested direction.
unsafe extern "C" fn shim_dma_map(
    device: *const c_void,
    address: *mut c_void,
    size: usize,
    direction: u32,
    out: *mut u64,
) -> i32 {
    status((|| -> Result<()> {
        let device = optional_object::<Device>(device)?;
        let bus_address = dma::map_single(
            device.as_ref(),
            VirtAddr::from_ptr(address.cast_const()),
            size,
            direction,
        )?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, bus_address) };
        Ok(())
    })())
}

/// Ends the streaming mapping using its device address, length, and direction.
unsafe extern "C" fn shim_dma_unmap(
    device: *const c_void,
    address: u64,
    size: usize,
    direction: u32,
) {
    let device = optional_object::<Device>(device).ok().flatten();
    dma::unmap_single(device.as_ref(), address, size, direction);
}

/// Orders CPU accesses to DMA memory with a fence on the supported targets.
unsafe extern "C" fn shim_dma_sync(address: *mut c_void, size: usize, direction: u32) {
    dma::sync(VirtAddr::from_ptr(address.cast_const()), size, direction);
}

// --- Deferred work, timers, and events --------------------------------------

/// Creates a named work queue and publishes its module-owned receipt.
unsafe extern "C" fn shim_work_create(
    module: *const c_void,
    name: *const c_char,
    out: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let owner = module_ref(module)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let queue = work::create_queue(owner.as_ref(), name)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, receipt(owner.as_ref(), queue)) };
        Ok(())
    })())
}

/// Submits one callback and its arguments to a live work queue.
unsafe extern "C" fn shim_work_queue(
    handle: *mut c_void,
    callback: Option<WorkFn>,
    context: *mut c_void,
    argument: u64,
) -> i32 {
    status((|| -> Result<()> {
        let queue = borrow_receipt::<WorkQueue>(handle)?;
        let callback = callback.ok_or(Error::InvalidArgument)?;
        // SAFETY: the module contract requires the callback to stay executable
        // until the queue is destroyed.
        unsafe { work::queue_work(&queue, callback, context, argument) }
    })())
}

/// Waits for accepted work on this queue while retaining the queue.
unsafe extern "C" fn shim_work_flush(handle: *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let queue = borrow_receipt::<WorkQueue>(handle)?;
        work::flush_queue(&queue);
        Ok(())
    })())
}

/// Consumes the work queue receipt and requests its shutdown.
unsafe extern "C" fn shim_work_destroy(handle: *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let queue = claim_receipt::<WorkQueue>(handle)?;
        work::destroy_queue(&queue)
    })())
}

/// Registers a timer with a callback, context, and argument retained until destruction.
unsafe extern "C" fn shim_timer_create(
    module: *const c_void,
    callback: Option<WorkFn>,
    context: *mut c_void,
    argument: u64,
    out: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let owner = module_ref(module)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        let callback = callback.ok_or(Error::InvalidArgument)?;
        // SAFETY: the module contract requires the callback to stay executable
        // until the timer is destroyed.
        let timer = unsafe { work::create_timer(owner.as_ref(), callback, context, argument) }?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, obj::handle(&timer).cast_mut()) };
        Ok(())
    })())
}

/// Arms or rearms a timer with an initial delay and an optional repeat period.
unsafe extern "C" fn shim_timer_arm(handle: *mut c_void, delay_ns: u64, period_ns: u64) -> i32 {
    status(
        obj::with::<Timer, _>(handle, |timer| work::arm_timer(timer, delay_ns, period_ns))
            .and_then(|result| result),
    )
}

/// Cancels future firings of the timer without destroying its handle.
unsafe extern "C" fn shim_timer_cancel(handle: *mut c_void) -> i32 {
    status(obj::with::<Timer, _>(handle, work::cancel_timer))
}

/// Withdraws the timer and releases its registered resources.
unsafe extern "C" fn shim_timer_destroy(handle: *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let timer = object::<Timer>(handle)?;
        work::destroy_timer(&timer)
    })())
}

/// Allocates an event and returns its opaque integer identity.
unsafe extern "C" fn shim_event_create(module: *const c_void, out: *mut usize) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        let event = super::events::create(owner.as_ref())?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, event) };
        Ok(())
    })())
}

/// Revokes the event identity and wakes waiters that already retained it.
unsafe extern "C" fn shim_event_destroy(handle: usize) -> i32 {
    status(super::events::destroy(handle))
}

/// Waits for a live event while retaining its storage for the whole wait.
unsafe extern "C" fn shim_event_wait(handle: usize) -> i32 {
    status(super::events::with(handle, |event| {
        event.wait();
        Ok(())
    }))
}

/// Sets the event level and wakes waiters from either thread or interrupt context.
unsafe extern "C" fn shim_event_signal(handle: usize) -> i32 {
    status(super::events::notify(handle, true))
}

/// Clears the event level from either thread or interrupt context.
unsafe extern "C" fn shim_event_reset(handle: usize) -> i32 {
    status(super::events::notify(handle, false))
}

/// Retains a bounded set of events and writes the index that satisfied the wait.
unsafe extern "C" fn shim_event_wait_any(
    handles: *const usize,
    count: usize,
    out: *mut usize,
) -> i32 {
    /// Largest accepted event array for one ABI wait.
    const MAX_EVENTS: usize = 64;

    status((|| -> Result<()> {
        if count == 0 || count > MAX_EVENTS {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the ABI requires `count` readable event handles.
        let handles = unsafe { borrow_slice(handles, count) }?;
        let mut events = Vec::with_capacity(handles.len());
        for handle in handles {
            events.push(super::events::resolve(*handle).ok_or(Error::InvalidArgument)?);
        }
        let references: Vec<_> = events.iter().map(Arc::as_ref).collect();
        let winner = Event::wait_any(&references);
        // SAFETY: the ABI requires a writable output pointer or null.
        unsafe { write_out(out, winner) };
        Ok(())
    })())
}

/// Waits for an event up to the requested duration and writes whether it fired.
unsafe extern "C" fn shim_event_wait_timeout(
    handle: usize,
    nanoseconds: u64,
    out_signalled: *mut u8,
) -> i32 {
    status(super::events::with(handle, |event| {
        let signalled = clock::wait_timeout(event, core::time::Duration::from_nanos(nanoseconds));
        // SAFETY: the ABI requires a writable output pointer or null.
        unsafe { write_out(out_signalled, u8::from(signalled)) };
        Ok(())
    }))
}

/// A one-shot driver callback and the completion event used by its joiner.
struct AbiWorker {
    /// Function executed once on the kernel worker thread.
    callback: unsafe extern "C" fn(*mut c_void),
    /// Opaque argument supplied by the module before spawning the worker.
    context: *mut c_void,
    /// Signalled after the callback finishes and the worker releases its module lease.
    finished: Event,
}

// SAFETY: the worker invokes its raw callback on exactly one kernel thread.
// The callback provider is responsible for synchronizing its context.
unsafe impl Send for AbiWorker {}
// SAFETY: only the immutable callback/context and thread-safe completion event
// are shared with the joining thread.
unsafe impl Sync for AbiWorker {}

/// Starts a kernel thread for one module callback and returns a join receipt.
unsafe extern "C" fn shim_worker_spawn(
    owner: *const c_void,
    callback: Option<unsafe extern "C" fn(*mut c_void)>,
    context: *mut c_void,
    out: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let callback = callback.ok_or(Error::InvalidArgument)?;
        let owner = module_ref(owner)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        let lease = module::lease_owner(owner.as_ref())?;
        let worker = Arc::new(AbiWorker {
            callback,
            context,
            finished: Event::new(),
        });
        let task = worker.clone();
        crate::sys::sched::run(move || {
            // SAFETY: the callback remains executable while the worker's
            // module lease is held, and its context follows the spawn ABI.
            unsafe { (task.callback)(task.context) };
            drop(lease);
            task.finished.signal();
        });
        // SAFETY: the ABI requires writable output storage or null.
        unsafe { write_out(out, receipt(owner.as_ref(), worker)) };
        Ok(())
    })())
}

/// Consumes the worker receipt and waits for the callback to finish.
unsafe extern "C" fn shim_worker_join(handle: *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let worker = claim_receipt::<AbiWorker>(handle)?;
        worker.finished.wait();
        Ok(())
    })())
}

// --- Time, entropy, and topology --------------------------------------------

/// Returns the kernel's monotonic time in nanoseconds.
unsafe extern "C" fn shim_time_monotonic() -> u64 {
    clock::monotonic_ns()
}

/// Busy-waits for a duration without putting the calling thread to sleep.
unsafe extern "C" fn shim_time_delay(nanoseconds: u64) {
    clock::delay(core::time::Duration::from_nanos(nanoseconds));
}

/// Sleeps the calling thread for the requested duration.
unsafe extern "C" fn shim_time_sleep(nanoseconds: u64) {
    clock::sleep(core::time::Duration::from_nanos(nanoseconds));
}

/// Fills the caller's buffer with bytes from the kernel random generator.
unsafe extern "C" fn shim_random_fill(buffer: *mut u8, length: usize) {
    if buffer.is_null() || length == 0 {
        return;
    }
    // SAFETY: the ABI requires `length` writable bytes.
    let slice = unsafe { core::slice::from_raw_parts_mut(buffer, length) };
    random::fill_bytes(slice);
}

/// Mixes caller-supplied bytes into the kernel entropy pool.
unsafe extern "C" fn shim_random_mix(buffer: *const u8, length: usize) {
    if buffer.is_null() || length == 0 {
        return;
    }
    // SAFETY: the ABI requires `length` readable bytes.
    let slice = unsafe { core::slice::from_raw_parts(buffer, length) };
    random::mix_bytes(slice);
}

/// Returns the number of CPUs known to the kernel.
unsafe extern "C" fn shim_cpu_count() -> u32 {
    smp::cpu_count() as u32
}

/// Returns the kernel CPU index or zero before CPU-local state is available.
unsafe extern "C" fn shim_cpu_current() -> u32 {
    crate::arch::thiscpu_opt().map_or(0, |cpu| cpu.id as u32)
}

/// Translates a kernel CPU index to its platform identifier.
unsafe extern "C" fn shim_cpu_platform_id(cpu: u32, out: *mut u64) -> i32 {
    status((|| -> Result<()> {
        let id = smp::platform_id(cpu as usize).ok_or(Error::NotFound)?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, id) };
        Ok(())
    })())
}

/// Reports whether the caller is executing in interrupt context.
unsafe extern "C" fn shim_in_interrupt() -> i32 {
    i32::from(smp::in_interrupt_context())
}

// --- Firmware ---------------------------------------------------------------

/// Copies the boot ACPI root pointer data on x86-64 when available.
unsafe extern "C" fn shim_firmware_acpi(
    buffer: *mut u8,
    capacity: usize,
    written: *mut usize,
) -> i32 {
    #[cfg(target_arch = "x86_64")]
    let result: Result<()> = crate::sys::firmware::acpi_rsdp()
        .ok_or(Error::NotFound)
        .and_then(|data| {
            // SAFETY: the ABI requires `capacity` writable bytes.
            unsafe { copy_out(data, buffer, capacity, written) }
        });
    #[cfg(not(target_arch = "x86_64"))]
    let result: Result<()> = {
        let _ = (buffer, capacity, written);
        Err(Error::NotFound)
    };
    status(result)
}

/// Copies the boot device-tree blob on RISC-V when available.
unsafe extern "C" fn shim_firmware_devicetree(
    buffer: *mut u8,
    capacity: usize,
    written: *mut usize,
) -> i32 {
    #[cfg(target_arch = "riscv64")]
    let result: Result<()> = crate::sys::firmware::dtb()
        .ok_or(Error::NotFound)
        .and_then(|data| {
            // SAFETY: the ABI requires `capacity` writable bytes.
            unsafe { copy_out(data, buffer, capacity, written) }
        });
    #[cfg(not(target_arch = "riscv64"))]
    let result: Result<()> = {
        let _ = (buffer, capacity, written);
        Err(Error::NotFound)
    };
    status(result)
}

// --- Device nodes and terminals ---------------------------------------------

/// Writes the root directory identity of the native device filesystem.
unsafe extern "C" fn shim_devfs_root(out: *mut u64) -> i32 {
    status((|| -> Result<()> {
        let root = devfs::global()?.root_id();
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, root.get()) };
        Ok(())
    })())
}

/// Creates a module-owned directory under an existing devfs directory.
unsafe extern "C" fn shim_devfs_mkdir(
    module: *const c_void,
    parent: u64,
    name: *const c_char,
    mode: u16,
    out: *mut u64,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        let node = devfs::global()?.create_dir(
            module::devfs_owner(owner.as_ref()),
            DevNodeId::from_raw(parent),
            name.as_bytes(),
            mode,
        )?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, node.get()) };
        Ok(())
    })())
}

/// Publishes a character device from a readable callback table and module owner.
#[allow(clippy::too_many_arguments)]
unsafe extern "C" fn shim_devfs_create(
    module: *const c_void,
    parent: u64,
    name: *const c_char,
    node_kind: u32,
    mode: u16,
    ops: *const NodeOps,
    out: *mut u64,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        if node_kind != node::CHARACTER {
            // Block endpoints are owned by the native block layer. Allowing a
            // module to publish one here would bypass geometry, partitions and
            // mount lifetime checks.
            return Err(Error::WrongKind);
        }
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        // SAFETY: the ABI requires a readable size-prefixed operation table
        // and keeps its callbacks executable until the node is removed.
        let node = unsafe {
            node::publish(
                owner.as_ref(),
                DevNodeId::from_raw(parent),
                name.as_bytes(),
                mode,
                ops,
            )
        }?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, node.get()) };
        Ok(())
    })())
}

/// Removes a devfs node after checking that it belongs to the specified owner.
unsafe extern "C" fn shim_devfs_remove(module: *const c_void, node: u64) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?;
        Ok(devfs::global()?.remove_node(
            module::devfs_owner(owner.as_ref()),
            DevNodeId::from_raw(node),
        )?)
    })())
}

/// Walks path components from the devfs root and returns the final node identity.
unsafe extern "C" fn shim_devfs_lookup(path: *const c_char, out: *mut u64) -> i32 {
    status((|| -> Result<()> {
        // SAFETY: the ABI requires a NUL-terminated string.
        let path = unsafe { borrow_str(path) }?;
        let devfs = devfs::global()?;
        let mut node = devfs.root_id();
        for component in path.split('/').filter(|part| !part.is_empty()) {
            node = devfs.lookup_child(node, component.as_bytes())?;
        }
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, node.get()) };
        Ok(())
    })())
}

// --- Block devices ---------------------------------------------------------

/// Registers a module-backed whole disk using a copied block operation table.
unsafe extern "C" fn shim_block_register(
    module: *const c_void,
    name: *const c_char,
    operations: *const BlockOps,
    out: *mut *const c_void,
) -> i32 {
    status((|| -> Result<()> {
        let owner = module_ref(module)?.ok_or(Error::PermissionDenied)?;
        // SAFETY: the ABI requires a NUL-terminated name.
        let name = unsafe { borrow_str(name) }?;
        // SAFETY: the ABI requires a readable size-prefixed operation table.
        let (operations, identity) = unsafe { block::copy_registration(operations) }?;
        let device = block::register_module(owner, name, operations, identity)?;
        // SAFETY: the ABI requires writable output storage.
        unsafe { write_out(out, obj::handle(&device)) };
        Ok(())
    })())
}

/// Requests retirement of the disk and its child partitions.
unsafe extern "C" fn shim_block_unregister(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let device = object::<BlockDevice>(handle)?;
        block::unregister(&device)
    })())
}

/// Requests the initial partition scan of a registered whole disk.
unsafe extern "C" fn shim_block_rescan(handle: *const c_void) -> i32 {
    status((|| -> Result<()> {
        let device = object::<BlockDevice>(handle)?;
        block::rescan(&device)
    })())
}

/// Copies a console callback table, publishes a terminal, and returns its receipt.
#[allow(clippy::too_many_arguments)]
unsafe extern "C" fn shim_tty_register(
    module: *const c_void,
    parent: u64,
    name: *const c_char,
    mode: u16,
    baud: u32,
    ops: *const ConsoleOps,
    out: *mut *mut c_void,
) -> i32 {
    status((|| -> Result<()> {
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let owner = module_ref(module)?;
        let _owner = module::pin_owner(owner.as_ref(), false)?;
        // SAFETY: the ABI requires a NUL-terminated string.
        let name = unsafe { borrow_str(name) }?;
        if name.is_empty() {
            return Err(Error::InvalidArgument);
        }
        if ops.is_null() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: the size prefix proves the full table is readable. Copying
        // it avoids retaining a reference into module data.
        if unsafe { (*ops).size as usize } < core::mem::size_of::<ConsoleOps>() {
            return Err(Error::InvalidArgument);
        }
        // SAFETY: validated immediately above.
        let table = unsafe { core::ptr::read(ops) };
        // SAFETY: callback code remains executable while the terminal receipt
        // pins its owning hardware module.
        let terminal = unsafe {
            console::register(
                owner.as_ref(),
                DevNodeId::from_raw(parent),
                name,
                mode,
                baud,
                table,
            )
        }?;
        // SAFETY: the ABI requires a writable output pointer.
        unsafe { write_out(out, receipt(owner.as_ref(), terminal)) };
        Ok(())
    })())
}

/// Removes the terminal and consumes its receipt after successful removal.
unsafe extern "C" fn shim_tty_unregister(handle: *mut c_void) -> i32 {
    status((|| -> Result<()> {
        let terminal = borrow_receipt::<console::Terminal>(handle)?;
        console::unregister(&terminal)?;
        // Keep the receipt on a busy unregister so the caller can retry.
        drop(claim_receipt::<console::Terminal>(handle)?);
        Ok(())
    })())
}

// --- Kernel log -------------------------------------------------------------

/// Returns the maximum severity level currently retained in the log.
unsafe extern "C" fn shim_klog_level() -> u32 {
    klog::record_level().as_raw().into()
}

/// Updates the kernel log recording threshold and returns its previous level.
unsafe extern "C" fn shim_klog_set_level(level: u32) -> u32 {
    klog::set_record_level(clamp_level(level)).as_raw().into()
}

/// Returns the current kernel console log threshold.
unsafe extern "C" fn shim_klog_console_level() -> u32 {
    klog::console_level().as_raw().into()
}

/// Updates the kernel console threshold and returns its previous level.
unsafe extern "C" fn shim_klog_set_console_level(level: u32) -> u32 {
    klog::set_console_level(clamp_level(level)).as_raw().into()
}

/// Converts a severity supplied by a driver, saturating at the least severe
/// level rather than rejecting the call.
fn clamp_level(level: u32) -> klog::Level {
    klog::Level::from_raw(level.min(u32::from(klog::Level::Trace.as_raw())) as u8)
}

// --- Sleepable mutexes ------------------------------------------------------

/// Creates a sleepable mutex receipt for the specified owner.
unsafe extern "C" fn shim_mutex_create(owner: *const c_void, out: *mut usize) -> i32 {
    status((|| -> Result<()> {
        if out.is_null() {
            return Err(Error::InvalidArgument);
        }
        let owner = module_ref(owner)?;
        let id = super::mutexes::create(owner.as_ref())?;
        // SAFETY: the caller supplies writable output storage.
        unsafe { out.write(id) };
        Ok(())
    })())
}

/// Waits for exclusive ownership of the ABI mutex.
unsafe extern "C" fn shim_mutex_lock(id: usize) -> i32 {
    status(super::mutexes::acquire(id, true))
}

/// Attempts to acquire the ABI mutex without sleeping.
unsafe extern "C" fn shim_mutex_try_lock(id: usize) -> i32 {
    status(super::mutexes::acquire(id, false))
}

/// Releases the mutex on the thread that acquired it.
unsafe extern "C" fn shim_mutex_unlock(id: usize) -> i32 {
    status(super::mutexes::release(id))
}

/// Revokes an idle mutex receipt and reports busy for a held or contended lock.
unsafe extern "C" fn shim_mutex_destroy(id: usize) -> i32 {
    status(super::mutexes::destroy(id))
}
