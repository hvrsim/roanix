//! Process-wide UNIX identities.

use alloc::{sync::Arc, vec::Vec};

use crate::{
    mem::VirtAddr,
    syscall::{Errno, Result, current_process, map_memory_error},
};

pub(crate) const INVALID_ID: u32 = u32::MAX;
const MAX_GROUPS: usize = 65536;

#[derive(Clone, Copy, Eq, PartialEq)]
pub(crate) struct Ids {
    pub real: u32,
    pub effective: u32,
    pub saved: u32,
}

impl Ids {
    const ROOT: Self = Self {
        real: 0,
        effective: 0,
        saved: 0,
    };

    pub(crate) fn contains(self, id: u32) -> bool {
        [self.real, self.effective, self.saved].contains(&id)
    }

    fn set(&mut self, id: u32, privileged: bool) -> Result<()> {
        if id == INVALID_ID {
            return Err(Errno::Invalid);
        }
        if privileged {
            *self = Self {
                real: id,
                effective: id,
                saved: id,
            };
        } else if id == self.real || id == self.saved {
            self.effective = id;
        } else {
            return Err(Errno::Permission);
        }
        Ok(())
    }

    fn set_re(&mut self, real: u32, effective: u32, privileged: bool) -> Result<()> {
        if !privileged
            && ((real != INVALID_ID && real != self.real && real != self.effective)
                || (effective != INVALID_ID && !self.contains(effective)))
        {
            return Err(Errno::Permission);
        }
        let update_saved =
            real != INVALID_ID || (effective != INVALID_ID && effective != self.real);
        if real != INVALID_ID {
            self.real = real;
        }
        if effective != INVALID_ID {
            self.effective = effective;
        }
        if update_saved {
            self.saved = self.effective;
        }
        Ok(())
    }

    fn set_res(&mut self, real: u32, effective: u32, saved: u32, privileged: bool) -> Result<()> {
        if !privileged
            && [real, effective, saved]
                .into_iter()
                .any(|id| id != INVALID_ID && !self.contains(id))
        {
            return Err(Errno::Permission);
        }
        if real != INVALID_ID {
            self.real = real;
        }
        if effective != INVALID_ID {
            self.effective = effective;
        }
        if saved != INVALID_ID {
            self.saved = saved;
        }
        Ok(())
    }
}

#[derive(Clone)]
pub(crate) struct Credentials {
    pub users: Ids,
    pub groups: Ids,
    supplementary: Option<Arc<[u32]>>,
    pub inspectable: bool,
}

impl Credentials {
    pub const ROOT: Self = Self {
        users: Ids::ROOT,
        groups: Ids::ROOT,
        supplementary: None,
        inspectable: true,
    };

    pub fn is_root(&self) -> bool {
        self.users.effective == 0
    }

    pub fn supplementary(&self) -> &[u32] {
        self.supplementary.as_deref().unwrap_or(&[])
    }

    pub fn in_group(&self, gid: u32) -> bool {
        self.groups.effective == gid || self.supplementary().binary_search(&gid).is_ok()
    }

    pub fn use_real_ids(&mut self) {
        self.users.effective = self.users.real;
        self.groups.effective = self.groups.real;
    }

    pub fn may_inspect(&self, target: &Self) -> bool {
        self.is_root()
            || (target.inspectable
                && [
                    target.users.real,
                    target.users.effective,
                    target.users.saved,
                ] == [self.users.effective; 3]
                && [
                    target.groups.real,
                    target.groups.effective,
                    target.groups.saved,
                ] == [self.groups.effective; 3]
                && self.supplementary() == target.supplementary())
    }

    pub fn may_signal(&self, target: &Self) -> bool {
        self.is_root()
            || [self.users.real, self.users.effective]
                .into_iter()
                .any(|uid| uid == target.users.real || uid == target.users.saved)
    }
}

fn change_ids(which: u64, change: impl FnOnce(&mut Ids, bool) -> Result<()>) -> Result<u64> {
    let process = current_process()?;
    let mut credentials = process.credentials.lock();
    let privileged = credentials.is_root();
    let ids = match which {
        0 => &mut credentials.users,
        1 => &mut credentials.groups,
        _ => return Err(Errno::Invalid),
    };
    let previous = *ids;
    change(ids, privileged)?;
    if previous != *ids {
        credentials.inspectable = false;
    }
    Ok(0)
}

crate::syscall_handler! {
    syscall_process_get_ids(_frame, which: u64 = 0, output: u64 = 1) {
        let process = current_process()?;
        let credentials = process.credentials();
        let ids = match which {
            0 => credentials.users,
            1 => credentials.groups,
            _ => return Err(Errno::Invalid),
        };
        let mut bytes = [0; 12];
        for (field, id) in bytes.as_chunks_mut::<4>().0.iter_mut().zip([ids.real, ids.effective, ids.saved]) {
            field.copy_from_slice(&id.to_ne_bytes());
        }
        process.address_space().write_user(VirtAddr::new(output), &bytes).map_err(map_memory_error)?;
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_process_set_id(_frame, which: u64 = 0, id: u32 = 1) {
        change_ids(which, |ids, privileged| ids.set(id, privileged))
    }
}

crate::syscall_handler! {
    syscall_process_set_res_ids(_frame, which: u64 = 0, real: u32 = 1, effective: u32 = 2, saved: u32 = 3) {
        change_ids(which, |ids, privileged| ids.set_res(real, effective, saved, privileged))
    }
}

crate::syscall_handler! {
    syscall_process_getgroups(_frame, count: usize = 0, output: u64 = 1) {
        let process = current_process()?;
        let credentials = process.credentials();
        let groups = credentials.supplementary();
        if count != 0 {
            if count < groups.len() {
                return Err(Errno::Invalid);
            }
            if !groups.is_empty() {
                let mut bytes = Vec::new();
                bytes.try_reserve_exact(groups.len() * 4).map_err(|_| Errno::OutOfMemory)?;
                for gid in groups {
                    bytes.extend_from_slice(&gid.to_ne_bytes());
                }
                process.address_space().write_user(VirtAddr::new(output), &bytes).map_err(map_memory_error)?;
            }
        }
        Ok(groups.len() as u64)
    }
}

crate::syscall_handler! {
    syscall_process_setgroups(_frame, count: usize = 0, input: u64 = 1) {
        let process = current_process()?;
        if !process.credentials().is_root() {
            return Err(Errno::Permission);
        }
        if count > MAX_GROUPS {
            return Err(Errno::Invalid);
        }
        let mut groups = Vec::new();
        groups.try_reserve_exact(count).map_err(|_| Errno::OutOfMemory)?;
        let mut bytes = Vec::new();
        bytes.try_reserve_exact(count * 4).map_err(|_| Errno::OutOfMemory)?;
        bytes.resize(count * 4, 0);
        if count != 0 {
            process.address_space().read_user(VirtAddr::new(input), &mut bytes).map_err(map_memory_error)?;
        }
        for bytes in bytes.as_chunks::<4>().0 {
            let gid = u32::from_ne_bytes(*bytes);
            if gid == INVALID_ID {
                return Err(Errno::Invalid);
            }
            groups.push(gid);
        }
        groups.sort_unstable();
        let groups = if groups.is_empty() { None } else { Some(Arc::from(groups)) };
        let mut credentials = process.credentials.lock();
        if !credentials.is_root() {
            return Err(Errno::Permission);
        }
        if credentials.supplementary.as_deref() != groups.as_deref() {
            credentials.inspectable = false;
        }
        let previous = core::mem::replace(&mut credentials.supplementary, groups);
        drop(credentials);
        drop(previous);
        Ok(0)
    }
}

crate::syscall_handler! {
    syscall_process_set_re_ids(_frame, which: u64 = 0, real: u32 = 1, effective: u32 = 2) {
        change_ids(which, |ids, privileged| ids.set_re(real, effective, privileged))
    }
}
