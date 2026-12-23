// SPDX-License-Identifier: GPL-3.0-or-later
//! Free space for recordings.
//!
//! A raw recording of the Wi-Fi adapter is about 160 MB/s, so a disk that
//! looks half empty can be full within minutes. A full disk costs samples in
//! the middle of the recording and hurts every other program, so a recording
//! warns ahead and ends by itself while there is still some room.

use std::path::Path;

/// Left free when a recording ends by itself.
pub const RESERVE: u64 = 2_000_000_000;

/// Warnings at this many seconds of recording left, in this order.
const WARN_S: [f64; 2] = [300.0, 60.0];

/// Bytes this user can still write to the disk that holds `path` (which has
/// to exist). None when the system does not tell.
#[cfg(unix)]
pub fn free_bytes(path: &Path) -> Option<u64> {
    let s = rustix::fs::statvfs(path).ok()?;
    s.f_bavail.checked_mul(s.f_frsize)
}

#[cfg(windows)]
pub fn free_bytes(path: &Path) -> Option<u64> {
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::Storage::FileSystem::GetDiskFreeSpaceExW;
    let wide: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
    let mut free = 0u64;
    // SAFETY: `wide` ends with a zero and outlives the call, `free` is a valid
    // place for the result, and the other two results may be null.
    let ok = unsafe { GetDiskFreeSpaceExW(wide.as_ptr(), &mut free, std::ptr::null_mut(), std::ptr::null_mut()) };
    (ok != 0).then_some(free)
}

#[cfg(not(any(unix, windows)))]
pub fn free_bytes(_: &Path) -> Option<u64> {
    None
}

/// What a running recording should do about the disk.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum Action {
    Nothing,
    /// Tell the user: this many seconds are left.
    Warn(u64),
    Stop,
}

/// Watches the disk of one recording.
#[derive(Default)]
pub struct Watch {
    warned: usize,
}

impl Watch {
    /// `free` bytes on the disk, after `written` bytes in `elapsed_s`.
    pub fn check(&mut self, free: u64, written: u64, elapsed_s: f64) -> Action {
        if free <= RESERVE {
            return Action::Stop;
        }
        // The rate of the first moments is not one yet.
        if written == 0 || elapsed_s < 3.0 {
            return Action::Nothing;
        }
        let left = (free - RESERVE) as f64 / (written as f64 / elapsed_s);
        let due = WARN_S.iter().filter(|&&w| left < w).count();
        if due <= self.warned {
            return Action::Nothing;
        }
        self.warned = due;
        Action::Warn(left as u64)
    }
}

/// "4 min 10 s" or "45 s".
pub fn duration(s: u64) -> String {
    if s < 60 {
        format!("{s} s")
    } else {
        format!("{} min {} s", s / 60, s % 60)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn warns_twice_and_stops_with_room_left() {
        let rate = 160_000_000u64;
        let mut free = RESERVE + 400 * rate;
        let (mut w, mut seen) = (Watch::default(), Vec::new());
        for s in 1..=400u64 {
            free -= rate;
            match w.check(free, s * rate, s as f64) {
                Action::Nothing => {}
                Action::Warn(left) => seen.push((s, left)),
                Action::Stop => {
                    assert_eq!(s, 400);
                    assert_eq!(seen, [(101, 299), (341, 59)]);
                    return;
                }
            }
        }
        panic!("never stopped, warned at {seen:?}");
    }

    /// Little room from the start: one warning, not two at once.
    #[test]
    fn a_nearly_full_disk_warns_once() {
        let mut w = Watch::default();
        assert_eq!(w.check(RESERVE + 4_000, 0, 0.5), Action::Nothing);
        assert_eq!(w.check(RESERVE + 4_000, 400, 4.0), Action::Warn(40));
        assert_eq!(w.check(RESERVE + 3_900, 500, 5.0), Action::Nothing);
        assert_eq!(w.check(RESERVE, 1_000, 6.0), Action::Stop);
    }

    #[test]
    fn reads_the_free_space() {
        assert!(free_bytes(&std::env::temp_dir()).is_some_and(|b| b > 0));
        assert_eq!(free_bytes(Path::new("/no/such/folder/anywhere")), None);
    }

    #[test]
    fn durations_read_well() {
        assert_eq!(duration(45), "45 s");
        assert_eq!(duration(250), "4 min 10 s");
    }
}
