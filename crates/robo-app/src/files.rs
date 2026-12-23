//! Small helpers that several windows share: writing files whole, and locks
//! that a thread which panicked does not spoil.

use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard, PoisonError};

/// Counts the temporary files, so that no two have the same name.
static TEMPS: AtomicU64 = AtomicU64::new(0);

/// Writes `bytes` to `path` whole or not at all: first to a temporary file in
/// the same folder, which then takes the place of the old one. A crash while
/// writing leaves the old file as it was.
pub fn write_atomic(path: &Path, bytes: impl AsRef<[u8]>) -> std::io::Result<()> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let (pid, n) = (std::process::id(), TEMPS.fetch_add(1, Ordering::Relaxed));
    let temp = path.with_file_name(format!(".{name}.{pid}.{n}.tmp"));
    let written = std::fs::write(&temp, bytes);
    let written = written.and_then(|()| std::fs::rename(&temp, path));
    if written.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    written
}

/// The mutex's value, also when a thread panicked while it held it.
pub fn locked<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn files_are_written_whole() {
        let name = format!("robo-files-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join("a.txt");
        write_atomic(&file, "one").unwrap();
        write_atomic(&file, "two").unwrap();
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "two");
        let left = std::fs::read_dir(&folder).unwrap().count();
        assert_eq!(left, 1);
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
