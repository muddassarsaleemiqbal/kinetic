//! The panic hook that writes a report, the folder it writes to, and the last report it wrote.

use std::backtrace::Backtrace;
use std::panic::PanicHookInfo;
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::report::{Crash, Report};

/// The last report written in this process.
static LAST: Mutex<Option<PathBuf>> = Mutex::new(None);

/// Sets the panic hook: each panic is written as a report into `dir` (made if missing), named on standard error, and
/// then passed to the hook that was set before (which prints the usual message). `build` and `program` go into every
/// report. A panic that the program then contains (a tool's run, a system restarted) is reported too: every one is a
/// bug.
pub fn install(dir: PathBuf, build: &'static str, program: &'static str) {
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let report = Report { program: program.to_owned(), build: build.to_owned(), when: now(), crash: crash(info) };
        match report.write(&dir) {
            Ok(path) => {
                eprintln!("crash report written: {}", path.display());
                if let Ok(mut last) = LAST.lock() {
                    *last = Some(path);
                }
            }
            Err(e) => eprintln!("crash report could not be written in {}: {e}", dir.display()),
        }
        previous(info);
    }));
}

/// The last report written in this process, if any.
#[must_use]
pub fn last_written() -> Option<PathBuf> {
    LAST.lock().ok().and_then(|last| last.clone())
}

/// Where reports go: `KINETIC_REPORTS` if set; otherwise, on the Mac, `~/Library/Logs/Kinetic` (where a Mac app's
/// logs live); elsewhere `~/.local/state/kinetic/reports`; with no home, the system's temporary folder.
#[must_use]
pub fn default_dir() -> PathBuf {
    if let Some(dir) = std::env::var_os("KINETIC_REPORTS") {
        return PathBuf::from(dir);
    }
    std::env::var_os("HOME").map_or_else(
        || std::env::temp_dir().join("kinetic-reports"),
        |home| {
            let home = PathBuf::from(home);
            if cfg!(target_os = "macos") {
                home.join("Library").join("Logs").join("Kinetic")
            } else {
                home.join(".local").join("state").join("kinetic").join("reports")
            }
        },
    )
}

/// What the panic says about itself.
fn crash(info: &PanicHookInfo<'_>) -> Crash {
    let message = info.payload_as_str().map_or_else(|| "a panic with no message".to_owned(), str::to_owned);
    let thread = std::thread::current();
    Crash {
        message,
        location: info.location().map(|l| format!("{}:{}:{}", l.file(), l.line(), l.column())),
        thread: thread.name().map_or_else(|| format!("{:?}", thread.id()), str::to_owned),
        backtrace: Backtrace::force_capture().to_string().trim_end().to_owned(),
    }
}

/// Seconds since 1970 by the wall clock (for the report's name and date only).
fn now() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_panic_writes_a_report_that_names_it() {
        let dir = std::env::temp_dir().join(format!("kn-crash-hook-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        install(dir.clone(), "test-build", "kn-crash-test");
        let joined = std::thread::Builder::new()
            .name("doomed".to_owned())
            .spawn(|| -> u32 { panic!("on purpose {}", 42) })
            .unwrap()
            .join();
        assert!(joined.is_err());
        assert!(last_written().is_some());
        // Found by its thread: the hook is the process's, and another test's panic may be written beside it.
        let (path, report) = std::fs::read_dir(&dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter_map(|p| Some((p.clone(), Report::read(&std::fs::read_to_string(&p).ok()?)?)))
            .find(|(_, r)| r.crash.thread == "doomed")
            .unwrap();
        assert_eq!(report.crash.message, "on purpose 42");
        assert_eq!((report.program.as_str(), report.build.as_str()), ("kn-crash-test", "test-build"));
        assert_eq!(report.crash.thread, "doomed");
        assert!(report.crash.location.unwrap().contains("hook.rs"));
        assert!(path.starts_with(&dir));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
