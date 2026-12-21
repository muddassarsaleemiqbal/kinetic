//! One crash report: what it says, how it is written, and how the newest is found again.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// What a panic says about itself.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Crash {
    /// The panic's message.
    pub message: String,
    /// Where it was raised, `file:line:column`, if known.
    pub location: Option<String>,
    /// The thread it was raised on, by name if it has one.
    pub thread: String,
    /// The backtrace, as the standard library prints it, without its last line break (empty if none was captured).
    pub backtrace: String,
}

/// A report as written: the program, its build, when, and the crash.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Report {
    /// The program that crashed (`kinetic`, `kn-forge`).
    pub program: String,
    /// The build it was made from.
    pub build: String,
    /// When, seconds since 1970-01-01 UTC.
    pub when: u64,
    /// The crash.
    pub crash: Crash,
}

/// The report's first line, by which it is known.
const TITLE: &str = "Kinetic crash report";

impl Report {
    /// The report as text: a title, one `key: value` line each, then the backtrace.
    #[must_use]
    pub fn text(&self) -> String {
        let c = &self.crash;
        let mut out = format!("{TITLE}\n");
        let _ = writeln!(out, "what happened: {}", one_line(&c.message));
        let _ = writeln!(out, "program: {}", self.program);
        let _ = writeln!(out, "build: {}", self.build);
        let _ = writeln!(out, "when: {} ({} UTC)", self.when, utc(self.when));
        let _ = writeln!(out, "thread: {}", c.thread);
        let _ = writeln!(out, "where: {}", c.location.as_deref().unwrap_or("unknown"));
        let _ = writeln!(out, "\nmessage:\n{}", c.message);
        if !c.backtrace.trim().is_empty() {
            let _ = writeln!(out, "\nbacktrace:\n{}", c.backtrace.trim_end());
        }
        out
    }

    /// A report read back from its text: its fields, and the message whole; `None` if it is not a crash report.
    #[must_use]
    pub fn read(text: &str) -> Option<Self> {
        let mut lines = text.lines();
        if lines.next()? != TITLE {
            return None;
        }
        let field = |key: &str| {
            text.lines().find_map(|l| l.strip_prefix(key).and_then(|v| v.strip_prefix(": "))).map(str::to_owned)
        };
        let message = text.split_once("\nmessage:\n").map_or_else(String::new, |(_, rest)| {
            rest.split_once("\n\nbacktrace:\n").map_or(rest, |(m, _)| m).trim_end().to_owned()
        });
        Some(Self {
            program: field("program")?,
            build: field("build")?,
            when: field("when")?.split_whitespace().next()?.parse().ok()?,
            crash: Crash {
                message,
                location: field("where").filter(|w| w != "unknown"),
                thread: field("thread")?,
                backtrace: text.split_once("\nbacktrace:\n").map_or_else(String::new, |(_, b)| b.trim_end().to_owned()),
            },
        })
    }

    /// Writes the report into `dir` (made if missing) as `crash-<when>-<n>.txt`, `n` the first free number, and
    /// returns its path.
    ///
    /// # Errors
    ///
    /// The folder could not be made or the file written.
    pub fn write(&self, dir: &Path) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all(dir)?;
        let mut n = 0_u32;
        loop {
            let path = dir.join(format!("crash-{}-{n}.txt", self.when));
            match std::fs::OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(mut file) => {
                    std::io::Write::write_all(&mut file, self.text().as_bytes())?;
                    return Ok(path);
                }
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists && n < 1000 => n += 1,
                Err(e) => return Err(e),
            }
        }
    }
}

/// The newest report in `dir` and what it says, for the next launch's recovery card; `None` if there is none.
#[must_use]
pub fn newest(dir: &Path) -> Option<(PathBuf, Report)> {
    let entries = std::fs::read_dir(dir).ok()?;
    entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("crash-")))
        .filter_map(|p| Some((Report::read(&std::fs::read_to_string(&p).ok()?)?, p)))
        .max_by(|(a, pa), (b, pb)| a.when.cmp(&b.when).then_with(|| pa.cmp(pb)))
        .map(|(r, p)| (p, r))
}

/// The first line of a message, for the one-line summary.
fn one_line(message: &str) -> &str {
    message.lines().next().unwrap_or("").trim()
}

/// A time in seconds since 1970 as `yyyy-mm-dd hh:mm:ss` (UTC; Hinnant's days-to-civil algorithm).
fn utc(seconds: u64) -> String {
    let (days, secs) = (seconds / 86_400, seconds % 86_400);
    let z = i64::try_from(days).unwrap_or(0) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}", secs / 3600, secs % 3600 / 60, secs % 60)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Report {
        Report {
            program: "kn-forge".to_owned(),
            build: "abc1234".to_owned(),
            when: 1_766_343_600,
            crash: Crash {
                message: "the scene broke\nsecond line".to_owned(),
                location: Some("src/x.rs:3:5".to_owned()),
                thread: "kn-forge run".to_owned(),
                backtrace: "   0: x\n   1: y".to_owned(),
            },
        }
    }

    #[test]
    fn a_report_reads_back_as_written_and_dates_are_utc() {
        let r = sample();
        assert_eq!(Report::read(&r.text()), Some(r.clone()));
        assert!(r.text().contains("what happened: the scene broke\n"));
        assert_eq!(utc(0), "1970-01-01 00:00:00");
        assert_eq!(utc(951_782_400), "2000-02-29 00:00:00");
        assert_eq!(utc(1_766_343_600), "2025-12-21 19:00:00");
        assert_eq!(Report::read("not a report"), None);
    }

    #[test]
    fn reports_never_overwrite_one_another_and_the_newest_is_found() {
        let dir = std::env::temp_dir().join(format!("kn-crash-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let first = sample().write(&dir).unwrap();
        let second = sample().write(&dir).unwrap();
        assert_ne!(first, second);
        let later = Report { when: sample().when + 1, ..sample() };
        let third = later.write(&dir).unwrap();
        assert_eq!(newest(&dir).map(|(p, _)| p), Some(third));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
