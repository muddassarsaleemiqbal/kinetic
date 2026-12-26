//! Long runs against the wall clock (`roadmap/phase-1-gate.md` row S3): a scene is built once and stepped for
//! hours, and what the row asks about is read as it goes.
//!
//! The row asks three things of a long run: that nothing faults, that the memory at the end is within 1 % of the
//! memory after the first hour, and that the last hour's average frame is within 10 % of the first's. So the run
//! is cut into stretches of equal length by the clock, and each stretch keeps its frames, its average frame, its
//! worst frame and the resident set as the stretch ended. The first stretch is the one the memory and the frames
//! are judged against, because a scene goes on filling its caches and streaming its world in for a while after it
//! starts.

use std::time::Instant;

/// How long a soak runs and how it is cut up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Soak {
    /// How long it runs in all, seconds.
    pub seconds: f64,
    /// How long each stretch is, seconds.
    pub stretch: f64,
}

impl Soak {
    /// A run of `hours` hours cut into stretches of an hour.
    #[must_use]
    pub fn hours(hours: f64) -> Self {
        Self { seconds: hours * 3600.0, stretch: 3600.0 }
    }

    /// How many whole stretches it holds, at least one and at most 4,096.
    #[must_use]
    pub fn stretches(&self) -> usize {
        let (mut n, mut used) = (0usize, 0.0);
        while self.stretch > 0.0 && used + self.stretch <= self.seconds && n < 4096 {
            used += self.stretch;
            n += 1;
        }
        n.max(1)
    }
}

/// What one frame of a long run came to.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Frame {
    /// The whole frame, ms.
    pub ms: f64,
    /// Whether every account the scene keeps balanced after it (soil, oil, water, gas, charge), to those
    /// accounts' own limits: `Some(false)` where one did not, `None` where the scene keeps no account to check.
    pub balanced: Option<bool>,
    /// The share of the energy moved in it that no account explains; `None` where the scene keeps no energy
    /// account. Gate row R5 asks for under 0.001.
    pub energy_drift: Option<f64>,
}

impl Frame {
    /// A frame of `ms` from a scene that keeps no account.
    #[must_use]
    pub const fn plain(ms: f64) -> Self {
        Self { ms, balanced: None, energy_drift: None }
    }

    /// A frame of `ms` from a scene whose accounts either all balanced or did not.
    #[must_use]
    pub const fn checked(ms: f64, balanced: bool) -> Self {
        Self { ms, balanced: Some(balanced), energy_drift: None }
    }

    /// A frame of `ms` from a scene that keeps an energy account too, `drift` being the share of the energy it
    /// moved that no account explains.
    #[must_use]
    pub const fn accounted(ms: f64, balanced: bool, drift: f64) -> Self {
        Self { ms, balanced: Some(balanced), energy_drift: Some(drift) }
    }
}

/// One stretch of a long run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stretch {
    /// Frames stepped in it.
    pub frames: u64,
    /// Frames in it whose accounts were checked.
    pub checked: u64,
    /// Frames in it whose accounts did not balance.
    pub unbalanced: u64,
    /// The largest share of moved energy that no account explained in it; `None` where no frame kept an energy
    /// account.
    pub energy_drift: Option<f64>,
    /// The average whole frame in it, ms.
    pub average: f64,
    /// Its worst whole frame, ms.
    pub worst: f64,
    /// The resident set as it ended, MB; `None` where the machine does not say.
    pub resident_mb: Option<f64>,
    /// The lowest resident set read during it, MB, sampled every [`SAMPLE_S`] seconds; `None` where the machine
    /// does not say. A process's resident set rises and falls as its allocator holds and returns pages, so the
    /// lowest reading of a stretch is what a leak has to lift: the end reading alone measures where in that swing
    /// the stretch happened to end (row S3, 2026-12-25: M4 swings over 20 MB inside half an hour).
    pub resident_low: Option<f64>,
    /// The highest resident set read during it, MB, sampled as `resident_low` is.
    pub resident_high: Option<f64>,
}

/// What a long run came to.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Soaked {
    /// Its stretches in order.
    pub stretches: Vec<Stretch>,
    /// How long it ran in all, s.
    pub seconds: f64,
    /// The peak resident set over the whole run, MB; `None` where the machine does not say.
    pub peak_mb: Option<f64>,
}

impl Soaked {
    /// Frames over the whole run whose accounts did not balance.
    #[must_use]
    pub fn unbalanced(&self) -> u64 {
        self.stretches.iter().map(|s| s.unbalanced).sum()
    }

    /// The largest share of moved energy that no account explained over the whole run; `None` where no frame
    /// kept an energy account.
    #[must_use]
    pub fn energy_drift(&self) -> Option<f64> {
        self.stretches.iter().filter_map(|s| s.energy_drift).reduce(f64::max)
    }

    /// Frames over the whole run whose accounts were checked.
    #[must_use]
    pub fn checked(&self) -> u64 {
        self.stretches.iter().map(|s| s.checked).sum()
    }

    /// How much the lowest reading of the last stretch differs from the lowest of the stretch the run settled in,
    /// as a fraction of that one's; `None` until there are two stretches with a reading each. This is the row's
    /// leak reading: a leak lifts the floor the allocator falls back to, where the end reading only says where
    /// the swing stood.
    ///
    /// The baseline is the second stretch where the run has three or more, as row S3 asks for the memory
    /// "after the first hour": a scene fills its world in its first stretch, so that stretch's floor is taken
    /// while the terrain is still being churned and the caches filled, and M4's run of 2026-12-25 read 60.1 MB in
    /// its first hour against 75.2 and 75.5 in its second and third. Counting the first would call the settling a
    /// leak of 25 %, where between the settled stretches the floor moved 0.4 %.
    #[must_use]
    pub fn floor_drift(&self) -> Option<f64> {
        let settled = if self.stretches.len() >= 3 { 1 } else { 0 };
        let first = self.stretches.get(settled)?.resident_low?;
        let last = self.stretches.last()?.resident_low?;
        (self.stretches.len() >= 2 && first > 0.0).then(|| (last - first) / first)
    }

    /// How much the memory at the end differs from the memory after the first stretch, as a fraction of the
    /// first's; `None` until there are two stretches with a reading each.
    #[must_use]
    pub fn memory_drift(&self) -> Option<f64> {
        let first = self.stretches.first()?.resident_mb?;
        let last = self.stretches.last()?.resident_mb?;
        (self.stretches.len() >= 2 && first > 0.0).then(|| (last - first) / first)
    }

    /// How much the last stretch's average frame differs from the first's, as a fraction of the first's; `None`
    /// until there are two stretches that each stepped a frame.
    #[must_use]
    pub fn frame_drift(&self) -> Option<f64> {
        let first = self.stretches.first()?;
        let last = self.stretches.last()?;
        (self.stretches.len() >= 2 && first.frames > 0 && last.frames > 0 && first.average > 0.0)
            .then(|| (last.average - first.average) / first.average)
    }
}

/// Steps `frame` until `want` is spent, keeping each stretch's frames, average and worst frame, how many of its
/// frames left the scene's accounts balanced, the worst energy no account explained, and the resident set as it
/// ended. Each finished stretch is also written to the file [`LOG_VAR`] names, if it names one, so that a run
/// the machine cuts short still leaves every hour it finished. `frame` steps the scene once and gives back that
/// frame: `Frame::plain` where the scene keeps no
/// account, `Frame::checked` where it keeps accounts, `Frame::accounted` where it keeps an energy account too.
pub fn soak(want: &Soak, mut frame: impl FnMut() -> Frame) -> Soaked {
    let start = Instant::now();
    let mut sampled = Instant::now();
    let mut out = Soaked { stretches: Vec::new(), ..Soaked::default() };
    let mut ends = 0.0;
    for _ in 0..want.stretches() {
        ends += want.stretch;
        let mut s = Stretch::default();
        let mut sum = 0.0;
        while start.elapsed().as_secs_f64() < ends.min(want.seconds) {
            let step = frame();
            s.frames += 1;
            sum += step.ms;
            s.worst = s.worst.max(step.ms);
            if let Some(balanced) = step.balanced {
                s.checked += 1;
                s.unbalanced += u64::from(!balanced);
            }
            if let Some(drift) = step.energy_drift {
                s.energy_drift = Some(s.energy_drift.map_or(drift, |worst: f64| worst.max(drift)));
            }
            if sampled.elapsed().as_secs_f64() >= SAMPLE_S
                && let Some(mb) = resident_mb()
            {
                sampled = Instant::now();
                s.resident_low = Some(s.resident_low.map_or(mb, |low: f64| low.min(mb)));
                s.resident_high = Some(s.resident_high.map_or(mb, |high: f64| high.max(mb)));
            }
        }
        if let Ok(n) = u32::try_from(s.frames)
            && n > 0
        {
            s.average = sum / f64::from(n);
        }
        s.resident_mb = resident_mb();
        out.stretches.push(s);
        logged(out.stretches.len(), &s);
    }
    out.seconds = start.elapsed().as_secs_f64();
    out.peak_mb = peak_mb();
    out
}

/// How often a stretch reads the process's resident set, s.
pub const SAMPLE_S: f64 = 10.0;

/// The environment variable naming a file each finished stretch is written to, one line each.
pub const LOG_VAR: &str = "KINETIC_SOAK_LOG";

/// Appends one line for `at`, the stretch just finished, to the file [`LOG_VAR`] names, if it names one. A long
/// run can be cut short by the machine it runs on, and four hours is too much to lose for want of a line written
/// as each hour ends; what is read back is the same as the report's own per-stretch line. Any trouble writing it
/// is passed over: the run matters more than its log.
fn logged(number: usize, at: &Stretch) {
    use std::io::Write as _;
    let Ok(path) = std::env::var(LOG_VAR) else { return };
    if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        let _ = file.write_all(log_line(number, at).as_bytes());
    }
}

/// The line [`logged`] writes for the stretch `at`, which is `number` in its run, counting from one.
fn log_line(number: usize, at: &Stretch) -> String {
    let low = at.resident_low.unwrap_or(f64::NAN);
    let high = at.resident_high.unwrap_or(f64::NAN);
    let end = at.resident_mb.unwrap_or(f64::NAN);
    format!(
        "stretch {number}: {} frames, {:.3} ms a frame, worst {:.3} ms, memory {low:.1} to {high:.1} MB, \
         {end:.1} at its end, {} of {} frames did not balance\n",
        at.frames, at.average, at.worst, at.unbalanced, at.checked
    )
}

/// The process's resident set now, MB, from `/proc/self/status`; `None` where the machine does not say.
#[must_use]
pub fn resident_mb() -> Option<f64> {
    field_mb("VmRSS:")
}

/// The process's peak resident set, MB, from `/proc/self/status`; `None` where the machine does not say.
#[must_use]
pub fn peak_mb() -> Option<f64> {
    field_mb("VmHWM:")
}

/// One `/proc/self/status` field in MB.
fn field_mb(name: &str) -> Option<f64> {
    let status = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = status.lines().find(|l| l.starts_with(name))?;
    let kb: f64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb / 1024.0)
}

#[cfg(test)]
mod tests;
