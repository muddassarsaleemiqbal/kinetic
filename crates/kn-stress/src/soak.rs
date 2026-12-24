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

/// One stretch of a long run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stretch {
    /// Frames stepped in it.
    pub frames: u64,
    /// The average whole frame in it, ms.
    pub average: f64,
    /// Its worst whole frame, ms.
    pub worst: f64,
    /// The resident set as it ended, MB; `None` where the machine does not say.
    pub resident_mb: Option<f64>,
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

/// Steps `frame` until `want` is spent, keeping each stretch's frames, average and worst frame and the resident
/// set as it ended. `frame` steps the scene once and gives back its whole frame in ms.
pub fn soak(want: &Soak, mut frame: impl FnMut() -> f64) -> Soaked {
    let start = Instant::now();
    let mut out = Soaked { stretches: Vec::new(), ..Soaked::default() };
    let mut ends = 0.0;
    for _ in 0..want.stretches() {
        ends += want.stretch;
        let mut s = Stretch::default();
        let mut sum = 0.0;
        while start.elapsed().as_secs_f64() < ends.min(want.seconds) {
            let ms = frame();
            s.frames += 1;
            sum += ms;
            s.worst = s.worst.max(ms);
        }
        if let Ok(n) = u32::try_from(s.frames)
            && n > 0
        {
            s.average = sum / f64::from(n);
        }
        s.resident_mb = resident_mb();
        out.stretches.push(s);
    }
    out.seconds = start.elapsed().as_secs_f64();
    out.peak_mb = peak_mb();
    out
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
