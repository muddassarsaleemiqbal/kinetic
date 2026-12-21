//! A person scene measured: its frame times against its budget, what happened on the site, its memory, and its
//! hashes on one thread and ten (`person.md` §5.2, §6.7).

use super::{PersonKind, Site, SiteSplit, Tally};

/// One run of a person scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PersonMeasure {
    /// Frames measured, after the warm-up.
    pub frames: u32,
    /// The person's average frame (controllers, crowd and the bodies' step), ms.
    pub average: f64,
    /// The person's worst frame, ms.
    pub worst: f64,
    /// The average parts.
    pub split: SiteSplit,
    /// What happened, by the end.
    pub tally: Tally,
    /// The process's resident memory after building and after the run, MB (none where it cannot be read).
    pub memory: [Option<f64>; 2],
    /// Whether every body stayed finite.
    pub finite: bool,
    /// The scene's hash at the end.
    pub hash: u64,
}

/// The process's resident memory, MB.
fn resident() -> Option<f64> {
    memory_stats::memory_stats().map(|m| crate::weather::scenario::real(m.physical_mem) / 1_048_576.0)
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames` frames. None if the scene cannot be built.
#[must_use]
pub fn measure(kind: PersonKind, scale: u32, warm: u32, frames: u32) -> Option<PersonMeasure> {
    let mut site = kind.build(scale).ok()?;
    let built = resident();
    Some(run(&mut site, warm, frames, built))
}

/// Runs `site` for `warm` frames, then measures `frames` frames.
pub fn run(site: &mut Site, warm: u32, frames: u32, built: Option<f64>) -> PersonMeasure {
    let mut out = PersonMeasure { frames, ..PersonMeasure::default() };
    for _ in 0..warm {
        let _ = site.frame();
    }
    let mut sum = SiteSplit::default();
    for _ in 0..frames {
        let s = site.frame();
        sum.control += s.control;
        sum.physics += s.physics;
        sum.crowd += s.crowd;
        out.worst = out.worst.max(s.person());
    }
    let n = f64::from(frames.max(1));
    out.split = SiteSplit { control: sum.control / n, physics: sum.physics / n, crowd: sum.crowd / n };
    out.average = out.split.person();
    out.tally = site.tally();
    out.memory = [built, resident()];
    out.finite = site.finite();
    out.hash = site.hash();
    out
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: PersonKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut site = kind.build(scale).ok()?;
            for _ in 0..frames {
                let _ = site.frame();
            }
            Some(site.hash())
        })
    })
}

#[cfg(test)]
mod tests {
    use super::determinism;
    use crate::person::PersonKind;

    /// PER-08's full-body part (`person-body-balance.md` §7.1): P1's 100 full bodies give the same hash on one
    /// thread and on ten (four frames, the workers balancing before they set off).
    #[test]
    fn per08_hundred_full_bodies_one_and_ten_threads() {
        let [one, ten] = determinism(PersonKind::Site, 1, 4);
        eprintln!("1 thread {one:016x?}, 10 threads {ten:016x?}");
        assert!(one.is_some() && one == ten);
    }
}
