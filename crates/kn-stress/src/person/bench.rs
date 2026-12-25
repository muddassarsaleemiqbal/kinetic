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

/// One sample of a soak.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SoakSample {
    /// The scene's time, s.
    pub seconds: u32,
    /// The process's resident memory, MB.
    pub resident: Option<f64>,
    /// The bodies in the world (taken-out ones counted: their slots stay).
    pub bodies: usize,
    /// The laps and falls so far.
    pub laps: u32,
    /// Falls.
    pub falls: u32,
    /// Whether every body is finite.
    pub finite: bool,
    /// The person's average frame since the last sample, ms.
    pub frame: f64,
}

/// Soaks `kind` at `scale` for `seconds` of the scene's time, taking a sample every `every` seconds of it, each
/// handed to `on` as it is taken; stops early at the first body that is not finite. The samples, and the hash at the
/// end.
pub fn soak(
    kind: PersonKind,
    scale: u32,
    seconds: u32,
    every: u32,
    mut on: impl FnMut(&SoakSample),
) -> Option<(Vec<SoakSample>, u64)> {
    let mut site = kind.build(scale).ok()?;
    let mut out = Vec::new();
    let frames = every.max(1).saturating_mul(60);
    let mut t = 0;
    while t < seconds {
        let mut sum = 0.0;
        for _ in 0..frames {
            sum += site.frame().person();
        }
        t += every.max(1);
        let tally = site.tally();
        let sample = SoakSample {
            seconds: t,
            resident: resident(),
            bodies: site.world().bodies().count(),
            laps: tally.laps,
            falls: tally.falls,
            finite: site.finite(),
            frame: sum / f64::from(frames),
        };
        on(&sample);
        out.push(sample);
        if !sample.finite {
            break;
        }
    }
    Some((out, site.hash()))
}

/// Builds `kind` at `scale` and steps it for as long as `want` says, for the quality gate's long runs (row S3),
/// reading the whole frame (the controllers, the multibody solve and the crowd); `None` for a scene not built
/// yet. Named apart from [`soak`] above, which samples a scene's own readings over a shorter run.
#[must_use]
pub fn long_run(kind: PersonKind, scale: u32, want: &crate::soak::Soak) -> Option<crate::soak::Soaked> {
    let mut site = kind.build(scale).ok()?;
    Some(crate::soak::soak(want, || crate::soak::Frame::plain(site.frame().person())))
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

    /// A soak takes its samples and stays finite (two seconds of P4, a sample a second).
    #[test]
    fn a_short_soak() {
        let (samples, _) = super::soak(PersonKind::Cabs, 1, 2, 1, |_| {}).expect("built");
        assert_eq!(samples.iter().map(|s| s.seconds).collect::<Vec<_>>(), [1, 2]);
        assert!(samples.iter().all(|s| s.finite && s.bodies > 0));
    }
}
