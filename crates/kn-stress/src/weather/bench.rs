//! A weather scene measured: its weather-only frame times against its budget, what lightning did, and its hashes
//! on one thread and ten (`weather.md` §5.2, §6).

use super::WeatherKind;
use super::town::Tally;

/// One run of a weather scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WeatherMeasure {
    /// Frames measured, after the warm-up.
    pub frames: u32,
    /// The weather's average frame, ms.
    pub average: f64,
    /// The weather's worst frame, ms.
    pub worst: f64,
    /// The terrain site's multibody solve's average frame, ms.
    pub physics: f64,
    /// The terrain site's terrain phases' average frame, ms.
    pub terrain: f64,
    /// The networks' average frame, ms.
    pub grid: f64,
    /// The offshore craft's average frame, ms.
    pub offshore: f64,
    /// The worst frame of everything together, ms.
    pub total_worst: f64,
    /// What lightning did, over the warm-up and the frames.
    pub tally: Tally,
    /// The breakers' trips by the end.
    pub trips: usize,
    /// The highest boom-tip wind the gauges read, m/s.
    pub gust: f64,
    /// The scene's hash at the end.
    pub hash: u64,
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames` frames.
#[must_use]
pub fn measure(kind: WeatherKind, scale: u32, warm: u32, frames: u32) -> WeatherMeasure {
    let mut storm = kind.build(scale);
    let mut out = WeatherMeasure { frames, ..WeatherMeasure::default() };
    for _ in 0..warm {
        let _ = storm.frame();
    }
    let mut sum = [0.0; 5];
    for _ in 0..frames {
        let s = storm.frame();
        for (total, part) in sum.iter_mut().zip([s.weather, s.physics, s.terrain, s.grid, s.offshore]) {
            *total += part;
        }
        out.worst = out.worst.max(s.weather);
        out.total_worst = out.total_worst.max(s.weather + s.physics + s.terrain + s.grid + s.offshore);
        out.gust = storm.gauges().map(|(_, r)| r.value()).fold(out.gust, f64::max);
    }
    let n = f64::from(frames.max(1));
    [out.average, out.physics, out.terrain, out.grid, out.offshore] = sum.map(|x| x / n);
    if let Some(town) = storm.town() {
        out.tally = town.tally();
        out.trips = town.state().0;
    }
    out.hash = storm.hash();
    out
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: WeatherKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        Some(pool.install(|| {
            let mut storm = kind.build(scale);
            for _ in 0..frames {
                let _ = storm.frame();
            }
            storm.hash()
        }))
    })
}

/// Builds `kind` at `scale` and steps it for as long as `want` says, for the quality gate's long runs (row S3),
/// reading the whole frame as the budget does (the weather, the multibody solve, the terrain, the grid and the
/// offshore works).
#[must_use]
pub fn soak(kind: WeatherKind, scale: u32, want: &crate::soak::Soak) -> crate::soak::Soaked {
    let mut storm = kind.build(scale);
    crate::soak::soak(want, || {
        let s = storm.frame();
        crate::soak::Frame::plain(s.weather + s.physics + s.terrain + s.grid + s.offshore)
    })
}
