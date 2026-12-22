//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;
use kn_stress::weather::{WeatherBench, WeatherKind};

/// Every bench; bench 6's scenes at once their size.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let plain = (1..=5).filter_map(|n| Some((n, WeatherBench::numbered(n)?)));
    let mut out: Vec<Bench> =
        plain.map(|(n, bench)| Bench::new(format!("{n}-{bench:?}"), &[&format!("Digit{n}")])).collect();
    out.extend(Bench::stations("Digit6", WeatherKind::ALL.map(|kind| format!("6-{kind:?}"))));
    out
}
