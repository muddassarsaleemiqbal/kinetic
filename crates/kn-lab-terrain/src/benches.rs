//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;
use kn_stress::terrain::TerrainKind;
use kn_stress::terrain::benches::Bench as TerrainBench;

/// Every bench; bench 6's scenes at once their size.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let plain = (1..=5).filter_map(|n| Some((n, TerrainBench::numbered(n)?)));
    let mut out: Vec<Bench> =
        plain.map(|(n, bench)| Bench::new(format!("{n}-{bench:?}"), &[&format!("Digit{n}")])).collect();
    out.extend(Bench::stations("Digit6", TerrainKind::ALL.map(|kind| format!("6-{kind:?}"))));
    let hill = TerrainBench::numbered(11).map(|bench| Bench::new(format!("11-{bench:?}"), &["Minus", "KeyM"]));
    let later = [7, 8, 9].into_iter().filter_map(|n| Some((n, TerrainBench::numbered(n)?)));
    out.extend(later.map(|(n, bench)| Bench::new(format!("{n}-{bench:?}"), &[&format!("Digit{n}")])));
    out.extend(TerrainBench::numbered(10).map(|bench| Bench::new(format!("10-{bench:?}"), &["Digit0"])));
    out.extend(hill);
    out.extend(TerrainBench::numbered(12).map(|bench| Bench::new(format!("12-{bench:?}"), &["Equal"])));
    out.extend(TerrainBench::numbered(13).map(|bench| Bench::new(format!("13-{bench:?}"), &["Backspace", "KeyM"])));
    out.extend(TerrainBench::numbered(14).map(|bench| Bench::new(format!("14-{bench:?}"), &["Backslash", "KeyM"])));
    out.extend(TerrainBench::numbered(15).map(|bench| Bench::new(format!("15-{bench:?}"), &["Semicolon"])));
    out.extend(TerrainBench::numbered(16).map(|bench| Bench::new(format!("16-{bench:?}"), &["Quote"])));
    out.extend(
        TerrainBench::numbered(17).map(|bench| Bench::new(format!("17-{bench:?}"), &["Semicolon", "Semicolon"])),
    );
    out.extend(TerrainBench::numbered(18).map(|bench| Bench::new(format!("18-{bench:?}"), &["Digit8", "Digit8"])));
    out.extend(TerrainBench::numbered(19).map(|bench| Bench::new(format!("19-{bench:?}"), &["Digit9", "Digit9"])));
    out.extend(TerrainBench::numbered(20).map(|bench| Bench::new(format!("20-{bench:?}"), &["Semicolon"; 3])));
    out
}
