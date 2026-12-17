//! The save gate on every terrain scene (plan 1.10, `terrain.md` §8 test 13): each scene saved after `before` frames
//! and read back goes on bit for bit as the scene it was saved from for `after` more. Run by hand, not in CI (it builds
//! and steps every scene twice):
//! `KINETIC_SILENT=1 cargo run --release -p kn-stress --example terrain_save -- [before] [after] [scale] [scene]`.

use std::time::Instant;

use kn_stress::terrain::TerrainKind;
use kn_stress::terrain::keep::round_trip;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let num = |i: usize, d: u32| args.get(i).and_then(|a| a.parse::<u32>().ok()).unwrap_or(d);
    let (before, after, scale) = (num(0, 30), num(1, 30), num(2, 1));
    let kinds: Vec<TerrainKind> = match args.get(3).and_then(|n| TerrainKind::by_name(n)) {
        Some(k) => vec![k],
        None => TerrainKind::ALL.to_vec(),
    };
    let mut failed = 0;
    for kind in &kinds {
        let t = Instant::now();
        match round_trip(*kind, scale, before, after) {
            Ok(r) => {
                let same = r.after[0] == r.after[1];
                failed += usize::from(!same);
                println!(
                    "{}: {} after {after} more frames, saved {} KB at hash {:016x} ({:.1} s)",
                    kind.name(),
                    if same { "bit for bit" } else { "DIFFERS" },
                    r.bytes / 1024,
                    r.saved,
                    t.elapsed().as_secs_f64()
                );
            }
            Err(e) => {
                failed += 1;
                println!("{}: FAILED: {e}", kind.name());
            }
        }
    }
    println!("{} of {} scenes round-trip bit for bit", kinds.len() - failed, kinds.len());
    if failed > 0 {
        std::process::exit(1);
    }
}
