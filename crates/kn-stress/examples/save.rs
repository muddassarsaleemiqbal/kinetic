//! The save gate on every stress scene (plan 1.06): each scene saved after `before` steps and read back goes on bit
//! for bit as the scene it was saved from for `after` more. Run by hand, not in CI (it builds every scene twice):
//! `KINETIC_SILENT=1 cargo run --release -p kn-stress --example save -- [before] [after] [scale]`.

use std::time::Instant;

use kn_stress::Kind;
use kn_stress::save::round_trip;

fn main() {
    let mut args = std::env::args().skip(1).map(|a| a.parse::<u32>().ok());
    let before = args.next().flatten().unwrap_or(60);
    let after = args.next().flatten().unwrap_or(60);
    let scale = args.next().flatten().unwrap_or(1);
    let mut failed = 0;
    for kind in Kind::ALL {
        let t = Instant::now();
        match round_trip(kind, scale, 1, before, after) {
            Ok(r) => {
                let same = r.after[0] == r.after[1];
                failed += usize::from(!same);
                println!(
                    "{kind:?}: {} after {} more steps, saved {} KB at hash {:016x} ({:.1} s)",
                    if same { "bit for bit" } else { "DIFFERS" },
                    after,
                    r.bytes / 1024,
                    r.saved,
                    t.elapsed().as_secs_f64()
                );
            }
            Err(e) => {
                failed += 1;
                println!("{kind:?}: FAILED: {e}");
            }
        }
    }
    println!("{} of {} scenes round-trip bit for bit", Kind::ALL.len() - failed, Kind::ALL.len());
    if failed > 0 {
        std::process::exit(1);
    }
}
