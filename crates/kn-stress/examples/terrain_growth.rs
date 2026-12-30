//! Runs one terrain scene for a long while and prints, every `every` frames, its average frame times and the sizes of
//! what the terrain keeps: for telling a cost that grows because something piles up from one that grows with the
//! ground the machines have worked (issue #124, `docs/decisions.md` §266).
//! `cargo run --release -p kn-stress --example terrain_growth -- <scene> [scale] [frames] [every]`.
//!
//! Columns: seconds simulated; the terrain's, its own step's and the multibody solve's average frame, ms; the fine
//! patches made; the loose blocks holding soil; the blocks still settling; the patches due a caving check; the parcels
//! in the air; the contact points; the bodies lying past 45° from upright; the solver's faults and how often its
//! soil did not balance since the start; and the memory the process holds, MB (Linux).

//! The allocator the game itself uses (`apps/kinetic`), so that this bench measures what ships: on the system's
//! allocator the big collapse reads 125.58 ms a step where it reads 104.84 here (decision §1698).
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

use kn_math::DVec3;
use kn_stress::terrain::TerrainKind;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(kind) = args.first().and_then(|s| TerrainKind::by_name(s)) else { return };
    let scale: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1);
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(3600);
    let every: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60).max(1);
    let mut site = kind.build(scale);
    println!("{} x{scale}", kind.name());
    println!(
        "t_s terrain_ms ground_ms physics_ms patches blocks settling unstable parcels contacts lying faults unbalanced mb"
    );
    let mut sum = [0.0f64; 3];
    let mut unbalanced = 0_u32;
    for frame in 1..=frames {
        let s = site.frame();
        sum[0] += s.terrain;
        sum[1] += s.ground;
        sum[2] += s.physics;
        if frame % every != 0 {
            continue;
        }
        let n = f64::from(every);
        let w = site.terrain().world();
        let (_, _, contacts) = site.world.counts();
        let lying = site
            .world
            .bodies()
            .filter_map(|b| site.world.pose(b))
            .filter(|p| (p.rotation * DVec3::Y).y < core::f64::consts::FRAC_1_SQRT_2)
            .count();
        unbalanced += u32::from(!site.balanced());
        let faults = site.world.faults();
        println!(
            "{:.1} {:.1} {:.1} {:.1} {} {} {} {} {} {contacts} {lying} {faults} {unbalanced} {:.0}",
            f64::from(frame) / 60.0,
            sum[0] / n,
            sum[1] / n,
            sum[2] / n,
            w.patch_count(),
            w.block_count(),
            w.active_count(),
            w.unstable_count(),
            w.parcels().len(),
            held(),
        );
        sum = [0.0; 3];
    }
}

/// The memory the process holds, MB: its resident pages, of 4 kB; nought where the system does not say.
fn held() -> f64 {
    let pages = std::fs::read_to_string("/proc/self/statm").ok();
    pages.and_then(|s| s.split(' ').nth(1)?.parse::<f64>().ok()).map_or(0.0, |n| n * 4096e-6)
}
