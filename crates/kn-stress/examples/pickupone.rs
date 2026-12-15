//! Steps one pickup rig on this thread and prints each frame's time, and with the `profile` feature the phases of
//! frames `from..to` (scene B's landing frames, decisions §43).
//! `cargo run --release -p kn-stress --example pickupone -- [frames] [from] [to] [rig]`.

use std::time::Instant;

use kn_stress::implicit::scene::ImplicitIsland;

fn main() {
    let args: Vec<u32> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let frames = args.first().copied().unwrap_or(60);
    let from = args.get(1).copied().unwrap_or(13);
    let to = args.get(2).copied().unwrap_or(36);
    let rig = args.get(3).copied().unwrap_or(0);
    let Some(mut isl) = ImplicitIsland::build_pickup(rig, 1, 1, 14.0) else { return };
    let mut landing = 0.0;
    for f in 0..frames {
        #[cfg(feature = "profile")]
        if f == from {
            let _ = (kn_physics::profile::take(), kn_physics::profile::take_counts());
        }
        let start = Instant::now();
        let (mut phys, mut net) = (0.0, 0.0);
        for _ in 0..4 {
            let s = isl.step_once();
            phys += s.physics;
            net += s.networks;
        }
        let ms = start.elapsed().as_secs_f64() * 1e3;
        if (from..to).contains(&f) {
            landing += ms;
        }
        println!("frame {f}: {ms:.3} ms (physics {phys:.3}, networks {net:.3})");
        #[cfg(feature = "profile")]
        if f + 1 == to {
            let n = f64::from(to - from);
            for (name, total, calls) in kn_physics::profile::take() {
                println!("  {name:<32} {:8.3} ms a frame, {calls} calls", total / n);
            }
            for (name, total, calls) in kn_physics::profile::take_counts() {
                println!("  {name:<48} {total:>12} in {calls} calls");
            }
        }
    }
    println!("landing frames {from}..{to}: {landing:.2} ms in all");
}
