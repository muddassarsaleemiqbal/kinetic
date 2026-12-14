//! How far the pickups' crates move against their chassis in full detail, and how far cargo merging (plan P5) puts
//! each crate from where full detail puts it. `cargo run --release -p kn-stress --example cargo_drift -- [seconds]`.
//! Each rig's bodies are its chassis, cab, four arms and wheels, 40 chain links and 96 crates, in that order, after
//! the ground.

use kn_math::DVec3;
use kn_stress::Scene;

const PER_RIG: usize = 146;
const FIRST_CRATE: usize = 50;

/// Every crate's position in its chassis's frame across all pickup islands.
fn in_chassis(scene: &kn_stress::implicit::scene::ImplicitScene) -> Vec<DVec3> {
    let mut out = Vec::new();
    for island in 0..scene.island_count() {
        // Body 0 is the ground; body 1 is the chassis; bodies 51..147 are the 96 crates.
        let Some(chassis) = scene.body_pose(island, 1) else { continue };
        let inv = chassis.inverse();
        for c in (1 + FIRST_CRATE)..(1 + PER_RIG) {
            out.push(scene.body_pose(island, c).map_or(DVec3::ZERO, |p| inv.transform_point(p.position)));
        }
    }
    out
}

fn stats(label: &str, d: &[f64]) {
    let mut s = d.to_vec();
    s.sort_by(f64::total_cmp);
    // The value `q` thousandths of the way up the sorted list.
    let at = |q: usize| s.get(s.len().saturating_sub(1) * q / 1000).copied().unwrap_or(0.0) * 1e3;
    let over = |m: f64| s.iter().filter(|&&x| x > m).count();
    println!(
        "{label}: median {:.2} mm, 90 % {:.2} mm, 99 % {:.2} mm, max {:.1} mm; over 1 cm {}, over 10 cm {} of {}",
        at(500),
        at(900),
        at(990),
        at(1000),
        over(0.01),
        over(0.1),
        s.len()
    );
}

fn main() {
    let secs: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(4);
    let steps = secs * 240;
    let mut runs = Vec::new();
    for cargo in [false, true] {
        let mut scene = kn_stress::implicit::scene::pickups(1, 1);
        scene.set_cargo(cargo);
        let t = std::time::Instant::now();
        let mut start = Vec::new();
        let mut window = std::time::Instant::now();
        for n in 0..steps {
            scene.step();
            if n + 1 == 240 {
                start = in_chassis(&scene);
            }
            if (n + 1) % 240 == 0 {
                let (merged, _, splits) = scene.cargo_counts();
                println!(
                    "  second {}: {:.1} ms a step, merged {merged}, cuts {splits}",
                    (n + 1) / 240,
                    window.elapsed().as_secs_f64() * 1e3 / 240.0,
                );
                window = std::time::Instant::now();
            }
        }
        let ms = t.elapsed().as_secs_f64() * 1e3 / f64::from(steps);
        let end = in_chassis(&scene);
        let moved: Vec<f64> = start.iter().zip(&end).map(|(a, b)| (*b - *a).length()).collect();
        let (merged, merges, splits) = scene.cargo_counts();
        println!("cargo {cargo}: {ms:.1} ms a step, merged {merged}, merges {merges}, splits {splits}");
        stats(&format!("  moved against the chassis from 1 s to {secs} s"), &moved);
        runs.push(end);
    }
    if let [full, merged] = runs.as_slice() {
        let apart: Vec<f64> = full.iter().zip(merged).map(|(a, b)| (*b - *a).length()).collect();
        stats(&format!("merged against full detail at {secs} s, in the chassis frame"), &apart);
    }
}
