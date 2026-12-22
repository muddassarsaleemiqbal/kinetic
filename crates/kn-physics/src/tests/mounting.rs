//! A body on several mounts (`kn-articulation`, `mounts.rs`), each test against a hand calculation: statics by the
//! lever rule, and the coupled heave and pitch of a body on unequal springs (Den Hartog, *Mechanical Vibrations*,
//! 4th ed., 1956, section 3.3; Rao, *Mechanical Vibrations*, 5th ed., 2011, section 5.3).

use kn_math::DVec3;
use kn_units::{Meters, NewtonSecondsPerMeter, NewtonsPerMeter};

use crate::{BodyDesc, BodyId, JointId, Material, Mount, Mounting, Pose, Settings, Shape, World};

const G: f64 = 9.806_65;
/// The block's half extents, m: 0.8 × 0.4 × 0.4 m of steel, 1,004.8 kg.
const HALF: DVec3 = DVec3::new(0.4, 0.2, 0.2);

/// A mount at `at` (the block's axes, from its centre), `ky` upright and `ks` across, damped at `c`.
fn mount(at: DVec3, ky: f64, ks: f64, c: f64) -> Mount {
    Mount {
        at,
        stiffness: [ks, ky, ks].map(NewtonsPerMeter::new),
        damping: [NewtonSecondsPerMeter::new(c); 3],
        ..Mount::default()
    }
}

/// The block at the origin on `mounts`, hung from a small fixed anchor well above; its mass and inertia.
fn block_on(mounts: &[Mount], gravity: f64, velocity: (DVec3, DVec3)) -> (World, BodyId, JointId, f64, DVec3) {
    let mut w = World::new(Settings { gravity: DVec3::NEG_Y * gravity, ..Settings::default() });
    let shape = Shape::cuboid(2.0 * HALF);
    let anchor = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 3.0)))
        .unwrap();
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::IDENTITY);
    (desc.velocity, desc.angular_velocity) = velocity;
    let block = w.add_body(&desc).unwrap();
    // The mounts are given in the parent's coordinates: the anchor's.
    let from_anchor = mounts.iter().map(|m| Mount { at: m.at - DVec3::Y * 3.0, ..*m }).collect::<Vec<_>>();
    let joint = w.add_mounting(anchor, block, &Mounting::new(&from_anchor).unwrap()).unwrap();
    let mass = Material::STEEL.density.value() * shape.volume().value();
    let s = 2.0 * HALF;
    let inertia = DVec3::new(s.y * s.y + s.z * s.z, s.x * s.x + s.z * s.z, s.x * s.x + s.y * s.y) * mass / 12.0;
    (w, block, joint, mass, inertia)
}

/// A block on three unequal mounts, one at its front and two abreast at its back, off its centre of mass: whatever
/// their stiffnesses, each carries what the lever rule gives it (within 0.1 % of the weight), and is stretched by that
/// over its own stiffness. They stand level with its centre, so its tilt shifts no lever arm.
#[test]
fn three_mounts_share_the_weight_by_the_lever_rule() {
    let k = [4e5, 1.5e5, 2.5e5];
    let at = [DVec3::new(0.35, 0.0, 0.0), DVec3::new(-0.25, 0.0, 0.15), DVec3::new(-0.25, 0.0, -0.15)];
    let mounts = [0, 1, 2].map(|i| mount(at[i], k[i], 1e6, 1.5e4));
    let (mut w, _, joint, mass, _) = block_on(&mounts, G, (DVec3::ZERO, DVec3::ZERO));
    for _ in 0..960 {
        w.step();
    }
    let weight = mass * G;
    // Moments about the back pair's line, then the pair halved.
    let front = weight * 0.25 / 0.6;
    let want = [front, 0.5 * (weight - front), 0.5 * (weight - front)];
    for (i, f) in w.mount_forces(joint).iter().enumerate() {
        assert!((f.force.y - want[i]).abs() < 1e-3 * weight, "mount {i}: {:.1} N, hand {:.1} N", f.force.y, want[i]);
        let sag = want[i] / k[i];
        assert!((-f.stretch.y / sag - 1.0).abs() < 5e-3, "mount {i}: {:.3e} m, hand {sag:.3e} m", -f.stretch.y);
    }
}

/// A block on a soft pair in front and a stiff pair behind, 0.35 m either way of its centre, heaves and pitches at
/// once: `m ÿ + (k₁ + k₂) y + a (k₁ − k₂) φ = 0`, `I φ̈ + a (k₁ − k₂) y + a² (k₁ + k₂) φ = 0`. Started in one mode's
/// shape it stays in it and swings at that mode's frequency, the hand 2 × 2's, within 0.4 %, for both modes.
#[test]
fn unequal_mounts_couple_heave_with_pitch() {
    let (a, k1, k2) = (0.35, 2e5, 6e5);
    let pair = |x: f64, k: f64| [0.15, -0.15].map(|z| mount(DVec3::new(x, 0.0, z), 0.5 * k, 1e6, 0.0));
    let mounts = [pair(a, k1), pair(-a, k2)].concat();
    let (_, _, _, m, i) = block_on(&mounts, 0.0, (DVec3::ZERO, DVec3::ZERO));
    // In y and s = √(I/m) φ, both of mass m: the symmetric [[p, q], [q, r]] / m.
    let radius = (i.z / m).sqrt();
    let (p, q, r) = (k1 + k2, a * (k1 - k2) / radius, a * a * (k1 + k2) / (radius * radius));
    let half = (0.25 * (p - r) * (p - r) + q * q).sqrt();
    for lambda in [0.5 * (p + r) - half, 0.5 * (p + r) + half] {
        let omega = (lambda / m).sqrt();
        // The mode's shape: (q, λ − p) in (y, s).
        let size = (q * q + (lambda - p) * (lambda - p)).sqrt();
        let (y, s) = (q / size, (lambda - p) / size);
        let v = 0.05;
        let (mut w, block, ..) = block_on(&mounts, 0.0, (DVec3::Y * v * y, DVec3::Z * v * s / radius));
        let read = |w: &World| {
            let pose = w.pose(block).unwrap();
            let turn = kn_math::rotation_vector(pose.rotation).z * radius;
            (pose.position.y * y + turn * s, turn * y - pose.position.y * s)
        };
        let (h, mut was, mut crossings, mut out, mut top) = (1.0 / 240.0, 0.0, Vec::new(), 0.0_f64, 0.0_f64);
        for step in 1..=720_u32 {
            w.step();
            let (now, other) = read(&w);
            if was < 0.0 && now >= 0.0 {
                crossings.push(h * (f64::from(step) - now / (now - was)));
            }
            was = now;
            (out, top) = (out.max(other.abs()), top.max(now.abs()));
        }
        let swings = f64::from(u32::try_from(crossings.len() - 1).unwrap());
        let period = (crossings.last().unwrap() - crossings.first().unwrap()) / swings;
        let want = std::f64::consts::TAU / omega;
        println!("mode at {:.2} Hz: period {period:.5} s, hand {want:.5} s, strayed {:.2e}", 1.0 / want, out / top);
        assert!((period / want - 1.0).abs() < 4e-3, "period {period:.5} s, hand {want:.5} s");
        assert!(out < 0.02 * top, "strayed into the other mode by {out:.2e} m of {top:.2e} m");
    }
}

/// Two mounts abreast under a block, each with a snubber 5 mm away: under the weight both sag 3 mm, clear of them, and
/// with a couple rolling the block, one reaches its snubber while the other lifts: `x = F / k` below the gap and
/// `g + (F − k g) / (k + kₛ)` past it, `F = ½ W ± M / 2b`. Neither the sag alone nor the roll alone reaches it.
#[test]
fn a_mount_meets_its_snubber_at_its_own_travel() {
    let (b, gap, ks) = (0.18, 5e-3, 1e8);
    let weight = Material::STEEL.density.value() * 8.0 * HALF.x * HALF.y * HALF.z * G;
    let k = 0.5 * weight / 3e-3;
    let mounts = [b, -b].map(|z| {
        let m = Mount { damping: [NewtonSecondsPerMeter::new(3e4); 3], ..mount(DVec3::new(0.0, -0.2, z), k, 5e7, 0.0) };
        Mount {
            travel: [Meters::new(1.0), Meters::new(gap), Meters::new(1.0)],
            snubber: [0.0, ks, 0.0].map(NewtonsPerMeter::new),
            ..m
        }
    });
    let (mut w, block, joint, ..) = block_on(&mounts, G, (DVec3::ZERO, DVec3::ZERO));
    // A couple about x that alone would stretch each mount 4 mm: +z down.
    let moment = k * 4e-3 * 2.0 * b;
    for _ in 0..1440 {
        let force = DVec3::NEG_Y * moment;
        let at = w.pose(block).unwrap().position;
        w.apply_force(block, force, at + DVec3::Z * 0.5);
        w.apply_force(block, -force, at - DVec3::Z * 0.5);
        w.step();
    }
    let loads = w.mount_forces(joint);
    let sunk = 0.5 * weight + moment / (2.0 * b);
    let lifted = 0.5 * weight - moment / (2.0 * b);
    let want = [gap + (sunk - k * gap) / (k + ks), lifted / k];
    for (i, f) in loads.iter().enumerate() {
        println!("mount {i}: {:.4} mm, hand {:.4} mm", -1e3 * f.stretch.y, 1e3 * want[i]);
        assert!((-f.stretch.y - want[i]).abs() < 5e-5, "mount {i}: {:.3e}, hand {:.3e}", -f.stretch.y, want[i]);
    }
}

/// A block thrown on undamped mounts whose snubbers are 1,000 times as stiff as they are, met at every place and turn:
/// the snubbers strike back all it brought and no more, over 5 s of knocking, however stiff they are.
#[test]
fn stiff_snubbers_give_back_no_more_than_they_took() {
    for ks in [1e7, 1e9, 1e12] {
        let mounts: Vec<Mount> = [(0.35, 0.15), (0.35, -0.15), (-0.35, 0.15), (-0.3, -0.15)]
            .map(|(x, z)| {
                mount(DVec3::new(x, -0.2, z), 1e5, 1e5, 0.0).with_snubber(Meters::new(4e-3), NewtonsPerMeter::new(ks))
            })
            .to_vec();
        let start = (DVec3::new(0.1, 0.4, -0.15), DVec3::new(0.3, 0.2, 0.8));
        let (mut w, block, _, m, i) = block_on(&mounts, 0.0, start);
        let energy = |w: &World| {
            let (v, turning) = w.velocity(block).unwrap();
            let own = w.pose(block).unwrap().rotation.inverse() * turning;
            0.5 * m * v.length_squared() + 0.5 * (i * own * own).element_sum()
        };
        let first = energy(&w);
        let (mut top, mut last) = (0.0_f64, 0.0_f64);
        for step in 0..1200 {
            w.step();
            top = top.max(energy(&w) / first);
            if step >= 960 {
                last = last.max(energy(&w) / first);
            }
        }
        println!("snubbers {ks:.0e} N/m: most {top:.3} of the start's kinetic energy, {last:.3} in the last second");
        assert!(top < 1.005, "snubbers of {ks:.0e} N/m gave energy: {top:.3}");
    }
}
