//! A contact's two friction rows solved together on the Coulomb disk (the round 12 review, finding 4).

use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::{ground, joint_here};
use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Shape, World};

/// A 0.2 m steel wheel (0.1 m thick, 98.6 kg) spinning at 20 rad/s on a light aluminium arm hinged about a level
/// axis to a post, the arm holding the wheel's rim on the ground: a brake, the whole rig turned `yaw` about the
/// vertical. Unturned, its contact's first friction direction (−z) is one the hinges forbid, its second (−x) the
/// wheel's spin. Returns the world and the wheel's hinge.
fn braked_wheel(yaw: f64) -> (World, crate::JointId) {
    let mut w = World::default();
    ground(&mut w);
    let q = DQuat::from_rotation_y(yaw);
    let r = 0.2;
    // The arm from a pivot 0.6 m up, 1 m behind, down to the hub: nothing but the rim reaches the ground.
    let (pivot, hub) = (DVec3::new(-1.0, 0.6, 0.15), DVec3::new(0.0, r, 0.15));
    let post = Pose::new(q * pivot, q);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, post)).unwrap();
    let arm_shape = Shape::cuboid(DVec3::new((hub - pivot).length(), 0.04, 0.04));
    let lean = DQuat::from_rotation_arc(DVec3::X, (hub - pivot).normalize());
    let arm_at = Pose::new(q * ((pivot + hub) * 0.5), q * lean);
    let arm = w.add_body(&BodyDesc::dynamic(arm_shape, Material::ALUMINIUM, arm_at)).unwrap();
    let j = joint_here(&w, JointKind::Hinge { limits: None }, post, arm, q * pivot, q * DVec3::Z);
    w.add_joint(post, arm, &j).unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(r) };
    let turn = q * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    // 0.05 mm into the ground: a cylinder placed exactly touching finds no contact in its first step (`rolling.rs`).
    let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(q * DVec3::new(0.0, r - 5e-5, 0.0), turn));
    d.angular_velocity = q * DVec3::Z * 20.0;
    let wheel = w.add_body(&d).unwrap();
    let j = joint_here(&w, JointKind::Hinge { limits: None }, arm, wheel, q * hub, q * DVec3::Z);
    let hinge = w.add_joint(arm, wheel, &j).unwrap();
    w.ignore_contacts(arm, wheel);
    (w, hinge)
}

/// The brake works the same turned about the vertical: Coulomb friction is isotropic, so the rig turned 0.5 rad
/// stops its wheel exactly as the unturned one does. At every step over a quarter second from first contact, the two
/// hinges' angles agree to 1e-9 rad and their rates to 1e-9 rad/s (measured 3e-14 rad and 3e-14 rad/s: rounding), and
/// the brake takes the rate from 20 rad/s to under 1.
///
/// Each rig's brake is also checked against its statics. The wheel turns freely on its hub, so the ground's friction
/// `μ N` decelerates its spin, `ω̇ = μ N r / I` (`I = m r² / 2`), and reaches the arm through the hub as a force: about
/// the pivot (1 m behind the hub, 0.4 m above it) the arm, at rest, balances `N` and the friction's `0.4 μ N` against
/// the wheel's weight on 1 m and its own on 0.5 m, so `N = (m_w + m_a / 2) g / (1 − 0.4 μ)` (self-energising, as a
/// leading-shoe brake is; Shigley's *Mechanical Engineering Design*, 10th ed., section 16-2). While it slides, the
/// measured deceleration is that within 0.5 % (measured 0.05 %).
///
/// Unturned, the contact's first friction direction is one the hinges block: paired with a row of no mass, the old
/// update froze both at their warm start in every biased pass (none at first contact), and updated with the smaller
/// mass it under-relaxed the turned rig's free direction; the two rigs' angles stood 5.6e-3 rad apart (the round 12
/// review, finding 4). Round 14 loosened the rates' agreement to 1 % of what the stop leaves when the turned rig's rate
/// came out 1.4e-9 rad/s off: parry's normal on the ground's face tilted by up to 1.3e-6 rad, a different tilt at each
/// search and heading; a face's points now take the face's own normal (`kn-contact`, `narrow.rs`; the round 14
/// review, risk 6).
#[test]
fn a_braked_wheel_stops_the_same_whichever_way_it_faces() {
    let run = |yaw: f64| {
        let (mut w, hinge) = braked_wheel(yaw);
        let rate = |w: &World| match w.joint_motion(hinge) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => panic!("not a hinge"),
        };
        let mut rates = Vec::new();
        for _ in 0..64 {
            w.step();
            rates.push(rate(&w));
        }
        assert_eq!(w.faults(), 0);
        let at = |n: usize| rates.get(n).map_or(f64::NAN, |r| r.1);
        (rates.clone(), (at(10) - at(50)) / (40.0 * w.settings().step.value()))
    };
    let ((a, slowing_a), (b, slowing_b)) = (run(0.0), run(0.5));
    // Step by step, not only at the end: a transient in one rig that later steps undid would leave the ends equal
    // (the round 15 review, risk 9).
    for (n, (a, b)) in a.iter().zip(&b).enumerate() {
        assert!((a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9, "step {n}: unturned {a:?}, turned {b:?}");
    }
    let end = a.last().copied().unwrap_or_default();
    assert!(end.1.abs() < 1.0, "the brake left the wheel at {} rad/s", end.1);
    let (r, g, mu) = (0.2, 9.81, 0.6);
    let m_w = Material::STEEL.density.value() * core::f64::consts::PI * r * r * 0.1;
    let m_a = Material::ALUMINIUM.density.value() * DVec3::new(1.0, 0.4, 0.0).length() * 0.04 * 0.04;
    let normal = (m_w + 0.5 * m_a) * g / (1.0 - 0.4 * mu);
    let expected = mu * normal * r / (0.5 * m_w * r * r);
    for (rig, slowing) in [("unturned", slowing_a), ("turned", slowing_b)] {
        assert!((slowing / expected - 1.0).abs() < 5e-3, "{rig}: slowing at {slowing} rad/s², statics say {expected}");
    }
}

/// A 0.3 m steel cylinder lying on its curved side with its axis along the fall line of a 20° slope of friction 0.6,
/// welded to a small block that does not touch the slope (so a general tree, which holds forces through its free
/// motion, not a lone body), with an idling rotor on a damped drive, kept awake (`World::wake`) as a running engine's
/// shake keeps a machine, settled for a second: it then holds
/// within 1 mm over 10 s (measured: 9 µm). A round side's friction read the velocity alone, without the free motion's
/// drift that a flat side's anchor cancels, and it crept 47 mm in 10 s (the round 12 review, risk 6).
#[test]
fn a_round_side_on_a_slope_holds() {
    let mut w = World::default();
    let tilt = DQuat::from_rotation_z(20_f64.to_radians());
    let grip = Material { friction: 0.6, ..Material::STEEL };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)), grip, slab)).unwrap();
    let r = 0.3;
    // Its axis (local x) along the slope, lying 0.05 mm into it.
    let start = tilt * DVec3::new(0.0, 0.5 + r - 5e-5, 0.0);
    let shape = Shape::Cylinder { half_length: Meters::new(0.4), radius: Meters::new(r) };
    let body = w.add_body(&BodyDesc::dynamic(shape, grip, Pose::new(start, tilt))).unwrap();
    let on_top = Pose::new(start + tilt * DVec3::new(0.0, r + 0.1, 0.0), tilt);
    let block = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), grip, on_top)).unwrap();
    let weld = joint_here(&w, JointKind::Fixed, body, block, start + tilt * DVec3::new(0.0, r, 0.0), tilt * DVec3::X);
    w.add_joint(body, block, &weld).unwrap();
    // An idling engine's rotor on the block, on a damped drive.
    let rotor_at = Pose::new(start + tilt * DVec3::new(0.0, r + 0.25, 0.0), tilt);
    let rotor = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), grip, rotor_at)).unwrap();
    let axle = joint_here(&w, JointKind::Hinge { limits: None }, block, rotor, rotor_at.position, tilt * DVec3::Y);
    let axle = w.add_joint(block, rotor, &axle).unwrap();
    let idle = crate::Drive::Torque {
        torque: kn_units::NewtonMeters::new(0.0),
        damping: kn_units::NewtonMeterSecondsPerRadian::new(1e-3),
    };
    w.set_joint_drive(axle, idle);
    // Settled for a second (its first steps slide it about 2 mm: three contact points on one body, solved by one
    // biased sweep, take some steps to share the load; recorded in decisions §29), then held for ten.
    for _ in 0..240 {
        w.wake(body);
        w.step();
    }
    let settled = w.pose(body).unwrap().position;
    for _ in 0..2400 {
        w.wake(body);
        w.step();
    }
    assert!(!w.is_asleep(body), "the engine did not keep it awake");
    let crept = (w.pose(body).unwrap().position - settled).length();
    assert!(crept < 1e-3, "it crept {crept} m in 10 s");
    assert_eq!(w.faults(), 0);
}

/// A lone 0.5 m steel box sliding at 4 m/s on level steel ground along the diagonal of its contact's friction axes
/// (`tangents` of +y: −z and −x) slows at `μ g`, friction being a force of at most `μ N` in any direction. The packed
/// solver clamped each axis to `μ N` alone, and on the diagonal the box slowed at `√2 μ g`, 8.37 m/s² against 5.88
/// (#79). Its point's two rows are now one block on the disk, as the general solver's are. Its speed after 0.25 s
/// within 1 % of `v₀ − μ g t` (measured: 3e-6).
#[test]
fn a_box_sliding_on_a_diagonal_slows_at_mu_g() {
    let mut w = World::default();
    let ground = Shape::cuboid(DVec3::new(100.0, 1.0, 100.0));
    w.add_body(&BodyDesc::fixed(ground, Material::STEEL, Pose::at(DVec3::Y * -0.5))).unwrap();
    let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::STEEL, Pose::at(DVec3::Y * 0.2499));
    let along = DVec3::new(1.0, 0.0, 1.0).normalize();
    d.velocity = along * 4.0;
    let boxed = w.add_body(&d).unwrap();
    // Settled on its face for a few steps before the slide is timed.
    for _ in 0..12 {
        w.step();
    }
    let (v0, h) = (w.velocity(boxed).unwrap().0.dot(along), w.settings().step.value());
    for _ in 0..60 {
        w.step();
    }
    let v = w.velocity(boxed).unwrap().0.dot(along);
    let mu = Material::STEEL.friction;
    let expected = v0 - mu * w.settings().g().value() * 60.0 * h;
    assert!((v / expected - 1.0).abs() < 0.01, "slid from {v0} to {v} m/s, expected {expected}");
}

/// A 0.1 m steel ball with a 50 mm steel block welded on top (a composite on the general solver, which holds forces
/// through its free motion), spinning at 30 rad/s about the vertical, pressed by 200 N through its centre onto a free
/// steel slab, in no gravity, for a quarter second: its contact is on its spin axis, so it does not slip. The same
/// with ball, block and slab all moving at 3 m/s along x must do the same, to 1e-9 m (Galilean invariance; round 13
/// review, finding 7): the round slip's start velocity, shifted to where the centre had moved, read `ω × h U` of a
/// common motion `U` as slip, 0.19 m/s of target at 240 Hz.
#[test]
fn a_round_contact_slips_the_same_in_a_moving_frame() {
    let run = |u: f64| {
        let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
        let r = 0.1;
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(1.0, 0.1, 1.0)), Material::STEEL, Pose::IDENTITY);
        desc.velocity = DVec3::X * u;
        let slab = w.add_body(&desc).unwrap();
        let centre = DVec3::Y * (0.05 + r - 1e-4);
        let mut desc = BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(r) }, Material::STEEL, Pose::at(centre));
        desc.velocity = DVec3::X * u;
        desc.angular_velocity = DVec3::Y * 30.0;
        let ball = w.add_body(&desc).unwrap();
        desc.shape = Shape::cuboid(DVec3::splat(0.05));
        desc.pose = Pose::at(centre + DVec3::Y * (r + 0.025));
        let block = w.add_body(&desc).unwrap();
        let weld = joint_here(&w, JointKind::Fixed, ball, block, centre + DVec3::Y * r, DVec3::X);
        w.add_joint(ball, block, &weld).unwrap();
        for _ in 0..60 {
            w.apply_force(ball, DVec3::Y * -200.0, w.pose(ball).unwrap().position);
            w.step();
        }
        let across = w.pose(ball).unwrap().position - w.pose(slab).unwrap().position;
        (across.x, across.z)
    };
    let (still, moving) = (run(0.0), run(3.0));
    assert!(still.1.abs() < 1e-9 && still.0.abs() < 1e-9, "at rest the ball slid {still:?} m");
    assert!(
        (moving.0 - still.0).abs() < 1e-9 && (moving.1 - still.1).abs() < 1e-9,
        "moving, the ball slid {moving:?} m against {still:?} at rest"
    );
}

/// A 0.1 m steel ball slid across steel ground at 2 m/s for six steps, its friction holding a kept impulse, then grafted at its
/// pose onto a vertical slider from a post and held up by exactly its weight (round 13 review, finding 8). Its
/// contact with the ground stays, unloaded, and both its friction directions are now ones the slider forbids: rows of
/// no mass, skipped by the sweeps, kept their impulses at zero normal force, and the readout put them on the slider.
/// Every point keeps `|λ_t| ≤ μ λ_n` (to 1e-12 N·s), and the slider carries nothing sideways (under 1e-6 N).
#[test]
fn a_blocked_friction_row_keeps_no_impulse_past_its_normal() {
    let mut w = World::default();
    ground(&mut w);
    let r = 0.1;
    let mut desc =
        BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(r) }, Material::STEEL, Pose::at(DVec3::Y * (r - 1e-5)));
    desc.velocity = DVec3::X * 2.0;
    let ball = w.add_body(&desc).unwrap();
    // Still sliding: it rolls only after `2 v₀ / (7 μ g)`, about 0.1 s.
    for _ in 0..6 {
        w.step();
    }
    let kept = w.contacts.points().iter().map(|p| p.lambda_t[0].abs() + p.lambda_t[1].abs()).fold(0.0, f64::max);
    assert!(kept > 0.0, "no friction impulse kept while sliding");
    let at = w.pose(ball).unwrap().position;
    let post = Shape::cuboid(DVec3::splat(0.05));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at + DVec3::Y * 0.5))).unwrap();
    w.ignore_contacts(post, ball);
    let d = joint_here(&w, JointKind::Slider { limits: None }, post, ball, at, DVec3::Y);
    let slider = w.add_joint(post, ball, &d).unwrap();
    let weight = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * r.powi(3) * 9.806_65;
    for _ in 0..12 {
        w.apply_force(ball, DVec3::Y * weight, w.pose(ball).unwrap().position);
        w.step();
    }
    let over = w
        .contacts
        .points()
        .iter()
        .map(|p| p.lambda_t[0].hypot(p.lambda_t[1]) - p.friction * p.lambda_n.max(0.0))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(over < 1e-12, "a point's friction impulse is {over} N·s past its normal's limit");
    let load = w.joint_load(slider).unwrap();
    let sideways = load.force.y.hypot(load.force.z);
    assert!(sideways < 1e-6, "the slider carries {sideways} N sideways");
}

/// A steel plate (1 m square, 20 mm thick) sliding at `v` and spinning at `ω` about the vertical on concrete (μ 0.6)
/// takes each contact point's own Coulomb friction: over a step, the change of its momentum and of its spin is the sum
/// of `−μ λ_n,i ŝ_i` over its points and of its moments, `ŝ_i` the point's slip at the step's end velocities (the solve
/// is implicit) about its anchor as the step began, and `λ_n,i` its normal impulse, to 0.2 % of `μ Σ λ_n` (and of that times the half-width for the spin).
/// The spin-to-slide ratios run from pure sliding (whose friction has no twist at all: every point slides the same way)
/// through mixed to pure spin. The patch once clamped its force to `μ Σ λ_n` and its twist to `μ Σ λ_n,i d_i` apart,
/// a wrench no friction within each point's own disk gives: at a slight spin on a slide it took the whole twist
/// bound and stopped the spin within a step (the round 14 review, finding 2).
#[test]
fn a_plate_sliding_and_spinning_takes_each_points_coulomb_friction() {
    for (v, spin) in [(1.0, 0.0), (1.0, 0.05), (1.0, 0.5), (1.0, 2.0), (1.0, 8.0), (0.0, 4.0)] {
        let mut w = World::default();
        ground(&mut w);
        let half = DVec3::new(0.5, 0.01, 0.5);
        let shape = Shape::cuboid(half * 2.0);
        let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, half.y - 5e-5, 0.0)));
        d.velocity = DVec3::X * v;
        d.angular_velocity = DVec3::Y * spin;
        let plate = w.add_body(&d).unwrap();
        w.step();
        w.step();
        let (v0, w0) = w.velocity(plate).unwrap();
        // The rows act at each anchor as it stood when the substep began.
        let pose = w.pose(plate).unwrap();
        w.step();
        let (v1, w1) = w.velocity(plate).unwrap();
        let mass = Material::STEEL.density.value() * 8.0 * half.x * half.y * half.z;
        let inertia = mass * (4.0 * half.x * half.x + 4.0 * half.z * half.z) / 12.0;
        let mu = 0.6;
        let (mut force, mut torque, mut load) = (DVec3::ZERO, 0.0, 0.0);
        for c in w.contacts.points() {
            let r = pose.transform_point(c.local_b) - pose.position;
            let slip = v1 + w1.cross(r);
            let f = -DVec3::new(slip.x, 0.0, slip.z).normalize_or_zero() * mu * c.lambda_n;
            force += f;
            torque += r.cross(f).y;
            load += c.lambda_n;
        }
        let (dp, dl) = ((v1 - v0) * mass, (w1.y - w0.y) * inertia);
        let scale = mu * load;
        assert!(load > 0.0 && w.unsettled() == 0, "v {v} ω {spin}: load {load}, {} unsettled", w.unsettled());
        assert!(
            (dp.x - force.x).abs() < 2e-3 * scale && (dp.z - force.z).abs() < 2e-3 * scale,
            "v {v} ω {spin}: momentum changed {dp:?}, Coulomb gives {force:?} (μ Σ λ_n {scale})"
        );
        assert!(
            (dl - torque).abs() < 2e-3 * scale * half.x,
            "v {v} ω {spin}: spin's momentum changed {dl}, Coulomb gives {torque} (μ Σ λ_n d {})",
            scale * half.x
        );
    }
}

/// A joint held by dry friction against a steady drive does not creep. A 1 m steel arm (100 mm square, 78.5 kg,
/// 26.2 kg·m² about its end) on a hinge to a fixed post, in no gravity, with 10 N·m of breakaway friction, driven by a
/// constant 5 N·m for 60 s: the friction holds it (Coulomb: `|τ| < τ_breakaway`), so it stays where it started, to
/// 1 µrad. Its rows were velocity-only: the free motion turned the held hinge `½ α h²` a substep (α = τ / I), which
/// no row took back, so it crept on at a steady rate (the tyre spike's brake rolled 854 mm back so, and the core's
/// joint friction rows were found to share it; `spikes/tyre/RESULTS.md`). With 12 N·m of drive, past the friction,
/// it slips, its rate after 1 s `(12 − 10) / I · 1 s` within 0.1 % (its angle lags the hand figure by the friction
/// impulse's first-order `½ (τ_f / I) h t`, 2 %, as a sliding row's always has).
#[test]
fn a_hinge_held_by_friction_against_a_drive_does_not_creep() {
    for (drive, holds) in [(12.0, false), (5.0, true)] {
        let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
        let post = Shape::cuboid(DVec3::splat(0.2));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * 2.0))).unwrap();
        let arm = Shape::cuboid(DVec3::new(1.0, 0.1, 0.1));
        let arm = w.add_body(&BodyDesc::dynamic(arm, Material::STEEL, Pose::at(DVec3::new(0.6, 2.0, 0.0)))).unwrap();
        w.ignore_contacts(post, arm);
        let mut d = joint_here(&w, JointKind::Hinge { limits: None }, post, arm, DVec3::new(0.1, 2.0, 0.0), DVec3::Z);
        d.friction =
            crate::JointFriction { torque: kn_units::NewtonMeters::new(10.0), ..crate::JointFriction::default() };
        let hinge = w.add_joint(post, arm, &d).unwrap();
        let torque = crate::Drive::Torque {
            torque: kn_units::NewtonMeters::new(drive),
            damping: kn_units::NewtonMeterSecondsPerRadian::new(0.0),
        };
        let angle = |w: &World| match w.joint_motion(hinge) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => f64::NAN,
        };
        let rate = |w: &World| match w.joint_motion(hinge) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => f64::NAN,
        };
        let steps = if holds { 240 * 60 } else { 240 };
        let mut most = 0.0_f64;
        for _ in 0..steps {
            w.set_joint_drive(hinge, torque);
            w.step();
            most = most.max(angle(&w).abs());
        }
        // About its end: `m (L² + b²) / 12 + m (L / 2)²` (Meriam & Kraige, *Dynamics*, table D/4).
        let inertia = 78.5 * (1.0 + 0.01) / 12.0 + 78.5 * 0.25;
        if holds {
            assert!(most < 1e-6, "held by friction, the hinge crept {most} rad in 60 s");
        } else {
            let expected = (drive - 10.0) / inertia;
            assert!(
                (rate(&w) / expected - 1.0).abs() < 1e-3,
                "turning at {} rad/s after 1 s, {expected} expected",
                rate(&w)
            );
        }
    }
}

/// The soil spike's finding (`kn-couple`'s gauge): a drive line `F − c v` on a joint held still must give the joint
/// `F`, as a network that commits from the joint's motion (`kn-couple`, `Port::settle`: its mean rate over the step,
/// zero at rest) reckons it. A 0.2 m, 62.8 kg steel carriage on a slider, in no gravity, driven by 2 kN with damping
/// 200 kN·s/m (a cylinder's `A² / G`) into a fixed wall 1 mm ahead: once it rests on the wall, the wall pushes back
/// with the drive's 2 kN within 0.1 %, and the carriage stands still. The damper read each Runge-Kutta stage's own
/// rate, which grows through the free motion by the acceleration the wall will take back: on average `½ a h`, beside
/// the `c h a` the implicit armature already takes, and the wall was given 1.29 kN.
#[test]
fn a_held_slider_is_given_its_drive_lines_whole_effort() {
    let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    let wall = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(0.2, 1.0, 1.0)),
            Material::STEEL,
            Pose::at(DVec3::new(0.201, 1.0, 0.0)),
        ))
        .unwrap();
    let cart = Shape::cuboid(DVec3::splat(0.2));
    let cart = w.add_body(&BodyDesc::dynamic(cart, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    w.ignore_contacts(post, cart);
    let d = joint_here(&w, JointKind::Slider { limits: None }, post, cart, DVec3::Y, DVec3::X);
    let slider = w.add_joint(post, cart, &d).unwrap();
    let drive = crate::Drive::Force {
        force: kn_units::Newtons::new(2000.0),
        damping: kn_units::NewtonSecondsPerMeter::new(200_000.0),
    };
    let travel = |w: &World| match w.joint_motion(slider) {
        Some(JointMotion::Sliding { travel, .. }) => travel.value(),
        _ => f64::NAN,
    };
    let mut loads = Vec::new();
    let mut last = travel(&w);
    for step in 0..480 {
        w.set_joint_drive(slider, drive);
        w.step();
        let now = travel(&w);
        if step >= 240 {
            let index = w.load_index();
            w.indexed_loads(&index, wall, &mut loads);
            let pushed: f64 = loads.iter().map(|l| l.force.x).sum();
            let moved = (now - last).abs();
            assert!(moved < 1e-9, "step {step}: the held carriage moved {moved} m");
            assert!(
                (pushed / 2000.0 - 1.0).abs() < 1e-3,
                "step {step}: the wall took {pushed} N of the drive's 2000 N"
            );
        }
        last = now;
    }
}

/// A ball joint held by dry friction against a steady torque does not creep (the one-axis case above, for a ball; the
/// tyre spike's finding). The same 1 m steel arm on a ball to a fixed post, in no gravity, with 10 N·m of breakaway
/// friction, turned by a constant 5 N·m couple about an oblique axis (each axis's share under its friction) for 60 s:
/// the friction holds it, so it stays where it started, to 1 µrad. On its velocity rows alone the free motion turned
/// it `½ α h²` a substep, which no row took back.
#[test]
fn a_ball_held_by_friction_against_a_torque_does_not_creep() {
    let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
    let post = Shape::cuboid(DVec3::splat(0.2));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * 2.0))).unwrap();
    let arm = Shape::cuboid(DVec3::new(1.0, 0.1, 0.1));
    let arm = w.add_body(&BodyDesc::dynamic(arm, Material::STEEL, Pose::at(DVec3::new(0.6, 2.0, 0.0)))).unwrap();
    w.ignore_contacts(post, arm);
    let mut d = joint_here(&w, JointKind::Ball, post, arm, DVec3::new(0.1, 2.0, 0.0), DVec3::X);
    d.friction = crate::JointFriction { torque: kn_units::NewtonMeters::new(10.0), ..crate::JointFriction::default() };
    w.add_joint(post, arm, &d).unwrap();
    let start = w.pose(arm).unwrap().rotation;
    // 5 N·m about (1, 2, 2)/3 as a couple of ±5 N at ±0.5 m about the arm's centre: no net force.
    let axis = DVec3::new(1.0, 2.0, 2.0) / 3.0;
    let mut most = 0.0_f64;
    for _ in 0..240 * 60 {
        let p = w.pose(arm).unwrap();
        let lever = axis.any_orthonormal_vector() * 0.5;
        let force = axis.cross(lever).normalize() * 5.0;
        w.apply_force(arm, force, p.position + lever);
        w.apply_force(arm, -force, p.position - lever);
        w.step();
        let turned = (w.pose(arm).unwrap().rotation * start.inverse()).to_axis_angle().1;
        most = most.max(turned.abs().min((core::f64::consts::TAU - turned).abs()));
    }
    assert!(most < 1e-6, "held by friction, the ball crept {most} rad in 60 s");
}

/// A 62.8 kg lump on a massless arm hinged a metre away, its hinge's dry friction 562 N·m of the 616 N·m its weight puts
/// on it, falls from rest at `α = (m g L − T) / I` with `I = m (L² + s² / 6)`: its rate is `α t` and its angle
/// `½ α t²`, forward from the first step. Its angle set off backwards, and stayed short of its rate's by `½ h T / I`.
#[test]
fn a_hinge_breaks_away_the_way_it_is_pushed() {
    let mut w = World::default();
    let (side, torque) = (0.2_f64, 562.0);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let lump = Pose::at(DVec3::X);
    let lump = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, lump)).unwrap();
    let mut desc = joint_here(&w, JointKind::Hinge { limits: None }, post, lump, DVec3::ZERO, DVec3::NEG_Z);
    desc.friction.torque = kn_units::NewtonMeters::new(torque);
    let hinge = w.add_joint(post, lump, &desc).unwrap();
    let mass = side.powi(3) * 7850.0;
    let alpha = (mass * 9.806_65 - torque) / (mass * (1.0 + side * side / 6.0));
    let step = w.settings().step.value();
    for k in 1..=48 {
        w.step();
        let t = f64::from(k) * step;
        let Some(JointMotion::Turning { angle, rate }) = w.joint_motion(hinge) else { panic!("a hinge") };
        // The arm it falls on shortens by cos θ: under 1 part in 4,000 by the end, on 11 times the excess.
        assert!((rate.value() / (alpha * t) - 1.0).abs() < 2e-3, "{rate:?} at {t}");
        assert!((angle.value() / (0.5 * alpha * t * t) - 1.0).abs() < 2e-3, "{angle:?} at {t}");
    }
}

/// A steel ball of 0.2 m on a ball joint to a fixed post, in no gravity, the joint a tree's or closing a loop, with `torque` of
/// dry friction in N·m, spinning at `rate`: the world, the ball and its moment of inertia about any axis.
fn spinner(looped: bool, torque: f64, rate: DVec3) -> (World, crate::BodyId, f64) {
    let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let ball = Shape::Sphere { radius: Meters::new(0.2) };
    let ball = BodyDesc { angular_velocity: rate, ..BodyDesc::dynamic(ball, Material::STEEL, Pose::IDENTITY) };
    let ball = w.add_body(&ball).unwrap();
    w.ignore_contacts(post, ball);
    let mut d = joint_here(&w, JointKind::Ball, post, ball, DVec3::ZERO, DVec3::X);
    if looped {
        let _ = w.add_joint(post, ball, &d).unwrap();
    }
    d.friction =
        crate::JointFriction { torque: kn_units::NewtonMeters::new(torque), ..crate::JointFriction::default() };
    let _ = w.add_joint(post, ball, &d).unwrap();
    let mass = 4.0 / 3.0 * core::f64::consts::PI * 0.2_f64.powi(3) * Material::STEEL.density.value();
    (w, ball, 0.4 * mass * 0.2 * 0.2)
}

/// A ball joint's dry friction is one torque of `T`, however it turns: it points against the turn. A steel ball of 263 kg that
/// spins about an oblique axis is slowed at `T / I` about that same axis, and stands still `I w / T` later. Bounded about
/// each of three axes for itself, the friction was up to 1.73 times what the joint has, and turned the axis on its way.
#[test]
fn a_balls_friction_is_one_torque_against_its_turn() {
    for looped in [false, true] {
        let way = DVec3::new(3.0, 4.0, 12.0) / 13.0;
        let (mut w, ball, inertia) = spinner(looped, 40.0, way * 10.0);
        let slows = 40.0 / inertia;
        for step in 1..=240 {
            w.step();
            let spin = w.velocity(ball).unwrap().1;
            let hand = way * (10.0 - slows * f64::from(step) / 240.0);
            assert!((spin - hand).length() < 0.02, "loop {looped}, step {step}: it turns at {spin}, by hand {hand}");
        }
        for _ in 0..240 * 2 {
            w.step();
        }
        let left = w.velocity(ball).unwrap().1.length();
        assert!(left < 1e-9, "loop {looped}: it still turns at {left}");
    }
}

/// What spins one way gives way to any push the other: a ball that spins at 20 rad/s in a joint with 40 N·m of friction, pushed
/// across its spin by a tenth of that torque, turns that way until the friction's share there is that tenth, at 2 rad/s. Held
/// about each axis for itself it never moved.
#[test]
fn a_ball_that_spins_gives_way_across_its_spin() {
    for looped in [false, true] {
        let (mut w, ball, _) = spinner(looped, 40.0, DVec3::X * 20.0);
        for _ in 0..240 * 6 {
            // The spin kept up, and 4 N·m across it.
            for (torque, lever) in [(DVec3::X * 40.0, DVec3::Y), (DVec3::Y * 4.0, DVec3::Z)] {
                // Two forces as far to either side of its middle.
                let force = torque.cross(lever) * 0.5;
                w.apply_force(ball, force, lever);
                w.apply_force(ball, -force, -lever);
            }
            w.step();
        }
        let spin = w.velocity(ball).unwrap().1;
        let share = spin.y / spin.length();
        assert!((share - 0.1).abs() < 0.01, "loop {looped}: it turns at {spin}");
    }
}
