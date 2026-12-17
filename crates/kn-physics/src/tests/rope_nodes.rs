//! A rope's mass nodes (#104, `kn-rope`'s `nodes.rs`): a slack span hangs to its catenary; splitting nodes in and
//! merging them out keeps the rope's length, its momentum and its energy; a hook swinging on a noded rope gains no
//! energy; a taut hoist takes no nodes; and a world of noded ropes saves and restores bit for bit.

use super::rope_limits::{block, fixed, winch, wound};
use super::sixtieth;
use kn_math::DVec3;
use kn_units::{KilogramsPerMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use crate::{Anchor, BodyId, Drive, JointDesc, JointKind, Pose, RopeDesc, RopeId, World};

/// The cranes' 40 mm hoist rope: 5.7 kg/m (§107), `E A` 73 MN (`ropes.rs`).
const KG_M: f64 = 5.7;
const EA: f64 = 7.3e7;

/// A rope made fast from `a` to `b` at their centres, laid at `tension`, its retardation `tau`.
fn line(a: BodyId, b: BodyId, tension: f64, tau: f64) -> RopeDesc {
    RopeDesc {
        start: (a, Anchor::Point(DVec3::ZERO)),
        sheaves: Vec::new(),
        end: (b, DVec3::ZERO),
        diameter: Meters::new(0.04),
        mass: KilogramsPerMeter::new(KG_M),
        stiffness: Newtons::new(EA),
        retardation: Seconds::new(tau),
        tension: Newtons::new(tension),
    }
}

/// The world's momentum and energy as the solver moves them: every link's, mass nodes included (parked ones left
/// out: they are off every rope), the potential energy of each span's weight hung on an end that is no mass node (a
/// weight without inertia, §107, which carries no momentum), and the spans' stretch.
fn tally(w: &World) -> (DVec3, f64) {
    let g = w.settings.gravity;
    let (mut p, mut e) = (DVec3::ZERO, 0.0);
    let parked = |t: &kn_articulation::Tree| t.links.first().is_some_and(|l| w.rope_nodes.parked.contains(&l.body));
    for t in w.trees.iter().filter(|t| !parked(t)) {
        e += t.kinetic_energy();
        for (i, l) in t.links.iter().enumerate() {
            p += t.point_velocity(i, l.pose.position) * l.mass;
            e -= l.mass * g.dot(l.pose.position);
        }
    }
    let pose = |b: usize| w.pose_of(b);
    for r in &w.ropes {
        for k in (0..r.segments.len()).filter(|&k| r.live(k)) {
            let (Some(s), Some(j)) = (r.segments.get(k), r.next_on(k)) else { continue };
            let span = r.span(k, &pose);
            let stretch = (span.length() - s.free).max(0.0);
            e += 0.5 * r.stiffness / s.free * stretch * stretch;
            for (i, at) in [(k, span.a), (j, span.b)] {
                if !r.is_mass(i) {
                    e -= 0.5 * r.mass(k) * g.dot(at);
                }
            }
        }
    }
    (p, e)
}

/// A catenary's sag at mid-span with its ends level `span` apart, of unstretched length `length`, weight `w` a metre
/// and stiffness `ea`: the elastic catenary (Irvine, *Cable Structures*, 1981, chapter 2, eqs. 2.4 and 2.5), its
/// horizontal tension `H` found from `span = H L₀ / E A + 2 (H / w) asinh(V / H)`, `V = w L₀ / 2`, its sag
/// `w L₀² / (8 E A) + (H / w) (√(1 + (V/H)²) − 1)`.
fn catenary_sag(span: f64, length: f64, w: f64, ea: f64) -> f64 {
    let v = 0.5 * w * length;
    let reach = |h: f64| h * length / ea + 2.0 * (h / w) * (v / h).asinh();
    let (mut lo, mut hi) = (1e-3, 1e9);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if reach(mid) < span { lo = mid } else { hi = mid }
    }
    let h = 0.5 * (lo + hi);
    w * length * length / (8.0 * ea) + (h / w) * ((1.0 + (v / h).powi(2)).sqrt() - 1.0)
}

/// A rope of 26 m between two points level and 24 m apart: laid straight from a fixed point to a block 26 m out, which
/// is then drawn in to 24 m over 10 s, the rope sagging as it comes, and welded to the ground there. Returns the world
/// and the rope.
fn slack_span(tau: f64) -> (World, RopeId) {
    let mut w = World::default();
    let left = fixed(&mut w, DVec3::new(-12.0, 20.0, 0.0));
    let right = block(&mut w, DVec3::new(14.0, 20.0, 0.0), 100.0);
    let id = w.add_rope(&line(left, right, 0.0, tau)).unwrap();
    for f in 1..=600 {
        let x = 14.0 - 2.0 * f64::from(f) / 600.0;
        let v = if f < 600 { DVec3::new(-0.2, 0.0, 0.0) } else { DVec3::ZERO };
        w.teleport(right, Pose::at(DVec3::new(x, 20.0, 0.0)), v, DVec3::ZERO).unwrap();
        sixtieth(&mut w);
    }
    w.teleport(right, Pose::at(DVec3::new(12.0, 20.0, 0.0)), DVec3::ZERO, DVec3::ZERO).unwrap();
    let base = fixed(&mut w, DVec3::new(12.0, 20.0, 1.0));
    w.add_joint(base, right, &JointDesc::new(JointKind::Fixed, DVec3::new(0.0, 0.0, -1.0), DVec3::ZERO, DVec3::X))
        .unwrap();
    (w, id)
}

/// A slack 26 m span of 5.7 kg/m rope between two points level and 24 m apart hangs on mass nodes to its catenary's
/// sag, 4.365 m (Irvine's elastic catenary): within 0.5 %, the lowest point of its path over the last 2 s of 10 after
/// it was drawn in. A chain of straight sub-spans hangs a little off the curve: its nodes on it, its lowest point a
/// node, and its sub-spans near the bottom, which sag least across, the longest (`SPLIT_RATIO`). Its nodes are hidden
/// from the world's bodies, and its length is kept to 1e-9 m.
#[test]
fn a_slack_span_hangs_to_its_catenary() {
    let (mut w, id) = slack_span(0.02);
    let bodies = w.bodies().count();
    let length = w.rope_length(id).unwrap().value();
    let expected = catenary_sag(24.0, length, KG_M * w.settings().g().value(), EA);
    let mut path = Vec::new();
    let (mut sag, frames, last) = (0.0, 600, 120);
    for n in 0..frames {
        sixtieth(&mut w);
        if n >= frames - last {
            path.clear();
            w.rope_path(id, &mut path);
            let low = path.iter().map(|p| p.y).fold(f64::MAX, f64::min);
            sag += (20.0 - low) / f64::from(last);
        }
        let drift = w.rope_length(id).unwrap().value() - length;
        assert!(drift.abs() < 1e-9, "the rope's length changed by {drift} m");
    }
    let nodes = w.rope_mass_nodes(id);
    assert!(nodes >= 15, "{nodes} mass nodes");
    assert_eq!(w.bodies().count(), bodies);
    assert!((sag / expected - 1.0).abs() < 5e-3, "sags {sag} m on {nodes} nodes against the catenary's {expected} m");
    assert_eq!(w.faults(), 0);
}

/// Two free bodies thrown apart under gravity on a slack 10 m rope: each split of their span, down to 0.625 m, keeps
/// the rope's length to 1e-9 m and the world's momentum as the solver moves it (to 1e-9 of its size), its energy
/// never higher. Then, gravity off, the nodes moving against one another are merged into their neighbours where that
/// gains no energy: the momentum is kept to 1e-9, the energy never higher, and the energy sticking lost given back,
/// so that only the stretch the merges give up is lost (under 1e-4 of the energy).
#[test]
fn splitting_and_merging_nodes_keep_the_rope_its_momentum_and_energy() {
    let mut w = World::default();
    let a = block(&mut w, DVec3::new(0.0, 20.0, 0.0), 200.0);
    let b = block(&mut w, DVec3::new(10.0, 20.0, 0.0), 300.0);
    let id = w.add_rope(&line(a, b, 0.0, 0.002)).unwrap();
    w.teleport(a, Pose::at(DVec3::new(0.0, 20.0, 0.0)), DVec3::new(1.0, 2.0, 0.0), DVec3::ZERO).unwrap();
    w.teleport(b, Pose::at(DVec3::new(10.0, 20.0, 0.0)), DVec3::new(-1.0, 0.0, 3.0), DVec3::ZERO).unwrap();
    let length = w.rope_length(id).unwrap().value();
    let check = |w: &World, before: (DVec3, f64), what: &str| {
        let after = tally(w);
        let scale = before.0.length() + 1.0;
        assert!((after.0 - before.0).length() < 1e-9 * scale, "{what}: momentum {:?} to {:?}", before.0, after.0);
        assert!(after.1 <= before.1 + 1e-9 * before.1.abs(), "{what}: energy {} to {}", before.1, after.1);
        let drift = w.rope_length(id).unwrap().value() - length;
        assert!(drift.abs() < 1e-9, "{what}: the rope's length changed by {drift} m");
    };
    for _ in 0..6 {
        let before = tally(&w);
        w.update_rope_nodes();
        check(&w, before, "split");
    }
    assert_eq!(w.rope_mass_nodes(id), 15);
    for _ in 0..60 {
        w.step();
    }
    w.settings.gravity = DVec3::ZERO;
    let nodes = w.rope_mass_nodes(id);
    let before = tally(&w);
    w.update_rope_nodes();
    check(&w, before, "merge");
    let lost = before.1 - tally(&w).1;
    assert!(lost < 1e-4 * before.1, "the merges lost {lost} J of {} J", before.1);
    let left = w.rope_mass_nodes(id);
    assert!(left < nodes, "{nodes} nodes before the merge, {left} after");
    assert_eq!(w.faults(), 0);
}

/// A 50 kg hook swinging on 20 m of 5.7 kg/m rope (114 kg) from a fixed point, let go at rest 0.5 rad out: its rope
/// hangs on mass nodes, split at rest before it is let go, and over 10 s the hook, the nodes, the rope's stretch and
/// its weight at the hook gain no energy (within 1e-3 of the swing's: the solver holds the rope's stretch as a damped
/// spring, and its energy as the elastic formula reads it wanders a little), its length kept to 1e-9 m.
#[test]
fn a_hook_swinging_on_a_noded_rope_gains_no_energy() {
    let mut w = World::default();
    let g = w.settings().g().value();
    let top = DVec3::new(0.0, 25.0, 0.0);
    let anchor = fixed(&mut w, top);
    let (kg, fall, out) = (50.0, 20.0, 0.5_f64);
    let hook = block(&mut w, top + DVec3::new(fall * out.sin(), -fall * out.cos(), 0.0), kg);
    let id = w.add_rope(&line(anchor, hook, (kg + 0.5 * KG_M * fall) * g * out.cos(), 0.002)).unwrap();
    while {
        let n = w.rope_mass_nodes(id);
        w.update_rope_nodes();
        w.rope_mass_nodes(id) > n
    } {}
    let nodes = w.rope_mass_nodes(id);
    assert!(nodes >= 7, "{nodes} mass nodes");
    let length = w.rope_length(id).unwrap().value();
    let start = tally(&w).1;
    let swing = (kg + KG_M * fall) * g * fall * (1.0 - out.cos());
    let mut most = f64::MIN;
    for _ in 0..600 {
        sixtieth(&mut w);
        most = most.max(tally(&w).1 - start);
        let drift = w.rope_length(id).unwrap().value() - length;
        assert!(drift.abs() < 1e-9, "the rope's length changed by {drift} m");
    }
    assert!(
        most < 1e-3 * swing,
        "gained {most} J of a {swing} J swing on {nodes} nodes ({} now)",
        w.rope_mass_nodes(id)
    );
    assert_eq!(w.faults(), 0);
}

/// The cranes' case: a 5 t hook hoisted on 26 m of 5.7 kg/m rope plumb under a winch takes no mass nodes (its sag
/// ratio is nil), so a scene of taut hoists keeps its results.
#[test]
fn a_taut_hoist_takes_no_nodes() {
    let mut w = World::default();
    let g = w.settings().g().value();
    let drum_at = DVec3::new(0.0, 30.0, 0.0);
    let (drum, hinge, r) = winch(&mut w, drum_at);
    let (kg, fall) = (5000.0, 26.0);
    let hook = block(&mut w, drum_at + DVec3::new(r, -fall, 0.0), kg);
    let id = w.add_rope(&wound(drum, 40.0, hook, KG_M, (kg + KG_M * fall / 2.0) * g, 0.002)).unwrap();
    // Winding in turns the drum positively about z: a stiff drive at 0.5 rad/s, 0.19 m/s at the hook.
    let damping = 1e7;
    let drive =
        Drive::Torque { torque: NewtonMeters::new(0.5 * damping), damping: NewtonMeterSecondsPerRadian::new(damping) };
    w.set_joint_drive(hinge, drive);
    let start = w.pose(hook).unwrap().position.y;
    for _ in 0..120 {
        sixtieth(&mut w);
        assert_eq!(w.rope_mass_nodes(id), 0);
    }
    let hoisted = w.pose(hook).unwrap().position.y - start;
    assert!(hoisted > 0.3, "the hook was hoisted {hoisted} m");
    assert_eq!(w.faults(), 0);
}

/// A world whose rope hangs on mass nodes, saved and restored, goes on as the world it was saved from, bit for bit,
/// its nodes made, moved and saved with it.
#[test]
fn a_noded_rope_restores_bit_for_bit() {
    let (mut w, id) = slack_span(0.002);
    for _ in 0..30 {
        sixtieth(&mut w);
    }
    assert!(w.rope_mass_nodes(id) > 0);
    let mut back = World::restore(&w.save().unwrap()).unwrap();
    assert_eq!(back.save().unwrap(), w.save().unwrap());
    for _ in 0..30 {
        sixtieth(&mut w);
        sixtieth(&mut back);
    }
    let (mut a, mut b) = (String::new(), String::new());
    w.write_state(&mut a).unwrap();
    back.write_state(&mut b).unwrap();
    assert!(a == b, "the restored world went another way");
}
