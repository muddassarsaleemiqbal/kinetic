//! The fuzzer's hoists: a rope from a drum or a dead end over sheaves that turn and bars it slides on, to a load, straight or round a block, of any real size, worked,
//! braked, let go and cut mid-run.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    Anchor, BodyDesc, BodyId, Drive, Drum, Grip, JointDesc, JointId, JointKind, Material, Pose, RopeDesc, RopeId,
    Sense, Sheave,
};
use kn_units::{KilogramsPerMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use super::Trial;
use super::physics::{WorldTrial, built, grounded, off};
use crate::hash::Hasher;
use crate::rig::{cuboid, cylinder};
use crate::rng::Rng;

const G: f64 = 9.81;
/// The most the rope may gain or lose of its own length over a run, m.
const KEEPS: f64 = 0.02;

/// What the drum is worked with from a step on.
#[derive(Clone, Copy, Debug)]
enum Act {
    /// Let run on its bearing.
    Free,
    /// Turned at this speed, rad/s, by a motor that stalls at `Hoist::stalls`.
    Turn(f64),
    /// The rope cut.
    Cut,
}

/// A hoist under test.
pub(super) struct Hoist {
    of: WorldTrial,
    rope: RopeId,
    drum: Option<JointId>,
    stalls: f64,
    acts: Vec<(u32, Act)>,
    whole: f64,
    /// What it is, for a failure's report.
    made: String,
}

/// A wheel on its bearing at `at`, turning about z, its own axis x; heavy as steel.
fn wheel(
    t: &mut kn_physics::World,
    frame: BodyId,
    at: DVec3,
    radius: f64,
    wide: f64,
) -> Result<(BodyId, JointId), String> {
    let across = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    let body = built(t, &BodyDesc::dynamic(cylinder(radius, wide), Material::STEEL, Pose::new(at, across)))?;
    t.ignore_contacts(frame, body);
    let from = t.pose(frame).map_or(DVec3::ZERO, |p| at - p.position);
    let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, from, DVec3::ZERO, DVec3::X);
    (hinge.frame_parent, hinge.frame_child) = (across, DQuat::IDENTITY);
    let hinge = t.add_joint(frame, body, &hinge).map_err(|e| format!("no bearing: {e:?}"))?;
    Ok((body, hinge))
}

/// A rim about z on a body whose own axis x lies there, or one about its own z.
fn rim(axis: DVec3, centre: DVec3, radius: f64, sense: Sense, grip: Grip) -> Sheave {
    Sheave { centre, axis, radius: Meters::new(radius), sense, grip, turns: 0 }
}

/// What a drum of `radius` is worked with, one act after another from the first step on.
fn worked(rng: &mut Rng, radius: f64) -> Vec<(u32, Act)> {
    let mut acts = Vec::new();
    let mut step = 0;
    for _ in 0..=rng.below(4) {
        let act = match rng.below(8) {
            0 | 1 => Act::Free,
            2 | 3 => Act::Turn(0.0),
            4 if step > 0 => Act::Cut,
            _ => Act::Turn(rng.range(-3.0, 3.0) / radius),
        };
        acts.push((step, act));
        step += 30 + u32::try_from(rng.below(60)).unwrap_or(0);
    }
    acts
}

/// A random hoist.
pub(super) fn hoist(rng: &mut Rng) -> Result<Hoist, String> {
    let mut world = grounded(rng)?;
    let load = rng.log_range(5.0, 2e4);
    // A wire rope three to ten times as strong as its load.
    let mm = (load * G * rng.range(3.0, 10.0) / (0.356 * 1770.0)).sqrt().max(3.0);
    let d = mm * 1e-3;
    let radius = 0.5 * d * rng.range(8.0, 30.0) + 0.5 * d;
    let high = rng.range(4.0, 12.0) + 4.0 * radius;
    let frame = built(&mut world, &BodyDesc::fixed(cuboid(0.1, 0.1, 0.1), Material::STEEL, Pose::at(DVec3::Y * high)))?;
    let mut bodies = Vec::new();
    // Where the rope starts: a drum, or a point of the frame.
    let on_drum = rng.chance(0.8);
    let start_radius = radius * rng.range(1.0, 1.5);
    let (start, drum) = if on_drum {
        let layers = rng.range(4.0, 20.0);
        let (body, hinge) = wheel(&mut world, frame, DVec3::Y * high, start_radius - 0.5 * d, layers * d)?;
        bodies.push(body);
        let drum = Drum {
            centre: DVec3::ZERO,
            axis: DVec3::X,
            radius: Meters::new(start_radius),
            width: Meters::new(layers * d),
            spooled: Meters::new(rng.range(0.0, 30.0)),
            sense: Sense::Negative,
        };
        ((body, Anchor::Drum(drum)), Some(hinge))
    } else {
        ((frame, Anchor::Point(DVec3::ZERO)), None)
    };
    let mut sheaves = Vec::new();
    let mut x = start_radius;
    for _ in 0..rng.below(4) {
        x += 2.5 * radius + rng.range(0.1, 3.0);
        let at = DVec3::new(x, high + rng.range(-0.3, 0.3) * radius + (start_radius - radius), 0.0);
        if rng.chance(0.7) || off("SLIDE") {
            let (body, _) = wheel(&mut world, frame, at, radius - 0.5 * d, 3.0 * d)?;
            bodies.push(body);
            sheaves.push((body, rim(DVec3::X, DVec3::ZERO, radius, Sense::Negative, Grip::Turns)));
        } else {
            let grip = Grip::Slides { friction: rng.range(0.0, 0.4) };
            sheaves.push((frame, rim(DVec3::Z, at - DVec3::Y * high, radius, Sense::Negative, grip)));
        }
        x += radius;
    }
    // The last rim's side the rope hangs from; the load under it, straight or in a block.
    let hangs = if sheaves.is_empty() && !on_drum { 0.0 } else { x };
    let side = kn_math::det::pow(load / Material::STEEL.density.value(), 1.0 / 3.0);
    let low = rng.range(0.0, 0.6) * (high - 4.0 * radius - side).max(0.1) + 0.5 * side;
    let block = rng.chance(0.4) && !(sheaves.is_empty() && !on_drum);
    let shift = if block { radius } else { 0.0 };
    let pose = Pose::at(DVec3::new(hangs + shift, low + 1e-3, 0.0));
    let velocity = DVec3::new(rng.range(-2.0, 2.0), 0.0, rng.range(-1.0, 1.0)) * f64::from(u8::from(rng.chance(0.5)));
    let body = BodyDesc { velocity, ..BodyDesc::dynamic(cuboid(side, side, side), Material::STEEL, pose) };
    let body = built(&mut world, &body)?;
    bodies.push(body);
    let end = if block {
        // A rim fixed on the load, sliding, or the frame's own dead end beyond it.
        let grip =
            if rng.chance(0.5) || off("SLIDE") { Grip::Turns } else { Grip::Slides { friction: rng.range(0.0, 0.3) } };
        let centre = DVec3::Y * (0.5 * side + radius);
        sheaves.push((body, rim(DVec3::Z, centre, radius, Sense::Positive, grip)));
        (frame, DVec3::new(hangs + 2.0 * radius, 0.0, 0.0))
    } else {
        (body, DVec3::Y * (0.5 * side))
    };
    let falls = if block { 2.0 } else { 1.0 };
    let desc = RopeDesc {
        start,
        sheaves,
        end,
        diameter: Meters::new(d),
        mass: KilogramsPerMeter::new(0.004 * mm * mm),
        stiffness: Newtons::new(105e3 * 0.49 * core::f64::consts::FRAC_PI_4 * mm * mm),
        retardation: Seconds::new(rng.log_range(1e-4, 0.05)),
        tension: Newtons::new(load * G / falls * rng.range(0.0, 1.2)),
    };
    let rope = world.add_rope(&desc).map_err(|e| format!("a rope the core refuses: {e:?}"))?;
    let acts = worked(rng, start_radius);
    let stalls = load * G / falls * start_radius * rng.range(1.2, 3.0);
    let mut of = WorldTrial::new(world, bodies);
    of.driven = true;
    let whole = long(&of, rope);
    let grips: Vec<Option<f64>> = desc
        .sheaves
        .iter()
        .map(
            |(_, s)| {
                if let Grip::Slides { friction } = s.grip { Some((friction * 100.0).round() / 100.0) } else { None }
            },
        )
        .collect();
    let world = &of.world;
    let made = format!(
        "{load:.1} kg on {mm:.1} mm over rims of {radius:.3} m {grips:?}, a block {block}, a drum {on_drum}, {} a step",
        world.settings().substeps
    );
    Ok(Hoist { of, rope, drum, stalls, acts, whole, made })
}

/// The rope on its drum and off it, m.
fn long(of: &WorldTrial, rope: RopeId) -> f64 {
    let off = of.world.rope_length(rope).map_or(0.0, Meters::value);
    off + of.world.rope_spooled(rope).map_or(0.0, Meters::value)
}

impl Trial for Hoist {
    fn step(&mut self, step: u32) -> Result<(), String> {
        for &(_, act) in self.acts.iter().filter(|(at, _)| *at == step) {
            let drive = |speed: f64| {
                // It pulls its stall at a standstill and none at its speed; told to stand, it is a brake.
                let damping = self.stalls / kn_math::det::max(speed.abs(), 0.2);
                let torque = NewtonMeters::new(damping * speed);
                Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(damping) }
            };
            match (act, self.drum) {
                (Act::Free, Some(drum)) => {
                    let (torque, damping) = (NewtonMeters::new(0.0), NewtonMeterSecondsPerRadian::new(0.0));
                    self.of.world.set_joint_drive(drum, Drive::Torque { torque, damping });
                }
                (Act::Turn(speed), Some(drum)) => {
                    self.of.world.set_joint_drive(drum, drive(speed));
                }
                (Act::Cut, _) => {
                    self.of.world.part_rope(self.rope);
                    self.whole = 0.0;
                }
                _ => {}
            }
        }
        self.of.world.step();
        if std::env::var_os("KN_FZ_SAY").is_some() {
            let world = &self.of.world;
            let pulls: Vec<f64> = (0..world.rope_spans(self.rope))
                .map(|k| world.rope_tension(self.rope, k).map_or(0.0, Newtons::value))
                .collect();
            let act = self.acts.iter().rev().find(|(at, _)| *at <= step).map(|a| a.1);
            let spooled = world.rope_spooled(self.rope).map_or(0.0, Meters::value);
            let spans: Vec<[f64; 2]> = (0..world.rope_spans(self.rope))
                .map(|k| [world.rope_free_length(self.rope, k), world.rope_span_length(self.rope, k)])
                .map(|two| two.map(|l| l.map_or(f64::NAN, Meters::value)))
                .collect();
            let on: Vec<Option<bool>> = (0..=pulls.len()).map(|n| world.rope_on_sheave(self.rope, n)).collect();
            println!("{step} {act:?} drum {spooled:.3} m, {pulls:.0?} N, {}", self.of.speeds());
            println!("    free and long {spans:.5?} m, on {on:?}");
        }
        self.of.check().map_err(|what| format!("{what}; {}", self.made))?;
        if self.whole > 0.0 {
            let now = long(&self.of, self.rope);
            if (now - self.whole).abs() > KEEPS {
                return Err(format!("{:.4} m of rope became {now:.4}", self.whole));
            }
        }
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        self.of.hash(h);
    }
}
