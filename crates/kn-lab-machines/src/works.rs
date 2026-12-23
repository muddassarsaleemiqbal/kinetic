//! The machines' works, drawn behind their dials (`PLAN.md` §14.2): each engine's crank, rods, pistons and camshaft at its own
//! angle, from its own bore, stroke and firing order; the shafts behind it at theirs; the hoist's drum, rope and load, the
//! elevator's belt and chain, the splitter's ram and its log, the scooter's belt on the radii its pulleys have, the loader's rams,
//! the four-wheel drive's wheels. They are drawn from the solver's state, and what goes too fast to follow turns into what it sweeps
//! ([`kn_shell::works`]): `,` slows the clock until it can be followed.

use bevy::prelude::{Res, Time, Virtual};
use kn_engine::engine::Engine;
use kn_engine::spec::cylinders;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{Bit, Crank, IRON, Pulley, RUBBER, STEEL, Spin, Throw, VEIL, Works};
use kn_shell::{Cast, Dress, Leap, Paint, Placed};
use kn_stress::machines::backhoe::Backhoe;
use kn_stress::machines::elevator::Elevator;
use kn_stress::machines::hoist::Hoist;
use kn_stress::machines::scooter::Scooter;
use kn_stress::machines::splitter::Splitter;
use kn_stress::machines::tail_lift::TailLift;
use kn_units::Meters;

use crate::look::{Dial, dials};
use crate::sim::{Lab, Rig};

/// How far behind the row they stand, and how high a crank or a shaft lies, m.
const BEHIND: f64 = -2.2;
const LIES: f64 = 0.9;
/// How long an engine is drawn at the most, m.
const LONG: f64 = 2.2;
/// How much smaller than life the hoist is drawn.
const HOIST: f64 = 0.6;
/// How many times a mounted engine's lean and shift are drawn: a tenth of a degree is not seen.
const MAGNIFIED: f64 = 20.0;
/// A sack's, a log's and a load's paints.
const LOAD: Paint = Paint { rgb: [196, 120, 44], metal: false };
const WOOD: Paint = Paint { rgb: [150, 108, 66], metal: false };

/// A piece of the works, by its place in their list.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize);

/// Draws the works where they are now.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>) {
    let bits = works(&lab, clock.relative_speed_f64());
    let bodies = bits.into_iter().enumerate().map(|(k, bit)| (Piece(k), bit.at, (bit.shape, bit.paint)));
    cast.show(bodies, |(shape, paint), wardrobe| {
        // Their bars say how they turn, and go when they turn too fast; a drum's own mark would not.
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}

/// What the works are made from: the dials and their angles.
struct Turns {
    dials: Vec<Dial>,
    angles: Vec<f64>,
}

impl Turns {
    /// How dial `k`'s shaft turns.
    fn of(&self, k: usize) -> Spin {
        let rate = self.dials.get(k).map_or(0.0, |d| d.rpm) * core::f64::consts::PI / 30.0;
        Spin { angle: self.angles.get(k).copied().unwrap_or(0.0), rate }
    }
}

/// The works of what stands on the bench, in a lab whose clock goes at `speed` of real time, and how wide they lie.
pub(crate) fn works(lab: &Lab, speed: f64) -> Vec<Bit> {
    let turns = Turns { dials: dials(lab), angles: lab.angles.clone() };
    let mut out = Works::new(speed);
    match &lab.rig {
        Rig::Cold(c) => motor(&mut out, c.engine(), &turns, &[]),
        Rig::Mounted(m) => {
            motor(&mut out, m.engine(), &turns, &[]);
            lean(&mut out.bits, &m.pose());
        }
        Rig::Troubled(e) => motor(&mut out, e.engine(), &turns, &[]),
        Rig::Mower(m) => motor(&mut out, m.engine(), &turns, &[]),
        Rig::Tractor(t) => motor(&mut out, t.engine(), &turns, &[1]),
        Rig::Truck(t) => motor(&mut out, t.engine(), &turns, &[1, 2]),
        Rig::Artic(a) => motor(&mut out, a.engine(), &turns, &[1, 2]),
        Rig::Car(c) => motor(&mut out, c.engine(), &turns, &[1, 2]),
        Rig::Pto(p) => motor(&mut out, p.engine(), &turns, &[1]),
        Rig::Air(a) => motor(&mut out, a.engine(), &turns, &[1]),
        Rig::Farm(f) => {
            let n = f.sets().len();
            for (k, set) in f.sets().iter().enumerate() {
                let x = f64::from(crate::look::place(k, n));
                let (crank, long) = crank_of(set.engine(), 0.45 * LONG);
                let spin = Spin { angle: set.engine().angle(), rate: turns.of(k).rate };
                out.engine(&crank, &Placed::at(DVec3::new(x - 0.3, LIES, BEHIND)), spin);
                stands(&mut out, x - 0.37 - 0.5 * long, x - 0.3 + 0.5 * long);
                // The alternator's rotor on its end.
                let rotor = Placed::at(DVec3::new(x - 0.3 + 0.5 * long + 0.28, LIES, BEHIND));
                out.shaft((0.34, 0.2), Paint { rgb: [150, 92, 52], metal: true }, &rotor, spin);
            }
        }
        Rig::Motor(_) | Rig::Workshop(_) | Rig::Axle(_) | Rig::Standby(_) | Rig::Express(_) => {
            for k in 0..turns.dials.len() {
                let x = f64::from(crate::look::place(k, turns.dials.len()));
                electric(&mut out, x, 1.0, turns.of(k));
            }
        }
        Rig::Split(_) | Rig::Wagons(_) => {
            for k in 0..turns.dials.len() {
                let x = f64::from(crate::look::place(k, turns.dials.len()));
                wheel(&mut out, DVec3::new(x, LIES + 0.2, BEHIND), 0.46, turns.of(k));
            }
        }
        Rig::Offroad(o) => {
            motor(&mut out, o.engine(), &turns, &[]);
            for k in 1..turns.dials.len() {
                let x = f64::from(crate::look::place(k, turns.dials.len()));
                wheel(&mut out, DVec3::new(x, 0.37, BEHIND + 1.3), 0.37, turns.of(k));
            }
        }
        Rig::Hoist(h) => hoist(&mut out, h, &turns),
        Rig::Elevator(e) => elevator(&mut out, e, &turns),
        Rig::Scooter(s) => scooter(&mut out, s, &turns),
        Rig::Splitter(s) => splitter(&mut out, s, &turns),
        Rig::Backhoe(b) => backhoe(&mut out, b, &turns),
        Rig::TailLift(t) => tail_lift(&mut out, t, &turns),
        // Cells, breakers, lamps and tokens for whole fleets: nothing in them turns that a dial does not show.
        Rig::Cells(_) | Rig::Crank(_) | Rig::Yard(_) | Rig::Searchlight(_) | Rig::Scene(_) | Rig::Broken => {}
    }
    out.bits
}

/// Leans and shifts an engine's works as `pose` has it on its mounts, [`MAGNIFIED`] times: the engine's axes are the row's.
fn lean(bits: &mut [Bit], pose: &kn_physics::Pose) {
    let turn = DQuat::from_scaled_axis(kn_math::rotation_vector(pose.rotation) * MAGNIFIED);
    let about = DVec3::new(0.0, LIES, BEHIND);
    for bit in bits {
        bit.at.position = about + pose.position * MAGNIFIED + turn * (bit.at.position - about);
        bit.at.rotation = turn * bit.at.rotation;
    }
}

/// An engine's works from its own specification, no longer than `most`, and how long that is.
fn crank_of(engine: &Engine, most: f64) -> (Crank, f64) {
    let g = &engine.spec.geometry;
    let set = cylinders(engine.spec.layout, g.cylinders, g.cycle).unwrap_or_default();
    let ends = set.iter().fold((0.0_f64, 0.0_f64), |(a, b), c| (a.min(c.axial), b.max(c.axial)));
    let whole = (ends.1 - ends.0 + 2.0) * g.spacing();
    // No taller than the picture either.
    let k = (most / whole).min(1.9 / (g.stroke + g.rod + 2.0 * g.bore));
    let throws = set
        .iter()
        .map(|c| Throw { along: c.axial * g.spacing() * k, bank: c.bank, turn: c.throw, fires: c.fire })
        .collect();
    (Crank { bore: g.bore * k, stroke: g.stroke * k, rod: g.rod * k, throws }, whole * k)
}

/// An engine at its own crank angle with a flywheel on its end, and behind that the shafts of dials `behind`, each a disc on a shaft.
fn motor(out: &mut Works, engine: &Engine, turns: &Turns, behind: &[usize]) {
    let (crank, long) = crank_of(engine, LONG);
    let spin = Spin { angle: engine.angle(), rate: turns.of(0).rate };
    let shafts = f64::from(u32::try_from(behind.len()).unwrap_or(0));
    let left = -0.5 * (long + 0.5 * shafts);
    out.engine(&crank, &Placed::at(DVec3::new(left + 0.5 * long, LIES, BEHIND)), spin);
    let mut x = left + long + 0.02;
    let radius = 1.7 * crank.stroke.min(0.24);
    stands(out, left - 0.07, x + 0.14);
    out.shaft((0.07, radius), IRON, &Placed::at(DVec3::new(x, LIES, BEHIND)), spin);
    for &k in behind {
        let on = turns.of(k);
        x += 0.08;
        out.shaft((0.05, 0.85 * radius), STEEL, &Placed::at(DVec3::new(x, LIES, BEHIND)), on);
        out.shaft((0.36, 0.05), STEEL, &Placed::at(DVec3::new(x + 0.22, LIES, BEHIND)), on);
        x += 0.42;
        leg(out, x - 0.1);
    }
}

/// The legs a crank or a shaft stands on, at `a` and at `b` along the row.
fn stands(out: &mut Works, a: f64, b: f64) {
    leg(out, a);
    leg(out, b);
}

/// A leg at `x`.
fn leg(out: &mut Works, x: f64) {
    let shape = Shape::cuboid(DVec3::new(0.07, LIES - 0.02, 0.3));
    out.put(shape, VEIL, Placed::at(DVec3::new(x, 0.5 * (LIES - 0.02) - 0.02, BEHIND)));
}

/// An electric motor at `x`: its rotor in the back half of its stator.
fn electric(out: &mut Works, x: f64, size: f64, spin: Spin) {
    let at = DVec3::new(x, LIES, BEHIND);
    let copper = Paint { rgb: [150, 92, 52], metal: true };
    out.shaft((0.42 * size, 0.17 * size), copper, &Placed::at(at), spin);
    out.shaft((0.8 * size, 0.04 * size), STEEL, &Placed::at(at), spin);
    for k in 0..5 {
        let angle = core::f64::consts::PI * (0.5 + 0.25 * f64::from(k));
        let turn = DQuat::from_rotation_x(angle);
        // From over the rotor round behind it to under it.
        let off = turn * (DVec3::Z * (0.25 * size));
        let tooth = Shape::cuboid(DVec3::new(0.38 * size, 0.17 * size, 0.1 * size));
        out.put(tooth, VEIL, Placed::at(at + DVec3::new(0.0, off.y, off.z)).turned(turn));
    }
    stands(out, x - 0.33 * size, x + 0.33 * size);
}

/// A wheel with its tyre at `at`, turning about the row's normal, its hub before it.
fn wheel(out: &mut Works, at: DVec3, radius: f64, spin: Spin) {
    let faces = Placed::at(at).turned(DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2));
    // As the dials turn: with the clock.
    let spin = spin.geared(-1.0);
    out.shaft((0.18, radius), RUBBER, &faces, spin);
    let rim = Placed { position: at + DVec3::Z * 0.02, ..faces };
    out.shaft((0.2, 0.6 * radius), STEEL, &rim, spin);
}

/// The hoist under its gantry: its motor, its drum winding the rope it has wound, and its load where that hangs or lies.
fn hoist(out: &mut Works, h: &Hoist, turns: &Turns) {
    let [wound, drum, gear, top] = h.drum();
    let beam = HOIST * (top + 0.9);
    let at = |x: f64, y: f64| DVec3::new(x, y, BEHIND);
    let on = turns.of(0);
    let spin = Spin { angle: wound / drum, rate: on.rate / gear };
    let half = 0.55;
    for side in [-1.0, 1.0] {
        let post = Shape::cuboid(DVec3::new(0.08, beam, 0.08));
        out.put(post, IRON, Placed::at(at(1.1 * side, 0.5 * beam)));
    }
    out.put(Shape::cuboid(DVec3::new(2.4, 0.08, 0.1)), IRON, Placed::at(at(0.0, beam)));
    let hub = beam - 0.22;
    out.shaft((half, HOIST * drum), STEEL, &Placed::at(at(0.0, hub)), spin);
    for side in [-0.5, 0.5] {
        out.shaft((0.03, 1.9 * HOIST * drum), IRON, &Placed::at(at(side * half, hub)), spin);
    }
    out.shaft(
        (0.26, 0.1),
        Paint { rgb: [150, 92, 52], metal: true },
        &Placed::at(at(0.62, hub)),
        Spin { angle: spin.angle * gear, ..on },
    );
    let size = HOIST * (h.mass() / 2_400.0).cbrt();
    let foot = HOIST * h.reading().load.0;
    let side = HOIST * drum;
    let hook = foot + size + 0.1;
    // It leaves the drum's front, a turn's width along it for each turn wound.
    let lead = 0.1 * half - 0.2 * half * (wound / top).clamp(0.0, 1.0);
    let front = |x: f64, y: f64| DVec3::new(x, y, BEHIND + side);
    out.rope(&[front(lead, hub), front(0.0, hook)], 0.014);
    for end in [-0.35, 0.35] {
        out.rope(&[front(0.0, hook), front(end * size, foot + size)], 0.01);
    }
    out.put(Shape::cuboid(DVec3::splat(size)), LOAD, Placed::at(front(0.0, foot + 0.5 * size)));
}

/// The elevator, its 22 m of leg shortened to 2: its motor's sprocket, the chain, the head and the boot, and the cups going
/// round as far as its belt has.
fn elevator(out: &mut Works, e: &Elevator, turns: &Turns) {
    let (far, radius) = e.travelled();
    let going = e.reading().belt.1;
    let (foot, head) = (0.35, 2.35);
    let plane = Placed::at(DVec3::new(-0.6, 0.0, BEHIND));
    let on = |k: usize| Some(turns.of(k));
    let wheels = [
        Pulley { at: (0.0, foot), radius, rim: None, spin: on(2) },
        Pulley { at: (0.0, head), radius, rim: None, spin: on(1) },
    ];
    out.belt(&wheels, &plane, (far, going), 0.2);
    // 19 teeth on 57 of 3/4 inch, the big one on the head shaft in front of the pulley.
    let teeth = |n: f64| n * 0.019_05 / core::f64::consts::TAU;
    let shaft = turns.of(1);
    let before = Placed::at(plane.position + DVec3::Z * 0.2);
    let chain = [
        Pulley { at: (0.0, head), radius: teeth(57.0), rim: None, spin: None },
        Pulley { at: (0.8, head), radius: teeth(19.0), rim: None, spin: None },
    ];
    out.belt(&chain, &before, (shaft.angle * teeth(57.0), shaft.rate * teeth(57.0)), 0.04);
    electric_across(out, plane.position + DVec3::new(0.8, head, 0.0), turns.of(0));
}

/// A motor whose shaft comes out towards the eye.
fn electric_across(out: &mut Works, at: DVec3, spin: Spin) {
    let faces = Placed::at(at).turned(DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2));
    out.shaft((0.3, 0.13), Paint { rgb: [150, 92, 52], metal: true }, &faces, spin);
}

/// The scooter's engine, its belt on the radii its pulleys' cheeks leave it, and its wheel.
fn scooter(out: &mut Works, s: &Scooter, turns: &Turns) {
    let (radii, centres, gone, wheels) = s.train();
    let (crank, long) = crank_of(s.engine(), 0.9);
    let spin = Spin { angle: s.engine().angle(), rate: turns.of(0).rate };
    out.engine(&crank, &Placed::at(DVec3::new(-1.3, LIES, BEHIND)), spin);
    let k = 2.4;
    let [front, back] = radii.map(|r| k * r);
    let plane = Placed::at(DVec3::new(-1.3 + 0.5 * long + 0.45, LIES, BEHIND));
    let on = |i: usize| Some(turns.of(i));
    let pulleys = [
        Pulley { at: (0.0, 0.0), radius: front, rim: Some(k * 0.058), spin: on(0) },
        Pulley { at: (k * centres, 0.0), radius: back, rim: Some(k * 0.066), spin: on(1) },
    ];
    out.belt(&pulleys, &plane, (k * gone, turns.of(1).rate * back), 0.1);
    let hub = plane.position + DVec3::new(k * centres + 0.8, wheels - LIES, 0.0);
    wheel(out, hub, wheels, turns.of(2).geared(-1.0));
}

/// The log splitter lying along the row: its motor and pump, its ram, the pusher on its rod and the log against the wedge.
fn splitter(out: &mut Works, s: &Splitter, turns: &Turns) {
    let ([bore, rod, stroke], off, length) = Splitter::sizes();
    let r = s.reading();
    let k = 1.3;
    let y = 0.55;
    let start = -1.4;
    let at = |x: f64| DVec3::new(start + k * x, y, BEHIND);
    let closed = stroke + 0.12;
    let pusher = closed + r.ram.0;
    out.put(
        Shape::cuboid(DVec3::new(k * (closed + stroke + 0.2), 0.12, 0.2)),
        IRON,
        Placed::at(at(0.5 * (closed + stroke + 0.2)) - DVec3::Y * 0.3),
    );
    out.ram([at(0.0), at(pusher)], (k * bore, k * rod), k * closed);
    out.put(Shape::cuboid(DVec3::new(0.05, 0.3, 0.26)), IRON, Placed::at(at(pusher)));
    // The wedge rides on the rod's end and goes into the log as far as it is in it; its halves part by its taper.
    let deep = r.log.0;
    let wedge = Shape::cuboid(DVec3::new(0.2, 0.2, 0.2));
    let edge = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_4);
    out.put(wedge, STEEL, Placed::at(at(pusher) + DVec3::X * 0.02).turned(edge));
    let apart = 0.27 * deep + if r.split { 0.12 } else { 0.0 };
    for side in [-1.0, 1.0] {
        let half = Shape::cuboid(DVec3::new(k * length, 0.26, 0.13));
        let place = at(closed + off + 0.12 + 0.5 * length) + DVec3::Z * (side * (0.066 + 0.5 * k * apart));
        out.put(half, WOOD, Placed::at(place));
    }
    electric(out, start - 0.75, 0.9, turns.of(0));
}

/// The loader's engine and its four rams, each out as far as it is: the steering's, the lift's, the bucket's and the leg's.
fn backhoe(out: &mut Works, b: &Backhoe, turns: &Turns) {
    motor(out, b.engine(), turns, &[1]);
    let mut z = BEHIND + 0.7;
    for (travel, _) in b.reading().rams {
        let foot = DVec3::new(-0.9, 0.16, z);
        out.ram([foot, foot + DVec3::X * (0.95 + travel)], (0.1, 0.055), 0.9);
        z += 0.2;
    }
}

/// The tail lift: its pack's motor, its ram, and its platform on the arms that ram turns.
fn tail_lift(out: &mut Works, t: &TailLift, turns: &Turns) {
    electric(out, -1.0, 0.7, turns.of(0));
    let up = t.reading().platform.0;
    // Two level arms 1.3 m long hold it level, hinged halfway up its way.
    let (hinge, arm) = (DVec3::new(-0.4, 0.62, BEHIND), 1.3_f64);
    let rise = (0.06 + up - hinge.y).clamp(-arm, arm);
    let tip = hinge + DVec3::new((arm * arm - rise * rise).sqrt(), rise, 0.0);
    for lower in [0.0, 0.16] {
        let ends = [hinge - DVec3::Y * lower, tip - DVec3::Y * (lower - 0.16)];
        let middle = 0.5 * (ends[0] + ends[1]) + DVec3::Y * 0.08;
        let way = (ends[1] - ends[0]).normalize_or(DVec3::X);
        let bar = Shape::cuboid(DVec3::new(arm, 0.05, 0.08));
        out.put(bar, IRON, Placed::at(middle).turned(DQuat::from_rotation_arc(DVec3::X, way)));
    }
    let foot = hinge + DVec3::new(-0.05, -0.42, 0.12);
    let eye = hinge + (tip - hinge) * 0.4 + DVec3::Z * 0.12;
    out.ram([foot, eye], (0.07, 0.04), 0.38);
    out.put(Shape::cuboid(DVec3::new(1.5, 0.05, 1.0)), STEEL, Placed::at(tip + DVec3::new(0.75, 0.0, 0.0)));
    let lies = Shape::Sphere { radius: Meters::new(0.05) };
    out.put(lies, STEEL, Placed::at(tip));
}

#[cfg(test)]
mod tests;
