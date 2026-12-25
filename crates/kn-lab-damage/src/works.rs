//! What turns on the damage lab's benches and is no body of its solver (`PLAN.md` §14.2): in the workshop the stand that is watched, a
//! disc between its pads, a disc and two drums, a bearing on its shaft beside its filter, a hose, or a motor in its winding, each
//! turning at its own speed while it wears at the stand's pace; and beside the car that is driven into the wall its engine, with
//! the belt that takes its pump, fan and alternator round until the crash takes it off; a roller shutter's barrel and its motor; the wheels of the truck at the power pole; and the testing machine's rams with what
//! they bend, press and pull, and its winches' motors.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{Bit, Crank, IRON, Pulley, RUBBER, STEEL, Spin, VEIL, Works};
use kn_shell::{Cast, Dress, Leap, Paint, Placed};
use kn_stress::damage::{Instruments, PoleCrash, Shutter, Stand, Workshop, Wreck};

use crate::sim::{Lab, Rig};

mod loom;
mod presses;
mod tester;

/// Where the workshop's stand is, before the car, and how high its shaft lies, m. Its parts are drawn five times their size.
pub(crate) const STAND: DVec3 = DVec3::new(0.0, 0.0, 2.6);
const LIES: f64 = 1.1;
/// Where the wrecked car's engine is shown, m along the road's side from the wall, on a road that lies at `ROAD`; how long and how tall.
pub(crate) const BESIDE: DVec3 = DVec3::new(-2.2, 0.0, 3.4);
const ROAD: f64 = 0.92;
const SIZE: [f64; 2] = [2.6, 1.9];

/// A piece of the works, by its place in their list, which works they are, since a piece keeps its shape, and, for iron that heats,
/// how hot it is, in 25 K.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize, u8, u8);

/// Draws the works where they are now.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>) {
    let speed = clock.relative_speed_f64();
    let (bits, which, hot) = match &lab.rig {
        Rig::Workshop(bay) => (stand(bay, speed), bay.stand.number() + 20 * loom::state(bay), heat(bay)),
        Rig::Wreck(wreck) => {
            let belted = wreck.reading().is_some_and(|r| !r.broken[1]);
            (engine(wreck, speed), if belted { 10 } else { 11 }, 0)
        }
        Rig::Shutter(door) => (barrel(door, speed), 12, 0),
        Rig::Pole(crash) => (wheels(crash, speed), 13, 0),
        Rig::Machine(machine) => (tester::bits(machine, speed), tester::which(machine), 0),
        _ => (Vec::new(), 0, 0),
    };
    let bodies = bits.into_iter().enumerate().map(|(k, bit)| (Piece(k, which, hot), bit.at, (bit.shape, bit.paint)));
    cast.show(bodies, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}

/// The shutter's barrel in its laths, and the motor on its end, geared fifty to one.
fn barrel(door: &Shutter, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    let (axis, long) = Shutter::axis();
    let (angle, rate) = door.barrel();
    let spin = Spin { angle: -angle, rate: -rate };
    out.shaft((long + 0.3, 0.11), STEEL, &Placed::at(axis), spin);
    let end = axis + DVec3::X * (0.5 * long + 0.45);
    out.electric(&Placed::at(end), 0.6, spin.geared(50.0));
    out.bits
}

/// The truck's wheels, locked, with their hubs.
fn wheels(crash: &PoleCrash, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    let still = Spin { angle: 0.0, rate: 0.0 };
    for (pose, [radius, wide]) in crash.wheels() {
        let along =
            Placed::at(pose.position).turned(pose.rotation * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2));
        out.shaft((wide, radius), RUBBER, &along, still);
        out.shaft((wide + 0.04, 0.5 * radius), STEEL, &along, still);
    }
    out.bits
}

/// How hot the watched disc is over the air, in steps of 25 K.
fn heat(bay: &Workshop) -> u8 {
    let disc = match bay.instruments() {
        Instruments::Brakes { disc, .. } => disc,
        Instruments::Drums(all) => all.hot,
        Instruments::Loom(l) => l.wire.0,
        _ => return 0,
    };
    (0_u8..40).take_while(|&k| f64::from(k) * 25.0 + 25.0 < disc).count().try_into().unwrap_or(0)
}

/// Iron `heat` steps over the air: grey, straw and blue as it is tempered over 200 °C, and dull red past 500 °C.
fn iron(heat: u8) -> Paint {
    let rgb = match heat {
        0..8 => [150, 154, 160],
        8..11 => [168, 150, 104],
        11..15 => [96, 104, 142],
        15..20 => [104, 82, 84],
        _ => [150, 46, 30],
    };
    Paint { rgb, metal: true }
}

/// What is on the workshop's stand.
fn stand(bay: &Workshop, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    let [angle, rate] = bay.turns().unwrap_or([0.0; 2]);
    let spin = Spin { angle, rate };
    // A wheel's axle points at the eye.
    let facing = |x: f64| {
        let at = STAND + DVec3::new(x, LIES, 0.0);
        Placed::at(at).turned(DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2))
    };
    let mut leg = |x: f64, tall: f64| {
        let shape = Shape::cuboid(DVec3::new(0.12, tall, 0.12));
        out.put(shape, VEIL, Placed::at(STAND + DVec3::new(x, 0.5 * tall, -0.3)));
    };
    match bay.stand {
        Stand::Brakes => {
            leg(0.0, LIES);
            out.brake(&facing(0.0), (0.75, 0.11), iron(heat(bay)), spin);
        }
        Stand::Drums => {
            for x in [-1.5, 0.0, 1.5] {
                leg(x, LIES);
            }
            out.brake(&facing(-1.5), (0.6, 0.1), iron(heat(bay)), spin);
            out.drum(&facing(0.0), (0.57, 0.24), spin);
            out.drum(&facing(1.5), (0.57, 0.24), spin);
        }
        Stand::Filter => {
            leg(0.5, LIES - 0.4);
            out.bearing(&facing(0.5), 0.45, spin);
            let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
            let can = Placed::at(STAND + DVec3::new(-0.9, 0.55, 0.0)).turned(upright);
            out.shaft((0.9, 0.3), Paint { rgb: [196, 120, 44], metal: false }, &can, Spin { angle: 0.0, rate: 0.0 });
            out.rope(
                &[DVec3::new(-0.6, 0.7, 0.0), DVec3::new(-0.2, 0.7, 0.0), DVec3::new(0.05, 0.9, 0.0)]
                    .map(|p| STAND + p),
                0.06,
            );
        }
        Stand::Hose => {
            for x in [-1.0, 1.0] {
                leg(x, 0.8);
            }
            let sags = |k: u32| {
                let s = f64::from(k) / 12.0;
                STAND + DVec3::new(-1.0 + 2.0 * s, 0.8 - 1.6 * s * (1.0 - s), -0.3)
            };
            let points: Vec<DVec3> = (0..=12).map(sags).collect();
            for (at, shape) in kn_shell::line::pieces(&points, 0.09) {
                out.put(shape, RUBBER, at);
            }
        }
        Stand::Loom => loom::show(&mut out, bay, spin),
        Stand::Winding => {
            let at = Placed::at(STAND + DVec3::Y * LIES);
            out.electric(&at, 1.6, spin);
            for x in [-0.6, 0.6] {
                let shape = Shape::cuboid(DVec3::new(0.1, LIES - 0.09, 0.3));
                out.put(shape, STEEL, Placed::at(STAND + DVec3::new(x, 0.5 * (LIES - 0.09), 0.0)));
            }
        }
    }
    out.bits
}

/// The wrecked car's engine, shown beside the road: its crank, and before it the belt round the crank's pulley, the pump's with the
/// fan on it and the alternator's, which slips as it wears and is gone when the front has come so far.
fn engine(wreck: &Wreck, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    let Some(reading) = wreck.reading() else { return Vec::new() };
    let troubled = wreck.engine();
    let (crank, long) = Crank::of(troubled.engine(), SIZE);
    let rate = reading.engine.rpm * core::f64::consts::PI / 30.0;
    let spin = Spin { angle: troubled.engine().angle(), rate };
    let low = 1.2 * crank.stroke;
    let at = DVec3::new(BESIDE.x, ROAD + low + 0.2, BESIDE.z);
    out.engine(&crank, &Placed::at(at), spin);
    let wide = 0.3 * crank.bore;
    out.shaft((wide, 1.1 * crank.stroke), IRON, &Placed::at(at + DVec3::X * (0.5 * long + 0.5 * wide)), spin);
    let bed = Shape::cuboid(DVec3::new(long + 0.8, 0.12, 1.2));
    out.put(bed, VEIL, Placed::at(DVec3::new(at.x, ROAD + 0.06, at.z)));
    // The accessories' belt, a hand before the camshaft's.
    let front = at - DVec3::X * (0.5 * long + 0.35 * crank.bore);
    let plane = Placed::at(front).turned(DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2));
    let (own, small) = (0.42 * crank.stroke, 0.3 * crank.stroke);
    let on = !reading.broken[1];
    let share = if on { reading.engine.belt.0 } else { 0.0 };
    let turns = |radius: f64| Some(spin.geared(-share * own / radius));
    let pulleys = [
        Pulley { spin: Some(spin.geared(-1.0)), ..Pulley::new((0.0, 0.0), own) },
        Pulley { spin: turns(small), ..Pulley::new((1.5 * crank.stroke, 1.1 * crank.stroke), small) },
        Pulley { spin: turns(own), ..Pulley::new((0.0, 1.7 * crank.stroke), own) },
    ];
    let wide = 0.16 * crank.bore;
    if on {
        out.belt(&pulleys, &plane, (-spin.angle * own, -spin.rate * own), wide);
    } else {
        for p in &pulleys {
            let hub = Placed::at(plane.position + plane.rotation * DVec3::new(p.at.0, p.at.1, 0.0));
            let face = hub.turned(plane.rotation * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2));
            out.shaft((wide, p.radius), IRON, &face, p.spin.unwrap_or(spin));
        }
    }
    // The fan on the pump's shaft.
    let [.., pump] = pulleys;
    let fan = pump.spin.unwrap_or(spin);
    let hub = plane.position + plane.rotation * DVec3::new(pump.at.0, pump.at.1, 0.0) - DVec3::X * (1.4 * wide);
    let axle = plane.rotation * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    for k in 0..5 {
        let turn = axle * DQuat::from_rotation_x(fan.angle + core::f64::consts::TAU * f64::from(k) / 5.0);
        let blade = Shape::cuboid(DVec3::new(0.02, 1.1 * crank.stroke, 0.3 * crank.stroke));
        let place = Placed::at(hub + turn * (DVec3::Y * (0.75 * crank.stroke)));
        let place = place.turned(turn * DQuat::from_rotation_y(0.4));
        out.put(blade, STEEL, place.whirling_about(axle * DVec3::X * fan.rate, hub));
    }
    out.bits
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How many pieces of `after` are not where they were in `before`, the two being the same pieces.
    fn moved(before: &[Bit], after: &[Bit]) -> usize {
        assert_eq!(before.len(), after.len());
        assert!(before.iter().zip(after).all(|(a, b)| a.shape == b.shape));
        before
            .iter()
            .zip(after)
            .filter(|(a, b)| a.at.rotation != b.at.rotation || a.at.position != b.at.position)
            .count()
    }

    #[test]
    fn what_turns_on_a_stand_is_seen_to_turn() {
        for of in [Stand::Brakes, Stand::Drums, Stand::Filter, Stand::Hose, Stand::Winding, Stand::Loom] {
            let mut bay = Workshop::new(of);
            bay.frame();
            let before = stand(&bay, 1.0);
            bay.frame();
            assert_eq!(moved(&before, &stand(&bay, 1.0)) > 0, of != Stand::Hose, "{of:?}");
        }
    }

    /// A rag put in the blower is one more piece, and the others keep their shapes.
    #[test]
    fn a_rag_in_the_blower_changes_no_other_piece() {
        let mut bay = Workshop::new(Stand::Loom);
        bay.frame();
        let before = stand(&bay, 1.0);
        bay.jam();
        let after = stand(&bay, 1.0);
        assert_eq!(after.len(), before.len() + 1);
        assert!(before.iter().zip(&after).all(|(a, b)| a.shape == b.shape));
    }

    /// The roller shutter's barrel and its motor turn as the door runs, and stand still once it is down.
    #[test]
    fn the_shutters_barrel_turns_while_the_door_runs() {
        let mut door = Shutter::new().expect("a shutter");
        let shut = barrel(&door, 1.0);
        door.frame();
        assert_eq!(moved(&shut, &barrel(&door, 1.0)), 0, "its barrel turns with the door shut and its lever off");
        door.lever = 1.0;
        door.run(1.0);
        let before = barrel(&door, 1.0);
        door.frame();
        assert!(moved(&before, &barrel(&door, 1.0)) > 0, "its barrel stands still while the door runs up");
    }

    /// The car's engine runs up to the wall; hard enough into it, the belt is off and the pump and its fan stand still.
    #[test]
    fn a_wreck_loses_its_belt() {
        let mut wreck = Wreck::new(90.0, 100.0).expect("a car");
        let whole = engine(&wreck, 1.0).len();
        wreck.frame();
        for _ in 0..60 {
            wreck.frame();
        }
        assert!(wreck.reading().expect("a reading").broken[1], "its belt held");
        assert!(engine(&wreck, 1.0).len() < whole, "its belt is still drawn");
    }
}
