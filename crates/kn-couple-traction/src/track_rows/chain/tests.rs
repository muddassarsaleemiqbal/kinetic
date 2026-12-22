//! The 20 t test crawler (`super::super::tests::crawler`) on its real link chains.

mod agree;
mod rig;

use core::f64::consts::PI;

use kn_track::running::{Recoil, Sprocket, Tread};
use kn_track::shoe::Plate;
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::gear::pin_drag;
use super::{Chain, Link, Roller};
use crate::track_rows::tests::crawler::{FRICTION, MASS, RUN};

/// The soles stand this far under the pins, and the rails this far over them.
const SOLE: f64 = 0.10;
const RAIL: f64 = 0.05;
/// A 0.6 m triple grouser shoe with its link, bush and pin, kg.
const LINK: f64 = 28.0;
const COUNT: u32 = 49;
/// How far a shoe bends back on the next before they meet, rad: some 10 mm between their edges, 0.07 m from the pin.
/// A top run slack to 130 mm between its carriers bends 0.14 rad at each pin.
const BACK: f64 = 0.15;
/// How far the idler's grease cylinder is out, m: the top run hangs 45 mm between its carriers (`tracks.md` §3.2).
const GREASE: f64 = 0.045;
/// The rollers stand two links and a half apart, m.
const SPACING: f64 = 0.475;

/// The test crawler's chain: 49 links of 0.19 m (a 20 t excavator's) round a sprocket of 21 teeth met by every second
/// one, seven rollers under the analytic tier's stations, two carriers and an idler.
fn chain() -> Chain {
    let pitch = 0.19;
    let flange = |radius: f64| Tread { radius, angle: PI / 3.0, height: 0.02, clearance: 0.004 };
    let drag = 0.02;
    let roller = |x: f64, y: f64| Roller { at: [x, y], tread: flange(0.08), drag };
    let sprocket = Sprocket::new(21, 2, pitch, 0.059).unwrap();
    let plate = Plate {
        width: Meters::new(0.6),
        pitch: Meters::new(pitch),
        grouser: Meters::new(0.05),
        rigid_friction: FRICTION,
    };
    let turn = |a: f64, b: f64| LINK * (a * a + b * b) / 12.0;
    Chain {
        link: Link {
            pitch,
            mass: LINK,
            inertia: [turn(0.12, 0.6), turn(pitch, 0.6), turn(pitch, 0.12)],
            centre: 0.05,
            rail: RAIL,
            rails: [0.09, 0.04],
            sole: SOLE,
            pin: pin_drag(0.5 * MASS * 9.806_65, 0.32),
            back: BACK,
        },
        count: COUNT,
        plate,
        sprocket,
        idler: Roller { at: [0.5 * RUN + GREASE, SOLE + RAIL + 0.26 + 0.05], tread: flange(0.26), drag },
        idler_mass: 120.0,
        recoil: Recoil {
            preload: Newtons::new(1.0e5),
            stiffness: NewtonsPerMeter::new(1.5e6),
            stroke: Meters::new(0.08),
        },
        carriers: vec![roller(-0.6, 0.71), roller(0.6, 0.71)],
        rollers: (0..7).map(|i| roller(SPACING * (3.0 - f64::from(i)), SOLE + RAIL + 0.08)).collect(),
    }
}
