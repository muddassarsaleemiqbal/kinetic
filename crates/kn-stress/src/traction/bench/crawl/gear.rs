//! The crawlers' running gear, as far as it keeps their tracks on: estimates of each class, none one maker's.

use kn_couple_traction::{Guides, Wearing};
use kn_math::DVec3;
use kn_track::detrack::Guide;
use kn_track::rubber::Cords;
use kn_track::running::{Joint, Recoil, Seal, Sprocket, Undercarriage, open_belt_length};
use kn_track::shoe::Plate;
use kn_units::{Meters, Newtons, NewtonsPerMeter, Radians, SquareMeters};

use crate::traction::crawler::Spec;

/// The top run's sag a crew sets, m: the middle of `tracks.md` §3.2's 35–55 mm.
pub(super) const SET: f64 = 0.045;
/// A deep steel idler flange: 60° (`tracks.md` §6.1 gives 55–65°), 40 mm high, and greased steel on dry at 0.3: TR-05's
/// (`kn_track::detrack`'s tests).
const GUIDE: Guide =
    Guide { angle: Radians::new(core::f64::consts::FRAC_PI_3), height: Meters::new(0.04), friction: 0.3 };
/// The adjuster's cylinder, m across, and how far its idler stands out when it is set, m.
const BORE: f64 = 0.10;
const OUT: f64 = 0.05;

/// Its bottom rollers a side.
const ROLLERS: usize = 7;
/// A bush's diameter for its chain's pitch: 60 mm at 190 mm.
const BUSH: f64 = 0.31;

/// Its pin's diameter and its bush's length for its pitch, its rollers' shafts' and treads', and its rails' width: 36, 120, 70, 180 and 80 mm at 190 mm.
const PIN: [f64; 5] = [0.19, 0.63, 0.37, 0.95, 0.42];

/// The chain's weight a metre with its shoes, N/m, and its recoil spring: `kn_track::running`'s tests' for the
/// excavator's 20 t class; the dozer's heavier chain and spring by its weight.
#[derive(Clone, Copy)]
pub(super) struct Chain {
    pub(super) weight: f64,
    pub(super) preload: f64,
    pub(super) stiffness: f64,
}

pub(super) const EXCAVATOR: Chain = Chain { weight: 2_450.0, preload: 120e3, stiffness: 4.0e6 };
pub(super) const DOZER: Chain = Chain { weight: 4_000.0, preload: 240e3, stiffness: 8.0e6 };

/// The guides of a track of `spec`, its chain as many whole links as its wheels and run take with the idler out by
/// [`OUT`], set to [`SET`].
pub(super) fn guides(spec: &Spec, chain: Chain) -> Option<Guides> {
    let radius = Meters::new(spec.radius);
    let pitch = spec.plate.pitch.value();
    // Two carrier rollers hold the top run in thirds.
    let span = spec.run / 3.0;
    // Hanging by `δ`, a span's cable is longer than its chord by `8 δ² / (3 l)` (Meriam and Kraige, §5/8).
    let slack = 3.0 * 8.0 * SET * SET / (3.0 * span);
    let taut = open_belt_length(radius, radius, Meters::new(spec.run))?.value();
    let loop_length = libm::ceil((taut + slack) / pitch) * pitch;
    // Equal wheels: the taut belt is twice the centres and a whole turn round them.
    let centres = 0.5 * (loop_length - slack) - core::f64::consts::PI * spec.radius;
    let gear = Undercarriage {
        cords: None,
        chain: Meters::new(loop_length),
        sprocket: radius,
        idler: radius,
        centres: Meters::new(centres - OUT),
        weight: NewtonsPerMeter::new(chain.weight),
        spans: vec![Meters::new(span); 3],
        cylinder: SquareMeters::new(0.25 * core::f64::consts::PI * BORE * BORE),
        recoil: Recoil {
            preload: Newtons::new(chain.preload),
            stiffness: NewtonsPerMeter::new(chain.stiffness),
            stroke: Meters::new(0.12),
        },
    };
    // As many teeth as the pitch goes round it by halves, an odd number, so that a bush meets every second one.
    let round = core::f64::consts::PI / libm::asin(0.5 * pitch / spec.radius);
    let teeth = (7_u32..64).step_by(2).find(|&t| 0.5 * f64::from(t) >= round - 0.5)?;
    let sprocket = Sprocket::new(teeth, 2, pitch, BUSH * pitch)?;
    let [pin, long, shaft, tread, rails] = PIN.map(|k| Meters::new(k * pitch));
    let wearing = Wearing {
        joint: Joint { pitch: Meters::new(pitch), pin, bush: long },
        seal: Seal::Greased,
        roller: [shaft, tread],
        rollers: ROLLERS,
        rails,
    };
    Some(Guides::new(gear, GUIDE, Meters::new(SET))?.on_teeth(sprocket).wearing(wearing))
}

/// A 16 t farm tractor on rubber belts: a box for its body, each belt 635 mm (25 in) wide on 2.5 m of ground with 50 mm
/// lugs every 150 mm, 49 kPa under it, round drums of 0.6 m.
pub(super) const TRACTOR_MASS: f64 = 16_000.0;
pub(super) const TRACTOR_HULL: DVec3 = DVec3::new(3.6, 1.3, 2.6);
pub(super) const TRACTOR: Spec = Spec {
    stations: 6,
    run: 2.5,
    radius: 0.6,
    sprocket: 400.0,
    drop: 0.35,
    gauge: 1.0,
    plate: Plate {
        width: Meters::new(0.635),
        pitch: Meters::new(0.15),
        grouser: Meters::new(0.05),
        rigid_friction: 0.85,
    },
    motor: 1.0e6,
};
/// Its belts' tension with nothing pulling, N, their cords (the stiffest of `tracks.md` §6.2's 4 to 12 MN, breaking when
/// a fiftieth longer, as steel cord does), and the friction on their drums, dry and with wet clay between.
const TENSION: f64 = 45e3;
const CORDS: Cords = Cords { stiffness: Newtons::new(12e6), strength: Newtons::new(240e3) };
const DRUM: [f64; 2] = [0.5, 0.12];
/// Its belts' weight a metre, N/m, and their adjusters' springs.
const BELT: Chain = Chain { weight: 590.0, preload: 150e3, stiffness: 4.0e6 };

/// The guides of the tractor's belts: shallow rubber lugs of 40° (`tracks.md` §6.1's 35 to 45), 60 mm high.
pub(super) fn belted() -> Option<Guides> {
    let radius = Meters::new(TRACTOR.radius);
    let taut = open_belt_length(radius, radius, Meters::new(TRACTOR.run))?;
    // One span over the top, no roller under it.
    let gear = Undercarriage {
        chain: taut,
        sprocket: radius,
        idler: radius,
        centres: Meters::new(TRACTOR.run - OUT),
        weight: NewtonsPerMeter::new(BELT.weight),
        spans: vec![Meters::new(TRACTOR.run)],
        cylinder: SquareMeters::new(0.25 * core::f64::consts::PI * BORE * BORE),
        recoil: Recoil {
            preload: Newtons::new(BELT.preload),
            stiffness: NewtonsPerMeter::new(BELT.stiffness),
            stroke: Meters::new(0.08),
        },
        cords: Some(CORDS),
    };
    let guide = Guide { angle: Radians::new(40.0_f64.to_radians()), height: Meters::new(0.06), friction: 0.3 };
    let hang = BELT.weight * TRACTOR.run * TRACTOR.run / (8.0 * TENSION);
    Some(Guides::new(gear, guide, Meters::new(hang))?.on_a_drum(DRUM[0], DRUM[1]))
}
