//! The crawlers' running gear, as far as it keeps their tracks on: estimates of each class, none one maker's.

use kn_couple_traction::Guides;
use kn_track::detrack::Guide;
use kn_track::running::{Recoil, Undercarriage, open_belt_length};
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
    Guides::new(gear, GUIDE, Meters::new(SET))
}
