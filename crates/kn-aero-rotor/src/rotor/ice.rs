//! Ice on a rotor's blades (§2.6): it grows on each blade's leading edge station by station at the air's own speed
//! there, spoils the section it sits on, weighs on the hub, and is thrown off by the blade's turning.
//!
//! - **Growth** is a wing's ([`kn_aero_surface::Ice`]), at the speed `√((Ω r)² + V²)` each lifting station moves at.
//!   The recovery temperature `T (1 + 0.175 M²)` of a fast tip can be above freezing while the root ices, so the ice
//!   stops short of the tip in air a few kelvin below freezing.
//! - **Shedding:** the blade's turning pulls the ice outward with the shear stress `ρ_ice t Ω² r` on its bond, and a
//!   station whose stress passes the bond's strength loses its ice. The strength is a straight line in temperature
//!   measured on stainless steel rotor blades, `τ = −14.358 T − 62.652` kPa with `T` in °C (Soltis, Palacios, Wolfe &
//!   Eden, as given by Gupta et al., *Development and validation of physics based models for ice shedding*, NASA
//!   20180006892, 2018). The line reaches zero at −4.4 °C, though ice does stay on blades nearer to freezing, so above −5 °C
//!   its value there falls evenly to zero at 0 °C instead (this project's choice). The ice's own tensile strength,
//!   which can hold a short stretch on by its neighbours, is left out.
//! - **Uneven bonds:** no two blades' ice holds alike, and a rotor shakes because one blade sheds before the others.
//!   Each blade's bond is weakened by its own fixed share of up to [`SPREAD`] (a choice: the measurements scatter by
//!   more).
//! - **Out of balance:** each blade's ice pulls the hub outward with `Σ m r Ω²`; even ice cancels round the disc and
//!   uneven ice turns a force with the shaft. The ice's inertia about the shaft and the flap hinge, a few per cent of
//!   the blade's, is left out.

use kn_aero_surface::{Ice, Icing, LeadingEdge, Section};
use kn_math::{DVec3, det};
use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond, Pascals, Seconds};

use super::{Motion, Rotor, State};
use crate::blade::{GAUSS_8, span};

/// How many stations along a blade carry ice: the lifting span's.
pub(super) const STATIONS: usize = 8;

/// The largest share of its bond's strength a blade lacks.
const SPREAD: f64 = 0.2;
/// The golden ratio's fraction, which spreads the blades' shares evenly over any count.
const GOLDEN: f64 = 0.618_033_988_749_895;
/// The bond's strength: its fall with temperature, Pa/K, its value at 0 °C by the measured line, Pa, and the
/// temperature above which it falls evenly to zero, °C.
const BOND: (f64, f64, f64) = (-14_358.0, -62_652.0, -5.0);

/// The shear strength of impact ice's bond to a metal blade at `temperature`.
#[must_use]
pub fn bond(temperature: Kelvin) -> Pascals {
    let celsius = temperature.value() - 273.15;
    let (slope, zero, knee) = BOND;
    let line = |t: f64| slope * t + zero;
    Pascals::new(if celsius < knee { line(celsius) } else { det::max(line(knee) * celsius / knee, 0.0) })
}

/// Ice a blade has thrown off.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shed {
    /// The blade it left.
    pub blade: u32,
    /// Its mass.
    pub mass: Kilograms,
    /// Its middle's distance from the shaft.
    pub radius: Meters,
}

/// The lifting stations' places from the shaft and spans, m.
fn stations(rotor: &Rotor) -> impl Iterator<Item = (f64, f64)> + '_ {
    let blade = &rotor.blade;
    let radius = blade.radius.value();
    let tip = det::clamp(rotor.tip, blade.root, 1.0);
    span(GAUSS_8, blade.root, tip).map(move |(r, w)| (r * radius, w * radius))
}

/// Each lifting station's section under a blade's `ice`.
pub(super) fn sections(clean: Section, ice: Option<&[Ice; STATIONS]>, chord: Meters) -> [Section; STATIONS] {
    ice.map_or([clean; STATIONS], |ice| ice.map(|i| i.applied(clean, chord)))
}

impl State {
    /// Grows ice on the blades over `dt` in `icing`, with their heaters taking `deice` off it, in the `motion` the
    /// rotor turns in, and throws off what the bond no longer holds.
    pub fn accrete(
        &mut self,
        rotor: &Rotor,
        icing: &Icing,
        motion: &Motion,
        deice: MetersPerSecond,
        dt: Seconds,
    ) -> Vec<Shed> {
        let count = usize::try_from(rotor.blade.count).unwrap_or(0);
        if self.ice.len() != count {
            if icing.water.value() <= 0.0 {
                return Vec::new();
            }
            self.ice = vec![[Ice::default(); STATIONS]; count];
        }
        let edge = LeadingEdge::of(rotor.blade.section.thickness, rotor.blade.chord);
        let spin = det::max(motion.spin.value(), 0.0);
        let mut shed = Vec::new();
        let radius = rotor.blade.radius.value();
        for (index, (blade, ice)) in (0_u32..).zip(&mut self.ice).enumerate() {
            let end = radius * self.left.get(index).copied().unwrap_or(1.0);
            let share = f64::from(blade) * GOLDEN;
            let holds = 1.0 - SPREAD * (share - share.floor());
            let (mut mass, mut moment) = (0.0, 0.0);
            for (ice, (r, width)) in ice.iter_mut().zip(stations(rotor)).filter(|(_, (r, _))| *r < end) {
                let speed = det::hypot(spin * r, motion.air.length());
                let mach = speed / motion.sound.value().max(1.0);
                ice.grow(icing, edge, MetersPerSecond::new(speed), mach, deice, dt);
                let stress = ice.mass / edge.height.value().max(1e-6) * spin * spin * r;
                if stress > holds * bond(icing.recovery(mach)).value() {
                    mass += ice.mass * width;
                    moment += ice.mass * width * r;
                    *ice = Ice::default();
                }
            }
            if mass > 0.0 {
                shed.push(Shed { blade, mass: Kilograms::new(mass), radius: Meters::new(moment / mass) });
            }
        }
        if self.ice.iter().flatten().all(|i| i.mass <= 0.0) {
            self.ice = Vec::new();
        }
        shed
    }

    /// The ice on all the blades.
    #[must_use]
    pub fn ice(&self, rotor: &Rotor) -> Kilograms {
        let on = |ice: &[Ice; STATIONS]| ice.iter().zip(stations(rotor)).map(|(i, (_, w))| i.mass * w).sum::<f64>();
        Kilograms::new(self.ice.iter().map(on).sum())
    }

    /// The ice on each blade's stations, to draw: the blade, the station's distance from the shaft, its length along the
    /// blade and the ice's thickness on its leading edge.
    pub fn iced(&self, rotor: &Rotor) -> impl Iterator<Item = (u32, Meters, Meters, Meters)> {
        (0_u32..).zip(&self.ice).flat_map(move |(blade, ice)| {
            let on = ice.iter().zip(stations(rotor)).filter(|(i, _)| i.mass > 0.0);
            on.map(move |(i, (r, w))| (blade, Meters::new(r), Meters::new(w), i.thickness))
        })
    }

    /// The hub's pull from blades iced unevenly, turning at `spin`, rad/s: its mean over a step of `dt` seconds that
    /// starts at the azimuth `from`, hub axes, N.
    pub(super) fn unbalance(&self, rotor: &Rotor, spin: f64, from: f64, dt: f64) -> DVec3 {
        let turned = spin * dt;
        if self.ice.is_empty() || turned <= 0.0 {
            return DVec3::ZERO;
        }
        let spacing = core::f64::consts::TAU / f64::from(rotor.blade.count.max(1));
        let mut sum = DVec3::ZERO;
        let mut psi = from;
        for ice in &self.ice {
            let moment: f64 = ice.iter().zip(stations(rotor)).map(|(i, (r, w))| i.mass * w * r).sum();
            let ((s0, c0), (s1, c1)) = (det::sin_cos(psi), det::sin_cos(psi + turned));
            sum += DVec3::new(s1 - s0, c0 - c1, 0.0) * (moment * spin * spin / turned);
            psi += spacing;
        }
        sum
    }
}

#[cfg(test)]
mod tests;
