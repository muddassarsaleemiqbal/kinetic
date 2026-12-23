//! A run-flat tyre: rubber inserts in its sidewalls carry the car when its air is gone (`tyres.md` §3.1).
//!
//! **What holds.** Saraswat, *Design and Analysis of an Innovative Run-Flat System for Pneumatic Tires*, MS thesis, Virginia Tech 2024: a self-supporting tyre goes down 18.5 mm under its rated load where the
//! tyre it was made from goes down 24, and 39.5 without air: a carcass that is 0.47 of its stiffness. Heim et al. 2007, as Mahajan's thesis (Virginia Tech 2025) quotes them, have 320 N/mm for 260. The two
//! numbers a carcass's share sets do not both fit Rhyne's straight sum: [`CARCASS`], the design's 0.38, makes it 1.42 as stiff with air and leaves 0.38 without.
//!
//! **What it costs.** The insert is squeezed once a turn: without air it rolls at 40 kg/t for the plain tyre's 7.5 (Saraswat, predicted), which is `ROLLS` times what the pressure law gives a soft tyre. Its hottest spot
//! came to 126 °C at 72 km/h under its rated load; the carcass of the thermal network here comes to 134 in air at 38.
//!
//! **How long it holds.** Six tyres of 245/45R18 at 80 % of their load lasted 39 minutes to three hours without air (Liu, Pan, Bian and Wang, "Optimize Design of Run-Flat Tires by Simulation and Experimental Research",
//! *Materials* 14(3):474, 2021, table 10), 71 minutes on the geometric mean. That life is taken at the 125 °C they come to here and halved for each 10 K more, the usual rule for rubber ageing (an estimate): slower lasts longer, and fast
//! or overloaded it is over in minutes.

use kn_units::{Kelvin, Pascals, Seconds};

/// The insert's and carcass's share of its stiffness at its placard pressure.
pub const CARCASS: f64 = 0.38;
/// How far of its sidewall's height it goes down before its rim is on it.
pub const TRAVEL: f64 = 0.65;
/// How much harder it rolls with no air than a tyre at a tenth of its pressure, which rolls 2.5 times as hard as a full one.
const ROLLS: f64 = 40.0 / 7.5 / 2.51;
/// The share of its placard pressure below which the insert carries it.
const SOFT: f64 = 0.1;
/// Its life, s, at a temperature, K, and what that is halved by.
const LASTS: (f64, f64, f64) = (71.0 * 60.0, 398.15, 10.0);

/// How much of it the insert carries at gauge pressure `gauge` of a placard's: nothing above a tenth, all of it with no air.
fn carries(gauge: Pascals, placard: Pascals) -> f64 {
    let least = SOFT * placard.value();
    if least > 0.0 { (1.0 - gauge.value() / least).clamp(0.0, 1.0) } else { 0.0 }
}

/// How many times harder it rolls for the work in its insert than its pressure alone says.
#[must_use]
pub fn rolls(gauge: Pascals, placard: Pascals) -> f64 {
    1.0 + (ROLLS - 1.0) * carries(gauge, placard)
}

/// The share of its life that `step` takes from an insert at `carcass`.
#[must_use]
pub fn spent((gauge, placard): (Pascals, Pascals), carcass: Kelvin, step: Seconds) -> f64 {
    let (life, at, halves) = LASTS;
    carries(gauge, placard) * step.value() / (life * libm::exp2((at - carcass.value()) / halves))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::size::Generated;
    use crate::thermal::{Heat, Surroundings, Temperatures, ThermalNetwork};
    use kn_units::{Meters, MetersPerSecond, Newtons, SquareMeters, Watts};

    fn tyre(of: &str) -> Generated {
        Generated::from(&crate::size::Designation::parse(of).unwrap(), None).unwrap()
    }

    /// How long a tyre lasts without air at `kmh` under a share of its rated load, s, no more than a day, and how hot its insert is then, °C.
    fn drive(kmh: f64, share: f64) -> (f64, f64) {
        let size = tyre("245/45R18 100W").run_flat();
        let (flat, load) = (Pascals::new(0.0), Newtons::new(share * size.rated.value()));
        let air = Kelvin::from_celsius(38.0).unwrap();
        let net = ThermalNetwork::of(size.width, size.free, size.rim, size.tread, 0.0);
        let speed = MetersPerSecond::new(kmh / 3.6);
        let half = Meters::new(0.11);
        let patch = SquareMeters::new(2.0 * half.value() * size.tread.value());
        let around = Surroundings { air, road: air, rim: air, speed, half_length: half, patch, wet: false };
        let (mut now, mut used, mut time) = (Temperatures::at(air), 0.0, 0.0);
        while used < 1.0 && time < 86_400.0 {
            let force = size.rolling.force(load, flat, speed, now.carcass).value() * rolls(flat, size.placard);
            let heat = Heat::of(Watts::new(0.0), Watts::new(force * speed.value()));
            now = net.step(now, heat, &around, Seconds::new(1.0));
            used += spent((flat, size.placard), now.carcass, Seconds::new(1.0));
            if now.carcass.to_celsius() >= 145.0 {
                break;
            }
            time += 1.0;
        }
        (time, now.carcass.to_celsius())
    }

    /// Saraswat's and Heim's stiffnesses, and its rim clear of its sidewalls without air under its rated load.
    #[test]
    fn an_insert_carries_the_car() {
        let (plain, size) = (tyre("205/55R16 91V"), tyre("205/55R16 91V").run_flat());
        let none = Pascals::new(0.0);
        let stiffer = size.spring.stiffness(size.placard) / plain.spring.stiffness(plain.placard);
        let left = size.spring.stiffness(none) / size.spring.stiffness(size.placard);
        println!("{stiffer:.2} as stiff, {left:.2} of it without air");
        assert!((stiffer - 0.88 / 0.62).abs() < 1e-9 && (left - 0.38).abs() < 1e-9);
        let (down, flat) = (size.spring.deflection(size.rated, none), plain.spring.deflection(plain.rated, none));
        assert!(!size.spring.bottomed(down) && plain.spring.bottomed(flat), "{down:?} {flat:?}");
    }

    /// UN R30's hour at 80 km/h, and what is left of it when it is driven faster or fuller.
    #[test]
    fn it_lasts_an_hour_or_so_without_air() {
        let minutes = |kmh: f64, share: f64| {
            let (time, hot) = drive(kmh, share);
            println!("{kmh} km/h at {share} of its load: {:.0} min, {hot:.0} °C", time / 60.0);
            (time / 60.0, hot)
        };
        // Saraswat's 126 °C, and the middle of Liu's six.
        assert!((minutes(72.0, 1.0).1 - 126.0).abs() < 10.0);
        assert!((minutes(80.0, 0.8).0 / 71.0 - 1.0).abs() < 0.15);
        // UN R30's test load and speed, for its hour.
        assert!(minutes(80.0, 0.65).0 > 60.0 && minutes(50.0, 0.8).0 > 180.0);
        assert!(minutes(80.0, 1.0).0 < 60.0 && minutes(120.0, 0.8).0 < 25.0 && minutes(160.0, 0.8).0 < 5.0);
    }
}
