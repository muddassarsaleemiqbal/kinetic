//! A cable drum, and what being left wound does to it (`docs/catalogue/electrical.md`, `reel`, `cable`).
//!
//! A cable paid out gives its heat to the air along its whole length. Wound on a drum, the inner turns give theirs to the turns outside them, and those to the next: the middle of a full drum sits in a blanket of its own
//! making. So a 50 m drum of 1.5 mm² that carries 13 A out in the open carries 3.1 A wound, which is where the rating on the drum's own label comes from (IEC 60364-5-52's installation methods, and BS 7671's table 4C5 for drums: a quarter of the rating fully wound, three quarters at a third out).
//!
//! It is one lump per layer here: each layer's copper makes `I²R` and passes it out through the turns over it, the outermost into the air by its own surface (some 8 W/m²K still, in a shed). Its insulation softens at 70 °C for PVC and the
//! conductor's own thermometer, a thermal cut-out in the drum's spindle, opens at 120 °C and closes again cold.

use kn_units::{Amps, Kelvin, Meters, Ohms, SquareMeters, Watts};

/// Copper's resistivity at 20 °C, Ω·m (IEC 60028), and its coefficient, 1/K.
const RHO_20: f64 = 1.7241e-8;
const ALPHA: f64 = 0.003_93;
/// What a kilogram of copper and of PVC hold, J/kgK, and what a cubic metre of each weighs, kg/m³.
const COPPER: (f64, f64) = (385.0, 8_960.0);
const PVC: (f64, f64) = (1_000.0, 1_400.0);
/// How much of the cable's section is insulation, over the copper's.
const SHEATH: f64 = 2.2;
/// What a layer gives the one over it, W/m²K, and what the outside gives the air (**estimates**: PVC on PVC pressed together, and still air with its own radiation).
const BETWEEN: f64 = 14.0;
const AIR: f64 = 8.0;
/// Where PVC softens and where the drum's cut-out opens and closes again, K.
const SOFTENS: f64 = 343.15;
const CUTS: (f64, f64) = (393.15, 333.15);

/// A drum of cable.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ReelSpec {
    /// The whole cable's length.
    pub length: Meters,
    /// Its conductors' section, one way.
    pub area: SquareMeters,
    /// Its outer diameter, m.
    pub thick: f64,
    /// The drum's own diameter and width, m.
    pub drum: (f64, f64),
}

impl ReelSpec {
    /// A 50 m extension reel of 1.5 mm², 7.4 mm over its sheath, on a 220 mm drum 150 wide.
    pub const EXTENSION: Self =
        Self { length: Meters::new(50.0), area: SquareMeters::new(1.5e-6), thick: 0.0074, drum: (0.22, 0.15) };
}

/// What it is doing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reeled {
    /// The resistance of the cable that is in the circuit (out and back).
    pub resistance: Ohms,
    /// The heat it is making.
    pub heat: Watts,
    /// The hottest layer's temperature.
    pub hottest: Kelvin,
    /// How many of its layers are over where PVC softens.
    pub soft: usize,
    /// Whether its cut-out has opened.
    pub cut: bool,
}

/// How many layers `spec` has wound with `out` m paid out, and how long each is, m: the innermost first.
fn layers(spec: &ReelSpec, out: f64) -> Vec<f64> {
    let wound = (spec.length.value() - out).max(0.0);
    let turns = (spec.drum.1 / spec.thick).floor().max(1.0);
    let (mut left, mut radius) = (wound, 0.5 * spec.drum.0 + 0.5 * spec.thick);
    let mut out = Vec::new();
    while left > 0.0 && out.len() < 40 {
        let holds = turns * core::f64::consts::TAU * radius;
        out.push(left.min(holds));
        left -= holds;
        radius += spec.thick;
    }
    out
}

/// Its wound layers' lengths and then the paid-out length, if there is any: the cable from the drum's end on, m.
fn lies(spec: &ReelSpec, out: f64) -> Vec<f64> {
    let mut lengths = layers(spec, out);
    if out > 0.0 {
        lengths.push(out);
    }
    lengths
}

/// A drum on its stand.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reel {
    /// What it is.
    pub spec: ReelSpec,
    /// How much is paid out, m, each layer's temperature, K, and whether its cut-out is open.
    out: f64,
    heat: Vec<f64>,
    cut: bool,
}

impl Reel {
    /// A cold drum, `out` m of it paid out.
    #[must_use]
    pub fn new(spec: ReelSpec, out: Meters, around: Kelvin) -> Self {
        let count = lies(&spec, out.value()).len();
        Self { spec, out: out.value(), heat: vec![around.value(); count.max(1)], cut: false }
    }

    /// Pays `by` m out or in; the cable's heat goes with it, and its cut-out stays as it is.
    pub fn pay(&mut self, by: Meters) {
        let out = (self.out + by.value()).clamp(0.0, self.spec.length.value());
        let was = lies(&self.spec, self.out);
        // From the drum's end on: what each new length's metres stood at, on the mean.
        let mut from = 0.0;
        let heat = lies(&self.spec, out).into_iter().map(|length| {
            let (start, end) = (from, from + length);
            from = end;
            let (mut at, mut sum) = (0.0, 0.0);
            for (long, heat) in was.iter().zip(&self.heat) {
                sum += heat * (end.min(at + long) - start.max(at)).max(0.0);
                at += long;
            }
            sum / length
        });
        self.heat = heat.collect();
        self.out = out;
    }

    /// How much is paid out.
    #[must_use]
    pub const fn paid(&self) -> Meters {
        Meters::new(self.out)
    }

    /// Each layer's temperature, the innermost first, and the paid-out length last.
    #[must_use]
    pub fn temperatures(&self) -> Vec<Kelvin> {
        self.heat.iter().filter_map(|k| Kelvin::new(*k)).collect()
    }

    /// Pushes its cut-out in, which holds once it is under 60 °C.
    pub fn reset(&mut self) {
        let hottest = self.heat.iter().fold(0.0_f64, |m, k| m.max(*k));
        self.cut &= hottest > CUTS.1;
    }

    /// A step of `dt` s carrying `amps` in air at `around`.
    pub fn step(&mut self, amps: Amps, around: Kelvin, dt: f64) -> Reeled {
        let spec = self.spec;
        let lengths = lies(&spec, self.out);
        // What is paid out lies in the air by itself: the outermost layer gives its heat to the air too.
        let wound = lengths.len() - usize::from(self.out > 0.0);
        if lengths.len() != self.heat.len() {
            self.heat.resize(lengths.len(), around.value());
        }
        let amps = if self.cut { 0.0 } else { amps.value() };
        // Out and back through the same drum.
        let ohms = |length: f64, heat: f64| 2.0 * RHO_20 * length / spec.area.value() * (1.0 + ALPHA * (heat - 293.15));
        let (mut resistance, mut made) = (0.0, 0.0);
        for (length, heat) in lengths.iter().zip(&self.heat) {
            let r = ohms(*length, *heat);
            resistance += r;
            made += amps * amps * r;
        }
        let mut carried = 0.0;
        for (i, length) in lengths.iter().enumerate() {
            let holds = length
                * (COPPER.0 * COPPER.1 * spec.area.value() * 2.0 + PVC.0 * PVC.1 * SHEATH * spec.area.value() * 2.0);
            let skin = core::f64::consts::PI * spec.thick * length;
            let covered = i + 1 < wound;
            let next = self.heat.get(i + 1).copied().filter(|_| covered);
            let (over, gives) = next.map_or((around.value(), AIR), |over| (over, BETWEEN));
            let heat = self.heat.get(i).copied().unwrap_or(around.value());
            let watts = amps * amps * ohms(*length, heat);
            let lost = gives * skin * (heat - over);
            if let Some(k) = self.heat.get_mut(i) {
                *k += (watts + carried - lost) / holds.max(1.0) * dt;
            }
            carried = if covered { lost } else { 0.0 };
        }
        let hottest = self.heat.iter().fold(0.0_f64, |m, k| m.max(*k));
        self.cut |= hottest > CUTS.0;
        Reeled {
            resistance: Ohms::new(resistance),
            heat: Watts::new(made),
            hottest: Kelvin::new(hottest).unwrap_or(around),
            soft: self.heat.iter().filter(|k| **k > SOFTENS).count(),
            cut: self.cut,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROOM: Kelvin = Kelvin::STANDARD_AMBIENT;

    /// Runs `amps` for `minutes`: the hottest its copper got, °C, and whether the cut-out went.
    fn carries(out: f64, amps: f64, minutes: u32) -> (f64, bool) {
        let mut reel = Reel::new(ReelSpec::EXTENSION, Meters::new(out), ROOM);
        let (mut peak, mut cut) = (0.0_f64, false);
        for _ in 0..minutes * 60 {
            let now = reel.step(Amps::new(amps), ROOM, 1.0);
            peak = peak.max(now.hottest.to_celsius());
            cut |= now.cut;
        }
        (peak, cut)
    }

    /// 50 m of 1.5 mm² is 2 × 0.575 Ω: 1.15 Ω, and 13 A through it loses 194 W.
    #[test]
    fn its_resistance_is_what_the_copper_says() {
        let mut reel = Reel::new(ReelSpec::EXTENSION, Meters::new(50.0), ROOM);
        let r = reel.step(Amps::new(13.0), ROOM, 1.0);
        println!("{:.3} ohm, {:.0} W", r.resistance.value(), r.heat.value());
        assert!((r.resistance.value() - 1.149).abs() < 0.01 && (r.heat.value() - 194.0).abs() < 2.0);
    }

    /// Paid out, 13 A for an hour leaves it warm and nothing softens. Wound, the same current takes its middle past where PVC softens within the hour and its cut-out opens; 3 A wound does not.
    #[test]
    fn wound_it_carries_a_quarter_of_what_it_does_out() {
        let (open, cut) = carries(50.0, 13.0, 60);
        println!("paid out: {open:.0} C");
        assert!((35.0..70.0).contains(&open) && !cut);
        let (wound, cut) = carries(0.0, 13.0, 60);
        println!("wound: {wound:.0} C, cut {cut}");
        assert!(wound > 100.0 && cut);
        let (little, cut) = carries(0.0, 3.1, 60);
        println!("wound at 3.1 A: {little:.0} C");
        assert!(little < 70.0 && !cut);
    }

    /// A hot drum pulled half out keeps its heat and its open cut-out: the metres that come off are the outer, cooler
    /// ones, and the mean over the cable stays. What lies out in the air then takes none of the drum's heat.
    #[test]
    fn paid_out_it_keeps_its_heat() {
        let mut reel = Reel::new(ReelSpec::EXTENSION, Meters::ZERO, ROOM);
        while !reel.step(Amps::new(13.0), ROOM, 1.0).cut {}
        let mean = |r: &Reel| {
            let lengths = lies(&r.spec, r.out);
            lengths.iter().zip(&r.heat).map(|(l, k)| l * k).sum::<f64>() / 50.0
        };
        let (before, inmost) = (mean(&reel), reel.temperatures()[0]);
        reel.pay(Meters::new(20.0));
        println!("{:.0?}", reel.temperatures());
        assert!((mean(&reel) - before).abs() < 1e-9 && reel.temperatures()[0] == inmost);
        assert!(reel.temperatures().last().unwrap() < &inmost && reel.step(Amps::ZERO, ROOM, 1.0).cut);
        for _ in 0..3_600 {
            reel.step(Amps::ZERO, ROOM, 1.0);
        }
        let after = reel.temperatures();
        assert!(
            after.last().unwrap().value() - ROOM.value() < 1.0 && after[0].value() - ROOM.value() > 5.0,
            "{after:.0?}"
        );
    }

    /// Its cut-out holds in until it has cooled, and its layers cool from the outside in.
    #[test]
    fn its_cut_out_waits_for_it_to_cool() {
        let mut reel = Reel::new(ReelSpec::EXTENSION, Meters::ZERO, ROOM);
        while !reel.step(Amps::new(13.0), ROOM, 1.0).cut {}
        reel.reset();
        assert!(reel.step(Amps::new(13.0), ROOM, 1.0).cut);
        (0..7_200).for_each(|_| {
            reel.step(Amps::new(13.0), ROOM, 1.0);
        });
        reel.reset();
        let after = reel.step(Amps::new(13.0), ROOM, 1.0);
        println!("{:.0} C, cut {}", after.hottest.to_celsius(), after.cut);
        assert!(!after.cut);
        let heats: Vec<f64> = reel.temperatures().iter().map(|k| k.to_celsius()).collect();
        println!("{heats:.0?}");
        assert!(heats.first() >= heats.last());
    }
}
