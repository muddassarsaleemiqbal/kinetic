//! A river digging its bed away round a bridge's pier (`air-water-hydro.md` §2.5).
//!
//! The water that a pier stops dives down its nose and rolls round its foot, and lifts the bed out of a hole that is deepest at the nose. In a flood the hole can reach under the
//! pier's footing. More bridges go down that way than any other.
//!
//! - **How deep it can get:** the Federal Highway Administration's rule (L. A. Arneson and others, *Evaluating Scour at Bridges*, HEC-18, 5th ed., 2012, eq. 7.1), `y_s / y = 2.0 K₁ K₂ K₃ (a / y)^0.65 Fr^0.43`, with
//!   no more than 2.4 of the pier's widths in a tranquil flow and 3.0 in a quick one. Its bed-form factor is 1.1.
//! - **When the bed moves:** past `V_c = 6.19 y^(1/6) D^(1/3)` (eq. 6.1, SI). Under half that speed nothing goes, and between the two the hole fills no sand back in and takes days.
//! - **How fast:** B. W. Melville and Y.-M. Chiew (*Journal of Hydraulic Engineering* 125(1), 1999): `y_s(t) = y_s exp(−0.03 |V_c/V · ln(t/t_e)|^1.6)` with `t_e = 48.26 a/V (V/V_c − 0.4)` days, times `0.64 (y/a)^0.25` where the
//!   water is less than six widths deep. Theirs is for clear water; past `V_c` it is read at `V_c` (an estimate: a moving bed digs faster, and takes some of the hole back).
//! - **Driftwood** that lodges at the nose makes the pier as wide as [`Raft::widens`] has it, and drags at it.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Newtons, Radians, Seconds};

/// The bed-form factor.
const FORMS: f64 = 1.1;
const G: f64 = 9.806_65;
const DAY: f64 = 86_400.0;
/// The angle to the flow, rad, past which a pier's nose no longer counts (HEC-18, §7.2: 5°).
const ASKEW: f64 = 5.0 * core::f64::consts::PI / 180.0;
/// The slowest water over the bed's own critical speed that starts a hole.
const STARTS: f64 = 0.5;
/// The share of a raft that counts ([`Raft`]); its drag coefficient where it blocks less than a third of the river (A. C. Parola, C. J. Apelt and M. A. Jempson, NCHRP Report 445, 2000); and water's density.
const SHARE: f64 = 0.39;
const RAFT: f64 = 1.8;
const WATER: f64 = 1_000.0;
/// The least time a hole counts from, s.
const LEAST: f64 = 60.0;

/// A pier's nose.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Nose {
    /// Flat.
    Square,
    /// Round, or the whole pier a cylinder.
    Round,
    /// Pointed.
    Sharp,
}

/// A pier in a stream.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pier {
    /// How wide it stands across the flow.
    pub wide: Meters,
    /// How long it is along it.
    pub long: Meters,
    /// Its nose.
    pub nose: Nose,
    /// The angle at which the flow comes at its length.
    pub skew: Radians,
}

/// Driftwood that a flood has piled against a pier's nose, floating at the top of the water.
///
/// By P. F. Lagasse, L. W. Zevenbergen and P. E. Clopper ("Impacts of Debris on Bridge Pier Scour", *ICSE-5*, 2010, after B. W. Melville and D. M. Dongol 1992) the river digs at such a pier as at one
/// `(K₁ T W (L/y)^K₂ + (y − K₁ T) a) / y` wide, its two factors 0.39 and −0.79 by their tests of rafts with square fronts; the second counts for rafts longer than the water is deep.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Raft {
    /// How wide it lies across the flow: as wide as its longest log is long.
    pub wide: Meters,
    /// How far it reaches up the river.
    pub long: Meters,
    /// How deep it lies in the water.
    pub thick: Meters,
}

impl Raft {
    /// How wide a pier `wide` across is to the river with this at its nose.
    #[must_use]
    pub fn widens(&self, stream: &Stream, wide: Meters) -> Meters {
        let depth = stream.depth.value();
        if depth <= 0.0 {
            return wide;
        }
        let thick = SHARE * det::min(self.thick.value(), depth);
        let far = det::pow(det::max(self.long.value() / depth, 1.0), -0.79);
        let whole = (thick * self.wide.value() * far + (depth - thick) * wide.value()) / depth;
        Meters::new(det::max(whole, wide.value()))
    }

    /// How hard `stream` drags at it.
    #[must_use]
    pub fn drags(&self, stream: &Stream) -> Newtons {
        let (speed, thick) = (stream.speed.value(), det::min(self.thick.value(), stream.depth.value()));
        Newtons::new(0.5 * RAFT * WATER * speed * speed * self.wide.value() * thick)
    }
}

/// The water that comes at it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stream {
    /// How deep it is over the bed.
    pub depth: Meters,
    /// Its mean speed.
    pub speed: MetersPerSecond,
    /// The bed's median grain.
    pub grain: Meters,
}

impl Stream {
    /// The speed from which the bed moves.
    #[must_use]
    pub fn critical(&self) -> MetersPerSecond {
        let [depth, grain] = [self.depth, self.grain].map(|m| det::max(m.value(), 0.0));
        MetersPerSecond::new(6.19 * det::pow(depth, 1.0 / 6.0) * det::pow(grain, 1.0 / 3.0))
    }

    /// The deepest hole it digs at `pier`, given all the time it wants.
    #[must_use]
    pub fn digs(&self, pier: &Pier) -> Meters {
        let (depth, speed, wide) = (self.depth.value(), self.speed.value(), pier.wide.value());
        if depth <= 0.0 || wide <= 0.0 || speed < STARTS * self.critical().value() {
            return Meters::new(0.0);
        }
        let quick = speed / det::sqrt(G * depth);
        let skew = pier.skew.value().abs();
        // The rule's own: past 5 degrees the length says it all, and no nose helps or hinders.
        let nose = match pier.nose {
            _ if skew > ASKEW => 1.0,
            Nose::Square => 1.1,
            Nose::Round => 1.0,
            Nose::Sharp => 0.9,
        };
        let (sin, cos) = det::sin_cos(skew);
        let long = det::min(pier.long.value() / wide, 12.0);
        let skewed = det::pow(cos + long * sin, 0.65);
        let share = 2.0 * nose * skewed * FORMS * det::pow(wide / depth, 0.65) * det::pow(quick, 0.43);
        let most = if quick > 0.8 { 3.0 } else { 2.4 };
        Meters::new(det::min(share * depth, most * wide * skewed))
    }

    /// How long until a hole at a pier `wide` across is as deep as it gets.
    #[must_use]
    pub fn takes(&self, wide: Meters) -> Seconds {
        let critical = det::max(self.critical().value(), 1e-6);
        let speed = det::clamp(self.speed.value(), STARTS * critical, critical);
        let over = self.depth.value() / wide.value();
        let shallow = if over < 6.0 { 0.64 * det::pow(over, 0.25) } else { 1.0 };
        Seconds::new(48.26 * shallow * wide.value() / speed * (speed / critical - 0.4) * DAY)
    }
}

/// A hole at a pier.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hole {
    /// How deep it is at the nose, under the bed.
    pub deep: Meters,
}

impl Hole {
    /// `dt` of `stream` at `pier`: it goes on from as far along its own curve as it is deep. A hole deeper than the stream would dig stays.
    pub fn step(&mut self, stream: &Stream, pier: &Pier, dt: Seconds) {
        let most = stream.digs(pier).value();
        let now = self.deep.value();
        if most <= now {
            return;
        }
        let critical = stream.critical().value();
        let ease = critical / det::clamp(stream.speed.value(), STARTS * critical, critical);
        let whole = stream.takes(pier.wide).value();
        // How far along the curve it is, `ln(t / t_e)`, below 0.
        let share = det::max(now / most, 1e-9);
        let along = -det::pow(-det::ln(share) / 0.03, 1.0 / 1.6) / ease;
        let time = det::max(whole * det::exp(along), LEAST) + dt.value();
        let left = det::min(det::ln(time / whole), 0.0).abs() * ease;
        self.deep = Meters::new(det::max(now, most * det::exp(-0.03 * det::pow(left, 1.6))));
    }

    /// How deep it is `away` from the pier's foot, its sides standing at `repose`.
    #[must_use]
    pub fn at(&self, away: Meters, repose: Radians) -> Meters {
        let falls = det::tan(repose.value()) * det::max(away.value(), 0.0);
        Meters::new(det::max(self.deep.value() - falls, 0.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PIER: Pier =
        Pier { wide: Meters::new(1.2), long: Meters::new(6.0), nose: Nose::Round, skew: Radians::new(0.0) };

    fn stream(depth: f64, speed: f64, grain: f64) -> Stream {
        Stream { depth: Meters::new(depth), speed: MetersPerSecond::new(speed), grain: Meters::new(grain) }
    }

    /// 4 m of water at 2.5 m/s, `Fr` 0.399: `4 · 2.2 (0.3)^0.65 (0.399)^0.43`, 2.71 m, under the 2.88 of 2.4 widths; 15° askew, `(cos 15° + 5 sin 15°)^0.65` as much, 1.69. At half the speed that moves its 2 mm bed, 0.98 m/s, nothing.
    #[test]
    fn a_hole_is_as_deep_as_the_highway_rule_has_it() {
        let flood = stream(4.0, 2.5, 0.002);
        let straight = flood.digs(&PIER).value();
        let askew = flood.digs(&Pier { skew: Radians::new(15.0_f64.to_radians()), ..PIER }).value();
        println!("{straight:.3} m, askew {askew:.3} m, moves from {:.3} m/s", flood.critical().value());
        assert!((straight - 2.71).abs() < 0.02 && (askew / straight - 1.69).abs() < 0.01);
        assert!((flood.critical().value() - 0.983).abs() < 0.005);
        assert!(stream(4.0, 0.45, 0.002).digs(&PIER).value() <= 0.0);
        // A sharp nose saves a tenth where the water comes straight at it, and nothing where it comes 15° askew.
        let sharp = |skew: f64| flood.digs(&Pier { nose: Nose::Sharp, skew: Radians::new(skew.to_radians()), ..PIER });
        assert!(
            (sharp(0.0).value() / straight - 0.9).abs() < 1e-12 && (sharp(15.0).value() / askew - 1.0).abs() < 1e-12
        );
    }

    /// Logs 7 m long, 1.2 m deep in 4 m of water at 2.5 m/s make 1.2 m of pier `(0.468 · 7 + 3.532 · 1.2) / 4`, 1.88 m, and the hole `1.566^0.65` as deep, 1.34 times. They drag with `0.9 · 1000 · 6.25 · 8.4`, 47 kN. A raft twice as long as the water is deep counts for less.
    #[test]
    fn driftwood_makes_a_pier_wider() {
        let flood = stream(4.0, 2.5, 0.002);
        let raft = Raft { wide: Meters::new(7.0), long: Meters::new(3.0), thick: Meters::new(1.2) };
        let wide = raft.widens(&flood, PIER.wide);
        let deeper = flood.digs(&Pier { wide, ..PIER }).value() / flood.digs(&PIER).value();
        let far = Raft { long: Meters::new(8.0), ..raft }.widens(&flood, PIER.wide).value();
        println!("{:.3} m, {deeper:.3} times as deep, {:.0} N; far {far:.3}", wide.value(), raft.drags(&flood).value());
        assert!((wide.value() - 1.879).abs() < 0.002 && (deeper - 1.338).abs() < 0.005);
        assert!((raft.drags(&flood).value() - 47_250.0).abs() < 1.0 && far < wide.value() && far > 1.2);
        assert!(Raft::default().widens(&flood, PIER.wide) == PIER.wide);
    }

    /// At the bed's own critical speed a pier 1.2 m wide in 4 m has its whole hole after `48.26 · 0.64 (3.33)^0.25 · 1.2 / 0.983 · 0.6`, 30.6 days; after a tenth of that it is `exp(−0.03 (ln 10)^1.6)` as deep, 0.892, and after eight hours 0.71.
    /// Stepped by the minute it comes to the same.
    #[test]
    fn it_digs_quickly_at_first_and_slowly_after() {
        let edge = stream(4.0, 0.983, 0.002);
        let whole = edge.takes(PIER.wide).value() / DAY;
        let most = edge.digs(&PIER).value();
        let mut hole = Hole::default();
        let mut at = Vec::new();
        for minute in 1..=(3 * 1440 + 90) {
            hole.step(&edge, &PIER, Seconds::new(60.0));
            if minute == 480 || minute == 3 * 1440 + 86 {
                at.push(hole.deep.value() / most);
            }
        }
        println!("{whole:.1} days, {at:.3?} of {most:.2} m");
        assert!((whole - 30.6).abs() < 0.4 && (at[0] - 0.71).abs() < 0.02 && (at[1] - 0.892).abs() < 0.01);
        // The flood over, it stays.
        let before = hole;
        hole.step(&stream(1.0, 0.4, 0.002), &PIER, Seconds::new(DAY));
        assert!(hole == before);
    }
}
