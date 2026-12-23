//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1; `damage-wear-structure.md` §4.1): three M12 studs on a plate, a nut on
//! each done up to 56 N·m and taken off again, time after time, by one steady wrench ([`kn_structure::Nut`]).
//!
//! The first is plain steel with oil on it, and never tires. The second is stainless, run on dry: at the pressure in its threads two stainless
//! steels gall, and in the first or second round the nut takes more than its stud does, which twists off. The third is the same stainless steel with paste on it.

use core::f64::consts::PI;

use kn_math::{DQuat, DVec3};
use kn_physics::Pose;
use kn_structure::{Bolt, Nut};
use kn_units::{Meters, NewtonMeters, NewtonsPerMeter, Pascals, Radians, SquareMeters};

/// A frame, s, and how fast the wrench turns, rad/s.
const FRAME: f64 = 1.0 / 60.0;
const TURNS: f64 = 1.5;
/// What the wrench clicks at, N·m: the book's for a greased A2-70 M12.
const CLICKS: f64 = 56.0;
/// How far a nut is backed off its seat before it is run on again, m: a turn and a bit.
const BACKED: f64 = 2.0e-3;
/// What two of one stainless steel gall at (ASTM G98's kind of test: some 50 MPa for 304 on itself).
const GALLS: Pascals = Pascals::new(50e6);
/// Where they stand.
const PLACES: [f64; STUDS] = [-0.5, 0.0, 0.5];
/// How many studs there are.
pub const STUDS: usize = 3;
/// How much larger than life they are drawn.
const BIG: f64 = 8.0;

/// What one of them shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Studded {
    /// The torque its nut takes now, N·m, and the pull it clamps with, N.
    pub torque: f64,
    /// The pull it clamps with, N.
    pub clamps: f64,
    /// The pressure between its threads, Pa, and how far they have galled together, 0 to 1.
    pub threads: (f64, f64),
    /// How often it has been done up.
    pub rounds: u32,
    /// Whether its stud has twisted off.
    pub off: bool,
}

/// One stud, its nut and the wrench on it.
#[derive(Clone, Copy)]
struct Worked {
    nut: Nut,
    /// Whether it is going on.
    on: bool,
    angle: f64,
    shown: Studded,
}

/// The three of them.
pub struct Seizing {
    studs: [Worked; STUDS],
}

/// An M12 of `ultimate` strength and `friction` in thread and head.
const fn stud(ultimate: f64, friction: f64) -> Bolt {
    Bolt {
        pitch: Meters::new(1.75e-3),
        pitch_diameter: Meters::new(10.863e-3),
        stress_area: SquareMeters::new(84.3e-6),
        head_radius: Meters::new(7.75e-3),
        thread_friction: friction,
        head_friction: friction,
        ultimate: Pascals::new(ultimate),
        shear_factor: 0.6,
    }
}

impl Default for Seizing {
    fn default() -> Self {
        Self::new()
    }
}

impl Seizing {
    /// New studs, their nuts just seated.
    #[must_use]
    pub fn new() -> Self {
        let nut = |bolt| Nut::tightened(bolt, NewtonMeters::new(0.0), NewtonsPerMeter::new(2.5e8), Meters::new(10e-3));
        let all = [nut(stud(800e6, 0.14)), nut(stud(700e6, 0.30)).that_galls(GALLS), nut(stud(700e6, 0.12))];
        Self { studs: all.map(|nut| Worked { nut, on: true, angle: 0.0, shown: Studded::default() }) }
    }

    /// One frame of the wrench on each.
    pub fn frame(&mut self) {
        for s in &mut self.studs {
            // In small turns: the torque climbs by tens of newton metres in a few degrees.
            for _ in 0..8 {
                s.turn(TURNS * FRAME / 8.0);
            }
        }
    }

    /// What they show.
    #[must_use]
    pub fn standing(&self) -> [Studded; STUDS] {
        self.studs.map(|s| s.shown)
    }

    /// The plate, the studs, their nuts and the wrench on each, as boxes, drawn large.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = vec![(DVec3::new(1.7, 0.1, 0.6), Pose::at(DVec3::Y * 1.35))];
        let across = 0.018 * BIG;
        for (s, x) in self.studs.iter().zip(PLACES) {
            let seat = DVec3::new(x, 1.4, 0.0);
            let turn = DQuat::from_rotation_y(-s.angle);
            let up = 0.5 * across + BIG * s.nut.gap().value();
            let tall = if s.shown.off { 0.6 * across } else { 2.2 * across };
            // As round as three boxes one through another make it.
            for k in 0_u8..3 {
                let k = f64::from(k);
                let side = DVec3::new(0.012 * BIG, tall - 0.004 * k, 0.012 * BIG / 3.0_f64.sqrt());
                let turned = DQuat::from_rotation_y(PI / 3.0 * k);
                out.push((side, Pose::new(seat + DVec3::Y * (0.5 * tall - 0.002 * k), turned)));
            }
            // A twisted off stud's nut lies on the plate beside it.
            let at = if s.shown.off { seat + DVec3::new(0.12, 0.5 * across, 0.16) } else { seat + DVec3::Y * up };
            // Six sides, by three boxes one through another, each a little lower than the last.
            for k in 0_u8..3 {
                let k = f64::from(k);
                let side = DVec3::new(across, across * (0.96 - 0.05 * k), across / 3.0_f64.sqrt());
                out.push((side, Pose::new(at, turn * DQuat::from_rotation_y(PI / 3.0 * k))));
            }
            let arm = 0.36;
            let bar = at + turn * (DVec3::X * 0.5 * arm) + DVec3::Y * 0.2 * across;
            out.push((DVec3::new(arm, 0.03, 0.05), Pose::new(bar, turn)));
        }
        out
    }
}

impl Worked {
    /// Turns the wrench by `by`.
    fn turn(&mut self, by: f64) {
        if self.shown.off {
            return;
        }
        let needs = self.nut.resists(self.on).value();
        if needs >= self.nut.twists_off().value() {
            self.nut.snap();
            self.shown = Studded { off: true, torque: 0.0, clamps: 0.0, ..self.shown };
            return;
        }
        // Where it clicks before the nut is down, more is put on it.
        if self.on && needs >= CLICKS && self.nut.gap() <= Meters::ZERO {
            self.on = false;
            self.shown.rounds += 1;
        } else if !self.on && self.nut.gap().value() > BACKED {
            self.on = true;
        }
        let way = if self.on { by } else { -by };
        self.nut.turn(Radians::new(way));
        self.angle = (self.angle + way) % (2.0 * PI);
        self.shown.torque = needs;
        self.shown.clamps = self.nut.preload().value();
        self.shown.threads = (self.nut.bears().value(), self.nut.seized());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// In three minutes the oiled and the pasted nuts have been on and off a dozen times and are as they were. The dry stainless one has twisted its
    /// stud off by its third round, never having clamped with half of what the pasted one did for the same torque.
    #[test]
    fn dry_stainless_twists_off_and_paste_saves_it() {
        let mut s = Seizing::new();
        let mut most = [0.0_f64; STUDS];
        for _ in 0..60 * 180 {
            s.frame();
            for (m, n) in most.iter_mut().zip(s.standing()) {
                *m = m.max(n.clamps);
            }
        }
        let [oiled, dry, pasted] = s.standing();
        println!("{oiled:?}\n{dry:?}\n{pasted:?}\n{most:.0?}");
        assert!(dry.off && dry.rounds <= 3 && most[1] < 0.5 * most[2]);
        assert!(!oiled.off && !pasted.off && oiled.rounds >= 8 && pasted.threads.1 == 0.0);
    }
}
