//! How a straight member bends, twists and stretches under what it carries, for a frame or a boom that is seen to give (`damage-wear.md`, the core's list; plan §17.2).
//!
//! Elementary beam theory (Gere and Goodno, *Mechanics of Materials*, 8th ed., ch. 9 and §3.4): the moment at each place along it, linear in it between loads, over `E I` is its curvature, the torque over
//! `G J` its twist, the pull over `E A` its stretch. Shear is left out, a few hundredths for anything longer than ten depths. Small turns: what it gives is far less than its length.

use kn_body::Material;
use kn_math::DVec3;
use kn_units::{Meters, MetersToFourth};

use crate::member::steel::over_shear;
use crate::{JointLoad, Member, Section};

/// How one place of a member stands from where it would, rigid, in the member's axes.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gives {
    /// How far it has moved, m.
    pub shift: DVec3,
    /// How far it has turned, a rotation vector, rad.
    pub turn: DVec3,
}

/// A member's stiffness: `E A`, `G J`, and `E I` about its `y` and `z`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Stiff {
    pull: f64,
    about: DVec3,
}

impl Stiff {
    fn of(section: &Section, material: &Material) -> Self {
        let e = material.youngs_modulus.value();
        let [iy, iz] = section.second_moments().map(MetersToFourth::value);
        let twist = section.torsion_constant().value() / over_shear(material);
        Self { pull: e * section.area().value(), about: DVec3::new(twist, iy, iz) * e }
    }

    /// Whether it has any.
    fn holds(&self) -> bool {
        self.pull > 0.0 && self.about.min_element() > 0.0
    }
}

impl Member {
    /// How its far end stands from its near one, `length` away along `x`, under `load`, what the near side gives the far side at `at` along it, nothing else acting between.
    #[must_use]
    pub fn gives(&self, length: Meters, at: Meters, load: &JointLoad) -> Gives {
        let mut stiff = Stiff::of(&self.section, &self.material);
        // Welded at both ends its flanges cannot slide past one another there ([`Section::twisting_stiffness`]).
        if stiff.holds() && length.value() > 0.0 {
            stiff.about.x = self.section.twisting_stiffness(length, &self.material).value() * length.value();
        }
        stiff.gives(length.value(), at.value(), load)
    }
}

impl Stiff {
    /// [`Member::gives`] over the length `l`.
    fn gives(&self, l: f64, a: f64, load: &JointLoad) -> Gives {
        let stiff = self;
        if !stiff.holds() {
            return Gives::default();
        }
        // The moment at `x` is `M + (a − x) S`; the far side is turned against what holds it.
        let (moment, shear) = (load.moment, DVec3::new(0.0, -load.force.z, load.force.y));
        let turn = -(moment * l + shear * (a * l - 0.5 * l * l)) / stiff.about;
        let lever = -(moment * (0.5 * l * l) + shear * (0.5 * a * l * l - l * l * l / 6.0)) / stiff.about;
        let shift = DVec3::new(-load.force.x * l / stiff.pull, 0.0, 0.0) + lever.cross(DVec3::X);
        Gives { shift, turn }
    }
}

/// A load on a boom, in its own axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pull {
    /// Where along it, m from its near end.
    pub at: f64,
    /// The force, N.
    pub force: DVec3,
    /// The moment about its axis there, N·m.
    pub moment: DVec3,
}

/// How many pieces a boom is worked out in.
const PIECES: usize = 32;

/// A boom, one body of one section from end to end, as it bends under the loads on it ([`Bow::of`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Bow {
    length: f64,
    /// How its places stand, evenly along it from end to end.
    places: Vec<Gives>,
}

impl Bow {
    /// The boom `member`, `length` long, under `pulls`. What they leave over, its weight and its inertia, is taken as spread evenly along it, a force and a moment for each metre (inertia relief). It
    /// is seen from the two places `held` along it, where pins hold it to what does not bend: neither moves, and it does not twist at the first.
    #[must_use]
    pub fn of(member: &Member, length: Meters, held: [Meters; 2], pulls: &[Pull]) -> Self {
        let (stiff, l) = (Stiff::of(&member.section, &member.material), length.value());
        if !(stiff.holds() && l > 0.0) {
            return Self { length: l, places: vec![Gives::default(); 2] };
        }
        let force = -pulls.iter().map(|p| p.force).sum::<DVec3>() / l;
        // About its near end: what the evenly spread force does not balance, evenly spread as a moment.
        let turning = pulls.iter().map(|p| p.moment + DVec3::X.cross(p.force) * p.at).sum::<DVec3>();
        let moment = -(turning / l + DVec3::X.cross(force) * (0.5 * l));
        let step = l / count(PIECES);
        // What the part before `x` gives the part past it is what acts on the part before it.
        let through = |x: f64| {
            let near = pulls.iter().filter(|p| p.at < x);
            let (f, m) = near.fold((force * x, moment * x + DVec3::X.cross(force) * (-0.5 * x * x)), |(f, m), p| {
                (f + p.force, m + p.moment + DVec3::X.cross(p.force) * (p.at - x))
            });
            JointLoad { force: f, moment: m }
        };
        let mut places = vec![Gives::default()];
        let mut at = Gives::default();
        for k in 0..PIECES {
            let load = through((count(k) + 0.5) * step);
            let g = stiff.gives(step, 0.5 * step, &load);
            at = Gives { shift: at.shift + at.turn.cross(DVec3::X * step) + g.shift, turn: at.turn + g.turn };
            places.push(at);
        }
        let mut bow = Self { length: l, places };
        bow.hold(held.map(|h| h.value().clamp(0.0, l)));
        bow
    }

    /// Goes `part` of the way to how `to` stands.
    pub fn follow(&mut self, to: &Self, part: f64) {
        self.length = to.length;
        self.places.resize(to.places.len(), Gives::default());
        for (p, t) in self.places.iter_mut().zip(&to.places) {
            *p = Gives { shift: p.shift.lerp(t.shift, part), turn: p.turn.lerp(t.turn, part) };
        }
    }

    /// Turns and moves it whole until it stands still at `a` and `b`.
    fn hold(&mut self, [a, b]: [f64; 2]) {
        let [near, far] = [a, b].map(|x| self.at(Meters::new(x)));
        let turn = if (b - a).abs() > 1e-6 * self.length {
            let slope = (far.shift - near.shift) / (b - a);
            // `turn × x` is the slope across it.
            DVec3::new(near.turn.x, -slope.z, slope.y)
        } else {
            near.turn
        };
        let step = self.length / count(self.places.len().saturating_sub(1).max(1));
        for (k, p) in self.places.iter_mut().enumerate() {
            p.shift -= near.shift + turn.cross(DVec3::X * (count(k) * step - a));
            p.turn -= turn;
        }
    }

    /// How the place `x` along it stands.
    #[must_use]
    pub fn at(&self, x: Meters) -> Gives {
        let last = self.places.len().saturating_sub(1);
        if last == 0 || self.length <= 0.0 {
            return Gives::default();
        }
        let part = (x.value() / self.length).clamp(0.0, 1.0) * count(last);
        let k = (0..last).take_while(|&k| count(k + 1) <= part).count().min(last - 1);
        let (Some(a), Some(b)) = (self.places.get(k), self.places.get(k + 1)) else { return Gives::default() };
        let s = part - count(k);
        Gives { shift: a.shift.lerp(b.shift, s), turn: a.turn.lerp(b.turn, s) }
    }
}

/// `n` as a number.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 100 mm square box, 5 mm thick.
    fn member() -> Member {
        let m = Meters::new;
        Member { section: Section::Box { height: m(0.1), width: m(0.1), wall: m(0.005) }, material: Material::STEEL }
    }

    fn near(a: f64, b: f64, by: f64) {
        assert!((a / b - 1.0).abs() < by, "{a} against {b}");
    }

    /// Out from a wall with a load at its end: `P L³ / 3 E I` down and `P L² / 2 E I` round, wherever between the joint that reads its load stands; twisted by `T L / G J`, drawn by `N L / E A`.
    #[test]
    fn a_cantilever_gives_by_the_book() {
        let (member, l) = (member(), 2.0);
        let ei = 210e9 * member.section.second_moments()[1].value();
        for at in [0.0, 0.7, 2.0] {
            // The wall side gives the far side a push up of 1 kN and the moment of it out to the end.
            let load = JointLoad { force: DVec3::new(-5e4, 1e3, 0.0), moment: DVec3::new(-300.0, 0.0, 1e3 * (l - at)) };
            let g = member.gives(Meters::new(l), Meters::new(at), &load);
            near(-g.shift.y, 1e3 * l.powi(3) / (3.0 * ei), 1e-12);
            near(-g.turn.z, 1e3 * l * l / (2.0 * ei), 1e-12);
            near(g.shift.x, 5e4 * l / (210e9 * member.section.area().value()), 1e-12);
            near(g.turn.x, 300.0 * l * 2.6 / (210e9 * member.section.torsion_constant().value()), 1e-12);
            assert!(g.shift.z == 0.0 && g.turn.y == 0.0);
        }
    }

    /// Hung by both ends with a load in the middle it sags `P L³ / 48 E I`; under its own weight alone, borne by its ends, `5 w L⁴ / 384 E I`.
    #[test]
    fn a_beam_on_two_pins_sags_by_the_book() {
        let (member, l) = (member(), 4.0);
        let ei = 210e9 * member.section.second_moments()[1].value();
        let up = |at: f64, f: f64| Pull { at, force: DVec3::Y * f, moment: DVec3::ZERO };
        let ends = [Meters::new(0.0), Meters::new(l)];
        let sag = |pulls: &[Pull]| -Bow::of(&member, Meters::new(l), ends, pulls).at(Meters::new(0.5 * l)).shift.y;
        near(sag(&[up(0.0, 500.0), up(0.5 * l, -1e3), up(l, 500.0)]), 1e3 * l.powi(3) / (48.0 * ei), 3e-3);
        near(sag(&[up(0.0, 500.0), up(l, 500.0)]), 5.0 * (1e3 / l) * l.powi(4) / (384.0 * ei), 3e-3);
    }

    /// A telehandler's boom, pinned at its foot, held up by its ram a third of the way and loaded at its tip, bends down past the ram and up between its pins.
    #[test]
    fn a_boom_bends_over_its_ram() {
        let (member, l) = (member(), 3.0);
        let up = |at: f64, f: f64| Pull { at, force: DVec3::Y * f, moment: DVec3::ZERO };
        // Balanced by itself: 2 kN at the tip, 6 up at the ram, 4 down at the foot.
        let held = [Meters::new(0.0), Meters::new(1.0)];
        let bow = Bow::of(&member, Meters::new(l), held, &[up(0.0, -4e3), up(1.0, 6e3), up(l, -2e3)]);
        let y = |x: f64| bow.at(Meters::new(x)).shift.y;
        let ei = 210e9 * member.section.second_moments()[1].value();
        // `P a² (l + a) / 3 E I` past the ram, `a` beyond it and `l` between the pins.
        near(-y(3.0), 2e3 * 4.0 * 3.0 / (3.0 * ei), 3e-3);
        assert!(y(0.0).abs() < 1e-12 && y(1.0).abs() < 1e-12 && y(0.5) > 0.0);
    }
}
