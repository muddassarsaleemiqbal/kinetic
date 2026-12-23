//! A wing that bends and twists, and what that does in fast air: divergence and flutter (`docs/catalogue/aero.md`, wing; Bisplinghoff,
//! Ashley and Halfman, *Aeroelasticity*, 1955, chapters 8 and 9; Theodorsen, NACA Report 496, 1935).
//!
//! Each half of the wing is a uniform beam built in at the root, moving in its first bending shape and its first twisting shape (Ritz): two
//! numbers a side, the tip's rise and the tip's twist. The twist adds to the angle the strips meet the air at, the rise's speed takes from it, and the
//! strips' own forces ([`Wing::strip_forces`]) push the two.
//!
//! - **Why it flutters.** The lift acts ahead of the line the wing twists about, so a twist lifts it and lifting twists it: that alone tears a wing off at its
//!   divergence speed. The wing's mass lies behind that line, so its rise and its twist drive one another; as the air stiffens the one and softens the other their rates
//!   come together, and past the flutter speed each swing is greater than the last.
//! - **The air's lag.** A change of angle has half its lift at once and the rest as its wake is left behind ([`Lag`]). It acts on what the bending adds; the rest of
//!   the wing's motion is as slow as it always was.
//! - **The air's mass.** What the wing pushes along, `π ρ b²` a metre, with Theodorsen's terms.
//!
//! - **The body gives.** A light aeroplane's wings are much of its mass and most of its inertia in roll, so as they swing the rest of it moves the other way.
//!   The engine's body is the whole aeroplane, wings and all, about their common middle: what the wing's swing throws about that middle is taken here, off the
//!   swing's own mass, and the strips feel it. The two halves then swing together, the body heaving, or against one another, the body rolling, each at
//!   its own rate. The heave and the roll themselves are too small to show on the body, and are left out there.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_units::{Hertz, Kilograms, KilogramsPerCubicMeter, Meters, Radians, Seconds};

use crate::{Lag, Wing, wing::Push};

/// The first bending shape's root of `cosh x cos x = −1`, over the beam's length.
const FIRST: f64 = 1.875_104_068_711_961;
/// Its other constant, `(cosh x + cos x) / (sinh x + sin x)`.
const SHAPE: f64 = 0.734_095_513_758_902;
/// Where the shapes' product is integrated.
const POINTS: u32 = 200;

/// Its own step, s.
const FINE: f64 = 5e-4;

/// How a half wing is built, the same all along it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spar {
    /// Its mass a metre, kg/m.
    pub mass: f64,
    /// Its moment of inertia about the line it twists about, a metre, kg·m.
    pub inertia: f64,
    /// Where that line lies, and where its mass does, shares of the chord from the leading edge.
    pub axis: f64,
    /// See [`Spar::axis`].
    pub heavy: f64,
    /// Its stiffness in bending, `EI`, and in twisting, `GJ`, N·m².
    pub bends: f64,
    /// See [`Spar::bends`].
    pub twists: f64,
    /// Its own damping, a share of critical: riveted metal's is about 0.01.
    pub damping: f64,
    /// How far its tip may rise and twist before it breaks, m and rad.
    pub breaks: [f64; 2],
}

/// What the wing is fixed to, as it goes this step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Root {
    /// How fast the body throws each half's middle up, m/s², gravity counted: 9.81 standing.
    pub lifted: [f64; 2],
    /// The body's mass, its wings' counted.
    pub mass: Kilograms,
    /// Its moment of inertia about the wing's chord, its wings' counted, kg·m².
    pub rolls: f64,
}

impl Root {
    /// One so heavy that the wing's swing does not move it.
    #[must_use]
    pub const fn held(lifted: [f64; 2]) -> Self {
        Self { lifted, mass: Kilograms::new(f64::INFINITY), rolls: f64::INFINITY }
    }
}

/// How one half stands: its tip's rise, m, and twist, rad, and how fast each goes.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Half {
    at: [f64; 2],
    rate: [f64; 2],
}

/// A strip as the flexing sees it: its half, its shapes, its chord and length, and the air's lag on it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Piece {
    half: usize,
    shapes: [f64; 2],
    /// How far out it is, m.
    out: f64,
    chord: f64,
    long: f64,
    lag: Lag,
    /// The upwash the bending adds, m/s, as it acts.
    adds: f64,
    /// The air's speed along the chord at the last step.
    going: f64,
}

/// A wing's bending and twisting.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flex {
    spar: Spar,
    /// The half's length and its mean chord, m.
    long: f64,
    chord: f64,
    /// How far out its root is, m.
    root: f64,
    halves: [Half; 2],
    pieces: Vec<Piece>,
    /// The shapes' product over the length, a share of it.
    both: f64,
    broken: [bool; 2],
}

/// The first bending shape at `x` of the length, 1 at the tip.
fn bending(x: f64) -> f64 {
    let b = FIRST * x;
    let (up, down) = (det::exp(b), det::exp(-b));
    let (cosh, sinh) = (0.5 * (up + down), 0.5 * (up - down));
    0.5 * (cosh - det::cos(b) - SHAPE * (sinh - det::sin(b)))
}

/// The first twisting shape.
fn twisting(x: f64) -> f64 {
    det::sin(0.5 * PI * x)
}

impl Flex {
    /// `wing`'s, its two halves built as `spar` says and built in `root` from its middle (nothing for a wing whose whole span bends). A wing with
    /// strips on one side only has one half.
    #[must_use]
    pub fn new(wing: &Wing, spar: Spar, root: Meters) -> Self {
        let ends = wing.strips().iter().flat_map(|s| [s.start.y.abs(), s.end.y.abs()]);
        let long = (ends.fold(0.0, det::max) - root.value()).max(1e-3);
        let pieces: Vec<Piece> = wing
            .strips()
            .iter()
            .zip(wing.control_points())
            .map(|(s, at)| {
                let x = det::clamp((at.y.abs() - root.value()) / long, 0.0, 1.0);
                Piece {
                    half: usize::from(at.y < 0.0),
                    shapes: [bending(x), twisting(x)],
                    out: at.y.abs(),
                    chord: s.chord.value(),
                    long: (s.end - s.start).length(),
                    lag: Lag::default(),
                    adds: 0.0,
                    going: 0.0,
                }
            })
            .collect();
        let area: f64 = pieces.iter().map(|p| p.chord * p.long).sum();
        let chord = area / pieces.iter().map(|p| p.long).sum::<f64>().max(1e-9);
        let both = (0..POINTS)
            .map(|k| (f64::from(k) + 0.5) / f64::from(POINTS))
            .map(|x| bending(x) * twisting(x) / f64::from(POINTS))
            .sum();
        Self {
            spar,
            long,
            chord,
            root: root.value(),
            halves: [Half::default(), Half::default()],
            pieces,
            both,
            broken: [false; 2],
        }
    }

    /// Each half's tip's rise.
    #[must_use]
    pub fn rises(&self) -> [Meters; 2] {
        [&self.halves[0], &self.halves[1]].map(|h| Meters::new(h.at[0]))
    }

    /// Each half's tip's twist, nose up.
    #[must_use]
    pub fn twists(&self) -> [Radians; 2] {
        [&self.halves[0], &self.halves[1]].map(|h| Radians::new(h.at[1]))
    }

    /// Whether each half has bent or twisted past what it holds. It then stands still and adds nothing.
    #[must_use]
    pub const fn broken(&self) -> [bool; 2] {
        self.broken
    }

    /// Which half strip `i` is on: 0 the wing's `+y`.
    #[must_use]
    pub fn half(&self, i: usize) -> usize {
        self.pieces.get(i).map_or(0, |p| p.half)
    }

    /// Builds it anew as `spar` says, bent as it is: a crack, a loose skin.
    pub const fn weaken(&mut self, spar: Spar) {
        self.spar = spar;
    }

    /// How it is built.
    #[must_use]
    pub const fn spar(&self) -> &Spar {
        &self.spar
    }

    /// Its rates in still air with none of the air's mass, bending and twisting apart.
    #[must_use]
    pub fn rings(&self) -> [Hertz; 2] {
        let Spar { mass, inertia, bends, twists, .. } = self.spar;
        let (bend, twist) = (FIRST / self.long, 0.5 * PI / self.long);
        [bend * bend * det::sqrt(bends / mass), twist * det::sqrt(twists / inertia)].map(|w| Hertz::new(w / (2.0 * PI)))
    }

    /// The upwash its bending adds at strip `i`, along the strip's lift, m/s: for [`Wing::solve`]'s air.
    #[must_use]
    pub fn adds(&self, i: usize) -> f64 {
        self.pieces.get(i).map_or(0.0, |p| p.adds)
    }

    /// How far out along each half its mass is thrown as the root goes up and down: the bending shape's middle.
    #[must_use]
    pub fn arms(&self) -> [DVec3; 2] {
        [DVec3::Y * self.arm(), DVec3::Y * -self.arm()]
    }

    /// See [`Flex::arms`].
    fn arm(&self) -> f64 {
        self.root + self.long / (FIRST * SHAPE)
    }

    /// What a half's mass throws the body with as its tip rises and twists at 1 m/s and 1 rad/s, kg·m/s.
    fn throws(&self) -> [f64; 2] {
        let behind = (self.spar.heavy - self.spar.axis) * self.chord;
        [self.spar.mass * SHAPE / FIRST * self.long, -self.spar.mass * behind * 2.0 / PI * self.long]
    }

    /// After `wing` was solved in air of `density`: `dt` on under its strips' forces, fixed to `root`. The upwash it will add to the next solve is set.
    ///
    /// The wing swings ten and more times a second, and what its own swing does to the air must not come a world step late, which feeds a swing that the
    /// air in truth damps: so it goes in steps of half a millisecond, its strips' lift following its upwash between the solves by their own slopes.
    pub fn step(&mut self, wing: &Wing, density: KilogramsPerCubicMeter, root: Root, dt: Seconds) {
        let (whole, rho) = (dt.value().max(0.0), density.value());
        let root = self.carries(root);
        let pushes: Vec<Push> = (0..self.pieces.len()).filter_map(|i| wing.pushes(i)).collect();
        let mut going = [(0.0, 0.0); 2];
        for (p, push) in self.pieces.iter_mut().zip(&pushes) {
            p.going = push.speed;
            if let Some(g) = going.get_mut(p.half) {
                *g = (g.0 + p.going * p.long, g.1 + p.long);
            }
        }
        let speeds = going.map(|(sum, long)| if long > 0.0 { sum / long } else { 0.0 });
        let had: Vec<f64> = self.pieces.iter().map(|p| p.adds).collect();
        let mut left = whole;
        while left > 0.0 {
            let dt = if left < 1.5 * FINE { left } else { FINE };
            left -= dt;
            let push = self.pushed(&pushes, &had);
            self.swing(push, (rho, speeds, root), dt);
            self.lag(root, dt);
        }
    }

    /// `root` with at least the wing's own mass and roll inertia in it: a wing filled with water is in its body's mass whether the scene has told it or not.
    fn carries(&self, root: Root) -> Root {
        let far = (self.root + self.long).powi(3) - self.root.powi(3);
        let (mass, rolls) = (2.0 * self.spar.mass * self.long, self.spar.mass * far * 2.0 / 3.0);
        Root { mass: Kilograms::new(root.mass.value().max(mass)), rolls: root.rolls.max(rolls), ..root }
    }

    /// What `pushes`, solved with the upwash `had`, push each half's rise and twist with now.
    fn pushed(&self, pushes: &[Push], had: &[f64]) -> [[f64; 2]; 2] {
        let ahead = self.spar.axis - 0.25;
        let mut out = [[0.0; 2]; 2];
        for ((p, push), had) in self.pieces.iter().zip(pushes).zip(had) {
            let lift = push.lift + push.gains * (p.adds - had);
            if let Some(q) = out.get_mut(p.half) {
                q[0] += lift * p.shapes[0];
                q[1] += (lift * ahead * p.chord + push.moment) * p.shapes[1];
            }
        }
        out
    }

    /// `dt` on for both halves, which break past what they hold. Whole, they swing together and against one another; one left alone swings by itself.
    fn swing(&mut self, push: [[f64; 2]; 2], (rho, speeds, root): (f64, [f64; 2], Root), dt: f64) {
        let arm = self.arm();
        let (heaves, rolls) = (1.0 / root.mass.value(), arm * arm / root.rolls);
        let [first, second] = root.lifted;
        let beam = Beam { spar: self.spar, long: self.long, chord: self.chord, both: self.both, throws: self.throws() };
        let on = |k: usize| self.pieces.iter().any(|p| p.half == k);
        let there = [!self.broken[0] && on(0), !self.broken[1] && on(1)];
        if there == [true; 2] {
            let speed = 0.5 * (speeds[0] + speeds[1]);
            let [[rise, twist], [other_rise, other_twist]] = push;
            let way = |sign: f64| [0.5 * (rise + sign * other_rise), 0.5 * (twist + sign * other_twist)];
            let (mut both, mut each) = (Half::mixed(&self.halves, 1.0), Half::mixed(&self.halves, -1.0));
            both.step(&beam, way(1.0), (rho, speed, 0.5 * (first + second), 2.0 * heaves), dt);
            each.step(&beam, way(-1.0), (rho, speed, 0.5 * (first - second), 2.0 * rolls), dt);
            let two = [both, each];
            self.halves = [Half::sum(&two, 1.0), Half::sum(&two, -1.0)];
        } else {
            let alone = self.halves.iter_mut().zip(there).zip(push).zip(speeds.into_iter().zip(root.lifted));
            for (((half, _), push), (speed, lifted)) in alone.filter(|(((_, there), _), _)| *there) {
                half.step(&beam, push, (rho, speed, lifted, heaves + rolls), dt);
            }
        }
        let [most_rise, most_twist] = self.spar.breaks;
        for (half, broken) in self.halves.iter_mut().zip(&mut self.broken) {
            if half.at[0].abs() > most_rise || half.at[1].abs() > most_twist {
                (*broken, *half) = (true, Half::default());
            }
        }
    }

    /// The upwash that comes of the bending `dt` on, behind its lags.
    fn lag(&mut self, root: Root, dt: f64) {
        let behind = 0.75 - self.spar.axis;
        let throws = self.throws();
        let thrown = |h: &Half| h.rate[0] * throws[0] + h.rate[1] * throws[1];
        let (first, second) = (thrown(&self.halves[0]), thrown(&self.halves[1]));
        // The body goes the other way, up and round.
        let (up, round) = (-(first + second) / root.mass.value(), -self.arm() * (first - second) / root.rolls);
        for p in &mut self.pieces {
            let Some(half) = self.halves.get(p.half) else { continue };
            let twist = half.at[1] * p.shapes[1];
            let rises = half.rate[0] * p.shapes[0] + up + if p.half == 0 { round * p.out } else { -round * p.out };
            let whole = p.going * twist - rises + behind * p.chord * half.rate[1] * p.shapes[1];
            let along = 2.0 * p.going.abs() * dt / p.chord;
            p.adds = p.lag.follow(whole, along);
        }
    }
}

/// What a half's swing goes by.
struct Beam {
    spar: Spar,
    long: f64,
    chord: f64,
    both: f64,
    throws: [f64; 2],
}

impl Half {
    /// Half of the first and, by `sign`, the second of `two`.
    fn mixed(two: &[Self; 2], sign: f64) -> Self {
        let sum = Self::sum(two, sign);
        Self { at: sum.at.map(|x| 0.5 * x), rate: sum.rate.map(|x| 0.5 * x) }
    }

    /// The first and, by `sign`, the second of `two`.
    fn sum([a, b]: &[Self; 2], sign: f64) -> Self {
        let two = |a: [f64; 2], b: [f64; 2]| [a[0] + sign * b[0], a[1] + sign * b[1]];
        Self { at: two(a.at, b.at), rate: two(a.rate, b.rate) }
    }

    /// `dt` on under the strips' `push` in air of density `rho` at `speed`, its root thrown up at `lifted` and giving by `gives` for what throws it, 1/kg.
    fn step(
        &mut self,
        &Beam { ref spar, long, chord, both, throws }: &Beam,
        push: [f64; 2],
        (rho, speed, lifted, gives): (f64, f64, f64, f64),
        dt: f64,
    ) {
        let (b, a) = (0.5 * chord, 2.0 * spar.axis - 1.0);
        let behind = (spar.heavy - spar.axis) * chord;
        let air = PI * rho * b * b;
        // The shapes' squares over the length: a quarter of it and a half.
        let (rise, twist, both) = (0.25 * long, 0.5 * long, both * long);
        let mass = [
            (spar.mass + air) * rise - gives * throws[0] * throws[0],
            (air * b * a - spar.mass * behind) * both - gives * throws[0] * throws[1],
            (spar.inertia + air * b * b * (0.125 + a * a)) * twist - gives * throws[1] * throws[1],
        ];
        let (bend, turn) = (FIRST / long, 0.5 * PI / long);
        let stiff = [spar.bends * bend.powi(4) * rise, spar.twists * turn * turn * twist];
        let own = [stiff[0] / (spar.mass * rise), stiff[1] / (spar.inertia * twist)].map(det::sqrt);
        let damped = [2.0 * spar.damping * stiff[0] / own[0], 2.0 * spar.damping * stiff[1] / own[1]];
        // The air's own turning terms, which are not in the strips' steady lift.
        let force = [
            push[0] + air * speed * self.rate[1] * both - throws[0] * lifted,
            push[1] - air * speed * b * (0.5 - a) * self.rate[1] * twist - throws[1] * lifted,
        ];
        // The spar's springs by the middle of the step.
        let (h, q) = (0.5 * dt, 0.25 * dt * dt);
        let left = [mass[0] + h * damped[0] + q * stiff[0], mass[1], mass[2] + h * damped[1] + q * stiff[1]];
        let ([rise, twist], [rises, twists]) = (self.at, self.rate);
        let right = [
            force[0] - damped[0] * rises - stiff[0] * (rise + h * rises),
            force[1] - damped[1] * twists - stiff[1] * (twist + h * twists),
        ];
        let det = left[0] * left[2] - left[1] * left[1];
        let gains = [(right[0] * left[2] - right[1] * left[1]) / det, (right[1] * left[0] - right[0] * left[1]) / det];
        self.rate = [rises + dt * gains[0], twists + dt * gains[1]];
        self.at = [rise + 0.5 * dt * (rises + self.rate[0]), twist + 0.5 * dt * (twists + self.rate[1])];
    }
}

#[cfg(test)]
mod tests;
