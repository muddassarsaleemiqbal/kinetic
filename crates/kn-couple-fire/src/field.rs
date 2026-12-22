//! A field that burns (`damage-wear-impacts.md` §7): ground laid out in squares, each with what grows on it, how wet that is and how high it lies, and
//! fire that runs from square to square by Rothermel's model ([`kn_fire::grass`]).
//!
//! - **It runs** from every square it holds to the sixteen round it, each at the pace the fire has that way: with the wind, up the slope, or slowly
//!   back against both. So a fire lit at a point grows as the ellipse real ones do, to within the few percent that sixteen ways leave (M. A.
//!   Finney's minimum travel time, 2002, by steps).
//! - **Bare ground stops it** where that is wider than its flames reach over: a road, a ploughed strip, what has burnt already, what was wetted.
//! - **It gives its heat** as flames standing on its squares, leaning in the wind, that warm and light whatever stands there
//!   ([`Field::flames`] into [`crate::Blaze::round`]); and any other fire's flame that touches it lights it ([`Field::lights`]).
//!
//! What the wind is the caller says, 10 m up; the grass itself slows it.

use kn_fire::{Bed, Dead, Front};
use kn_math::{DVec3, det};
use kn_units::{Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds, Watts};

use crate::flame::Flame;

/// The squares a square's fire runs to.
const WAYS: [[i32; 2]; 16] = [
    [1, 0],
    [2, 1],
    [1, 1],
    [1, 2],
    [0, 1],
    [-1, 2],
    [-1, 1],
    [-2, 1],
    [-1, 0],
    [-2, -1],
    [-1, -1],
    [-1, -2],
    [0, -1],
    [1, -2],
    [1, -1],
    [2, -1],
];
/// How long fine dead fuel takes to come most of the way to the air's own moisture (its class's name, the 1-hour fuels).
const LAG: Seconds = Seconds::new(3_600.0);
/// The furthest a front looks over bare ground, in squares.
const LOOKS: i32 = 24;

/// Fire on a square.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Alight {
    /// How far it has run each way, m.
    ran: [f64; 16],
    /// Whether it still has somewhere to go.
    open: bool,
    /// The pace it came at.
    pace: MetersPerSecond,
    /// What a metre of its front gives, W/m.
    pub line: f64,
    /// What it gives.
    pub heat: Watts,
    /// How long its flames are.
    pub flames: Meters,
}

/// A square of ground.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Square {
    /// What grows there, if anything.
    pub bed: Option<Bed>,
    /// The water in it, as a share of its dry weight.
    pub moisture: f64,
    /// How high it lies, m.
    pub high: f64,
    /// The share of it not burnt yet.
    pub left: f64,
    /// The fire on it.
    pub fire: Option<Alight>,
}

impl Square {
    /// Whether something stands here that a fire could take.
    fn takes(&self) -> bool {
        self.fire.is_none() && self.left >= 1.0 && self.bed.is_some_and(|b| self.moisture < b.damp)
    }

    /// Whether a front that comes here has to be let over it: nothing here burns or has burnt.
    fn bare(&self) -> bool {
        self.fire.is_none() && self.left > 0.0 && !self.takes() || self.bed.is_none()
    }
}

/// What a fire found one way.
enum Finds {
    /// Fuel, this far off.
    Fuel(usize, f64),
    /// What burns or has burnt.
    Ash,
    /// Bare ground too wide for it, or the field's end.
    Stopped,
}

/// A field in squares.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Field {
    corner: DVec3,
    side: f64,
    count: [usize; 2],
    squares: Vec<Square>,
}

impl Field {
    /// `count` squares along x and z, each `side` across, from `corner` on, with what `lays` puts at a square's middle.
    #[must_use]
    pub fn new(corner: DVec3, side: Meters, count: [usize; 2], lays: impl Fn(DVec3) -> Square) -> Self {
        let mut field = Self { corner, side: side.value(), count, squares: Vec::new() };
        field.squares =
            (0..count[0] * count[1]).map(|k| lays(field.flat(k))).map(|s| Square { left: 1.0, ..s }).collect();
        field
    }

    /// A square's middle at the corner's height.
    fn flat(&self, k: usize) -> DVec3 {
        let [i, j] = [k % self.count[0].max(1), k / self.count[0].max(1)].map(|n| u32::try_from(n).unwrap_or(0));
        self.corner + DVec3::new(f64::from(i) + 0.5, 0.0, f64::from(j) + 0.5) * self.side
    }

    /// The squares in rows along x, each with its middle on the ground.
    pub fn squares(&self) -> impl Iterator<Item = (DVec3, &Square)> + '_ {
        self.squares.iter().enumerate().map(|(k, s)| (self.flat(k) + DVec3::Y * s.high, s))
    }

    /// How wide a square is.
    #[must_use]
    pub const fn side(&self) -> Meters {
        Meters::new(self.side)
    }

    /// The square `by` squares from square `k`.
    fn beside(&self, k: usize, by: [i32; 2]) -> Option<usize> {
        let [wide, long] = self.count;
        let at = |n: usize, by: i32, most: usize| {
            let to = i64::try_from(n).ok()? + i64::from(by);
            usize::try_from(to).ok().filter(|t| *t < most)
        };
        Some(at(k % wide.max(1), by[0], wide)? + wide * at(k / wide.max(1), by[1], long)?)
    }

    /// The square under `p`.
    fn under(&self, p: DVec3) -> Option<usize> {
        let from = (p - self.corner) / self.side;
        // The one whose middle is within half a square of it.
        let place =
            |x: f64, n: usize| (0..n).find(|i| u32::try_from(*i).is_ok_and(|i| (x - f64::from(i) - 0.5).abs() <= 0.5));
        Some(place(from.x, self.count[0])? + self.count[0] * place(from.z, self.count[1])?)
    }

    /// How the ground climbs at square `k`, m a metre along x and z.
    fn climbs(&self, k: usize) -> [f64; 2] {
        let high = |by| self.beside(k, by).and_then(|n| self.squares.get(n)).map(|s| s.high);
        let here = self.squares.get(k).map_or(0.0, |s| s.high);
        let along = |by: [i32; 2]| {
            let (on, back) = (high(by), high(by.map(|b| -b)));
            let over = [on, back].iter().flatten().count();
            let rise = on.unwrap_or(here) - back.unwrap_or(here);
            u32::try_from(over).map_or(0.0, |n| rise / (self.side * f64::from(n.max(1))))
        };
        [along([1, 0]), along([0, 1])]
    }

    /// The square at `at`.
    #[must_use]
    pub fn at(&self, at: DVec3) -> Option<&Square> {
        self.squares.get(self.under(at)?)
    }

    /// Lights what stands at `at`: whether it took.
    pub fn light(&mut self, at: DVec3) -> bool {
        let Some(square) = self.under(at).and_then(|k| self.squares.get_mut(k)) else { return false };
        let takes = square.takes();
        if takes {
            square.fire = Some(Alight::new(MetersPerSecond::new(0.0), [0.0; 16]));
        }
        takes
    }

    /// Lights every square that one of `flames` touches, and says how many took.
    pub fn lights(&mut self, flames: &[Flame]) -> usize {
        let reached: Vec<DVec3> = self
            .squares()
            .filter(|(_, s)| s.takes())
            .map(|(at, s)| at + DVec3::Y * (0.5 * s.bed.map_or(0.0, |b| b.depth.value())))
            .filter(|at| flames.iter().any(|f| f.touches(*at, 0.5 * self.side)))
            .collect();
        reached.into_iter().filter(|at| self.light(*at)).count()
    }

    /// Puts `water` on what stands within `reach` of `at`; what grows more than its moisture of extinction burns no more.
    pub fn wet(&mut self, at: DVec3, reach: Meters, water: KilogramsPerSquareMeter) {
        for k in 0..self.squares.len() {
            let off = self.flat(k) - at;
            if let Some(square) = self.squares.get_mut(k)
                && let Some(bed) = square.bed
                && det::hypot(off.x, off.z) <= reach.value()
            {
                square.moisture += water.value() / det::max(bed.all().value() * square.left, 1e-6);
            }
        }
    }

    /// Lets what stands there take up or give off water with air at `air` of relative `humidity`, as fine dead grass does, within hours.
    pub fn dry(&mut self, air: Kelvin, humidity: f64, dt: Seconds) {
        let settles = Dead::settled(air, humidity);
        let comes = 1.0 - det::exp(-dt.value() / LAG.value());
        for square in &mut self.squares {
            square.moisture += (settles - square.moisture) * comes;
        }
    }

    /// What a fire at square `k` finds the `by` way, where its flames would jump what `jumps` says.
    fn finds(&self, k: usize, by: [i32; 2], jumps: impl Fn(f64) -> bool) -> Finds {
        let far = det::hypot(f64::from(by[0]), f64::from(by[1])) * self.side;
        let at = |by: [i32; 2]| self.beside(k, by).and_then(|n| Some((n, self.squares.get(n)?)));
        // What it squeezes between on its way to the first: bare on both sides is a strip a square wide.
        let [x, z] = by;
        let between = match (x.abs(), z.abs()) {
            (1, 1) => Some([[x, 0], [0, z]]),
            (2, _) => Some([[x / 2, 0], [x / 2, z]]),
            (_, 2) => Some([[0, z / 2], [x, z / 2]]),
            _ => None,
        };
        let shut = between.is_some_and(|two| two.iter().all(|by| at(*by).is_none_or(|(_, s)| s.bare())));
        let mut wide = if shut { self.side } else { 0.0 };
        for n in 1..=LOOKS {
            if wide > 0.0 && !jumps(wide) {
                return Finds::Stopped;
            }
            match at(by.map(|b| b * n)) {
                None => return Finds::Stopped,
                Some((to, square)) if square.takes() => return Finds::Fuel(to, far * f64::from(n)),
                Some((_, square)) if square.bare() => wide += far,
                Some(_) => return Finds::Ash,
            }
        }
        Finds::Stopped
    }

    /// Burns for `dt` in `wind`, 10 m up, and gives all its heat.
    pub fn step(&mut self, wind: DVec3, dt: Seconds) -> Watts {
        let dt = dt.value();
        let (mut all, mut takes) = (0.0, Vec::new());
        for k in 0..self.squares.len() {
            let Some(&Square { bed: Some(bed), moisture, left, fire: Some(mut fire), .. }) = self.squares.get(k) else {
                continue;
            };
            let blows = [wind.x, wind.z].map(|w| w * bed.feels());
            let Some(front) = Front::new(&bed, moisture, blows, self.climbs(k)) else {
                // Too wet by now.
                if let Some(square) = self.squares.get_mut(k) {
                    square.fire = None;
                }
                continue;
            };
            // Its heat over the time its front takes to cross the square, or over what a blade burns for if that is longer.
            let pace = if fire.pace.value() > 0.0 { fire.pace } else { front.speed };
            let lasts = det::max(front.stays.value(), self.side / det::max(pace.value(), 1e-6));
            let burns = det::min(dt / lasts, left);
            let gives = front.flux.value() * front.stays.value() * self.side * self.side;
            fire.heat = Watts::new(gives * burns / dt);
            fire.line = if burns > 0.0 { front.intensity(pace) } else { 0.0 };
            fire.flames = if burns > 0.0 { front.flames(pace) } else { Meters::new(0.0) };
            all += fire.heat.value();
            if fire.open {
                fire.open = false;
                for (by, ran) in WAYS.into_iter().zip(&mut fire.ran) {
                    let long = det::hypot(f64::from(by[0]), f64::from(by[1]));
                    let speed = front.towards(by.map(|b| f64::from(b) / long));
                    match self.finds(k, by, |wide| front.jumps(Meters::new(wide), speed)) {
                        Finds::Fuel(to, far) => {
                            *ran += speed.value() * dt;
                            fire.open = true;
                            if *ran >= far {
                                takes.push((to, (*ran - far) / speed.value(), speed));
                            }
                        }
                        // It waits at a strip for the wind to turn, for as long as it burns.
                        Finds::Stopped => fire.open |= left > burns,
                        Finds::Ash => {}
                    }
                }
            }
            if let Some(square) = self.squares.get_mut(k) {
                square.left = left - burns;
                square.fire = (square.left > 0.0 || fire.open).then_some(fire);
            }
        }
        // The first to come to a square is the one that lights it.
        takes.sort_by(|a, b| b.1.total_cmp(&a.1));
        for (to, since, pace) in takes {
            let climbs = self.climbs(to);
            if let Some(square) = self.squares.get_mut(to)
                && square.takes()
                && let Some(bed) = square.bed
                && let Some(front) =
                    Front::new(&bed, square.moisture, [wind.x, wind.z].map(|w| w * bed.feels()), climbs)
            {
                let ran = WAYS.map(|by| {
                    let long = det::hypot(f64::from(by[0]), f64::from(by[1]));
                    front.towards(by.map(|b| f64::from(b) / long)).value() * since
                });
                square.fire = Some(Alight::new(pace, ran));
            }
        }
        Watts::new(all)
    }

    /// The flames that stand on it now, leaning in `wind`.
    pub fn flames(&self, wind: DVec3) -> impl Iterator<Item = Flame> + '_ {
        self.squares().filter_map(move |(at, s)| {
            let fire = s.fire.filter(|f| f.heat.value() > 0.0)?;
            Some(Flame::new(at, fire.heat, self.side, wind))
        })
    }

    /// The share of what grows here that has burnt.
    #[must_use]
    pub fn burnt(&self) -> f64 {
        let grows = || self.squares.iter().filter_map(|s| Some((s.bed?.all().value(), s.left)));
        let all: f64 = grows().map(|(load, _)| load).sum();
        grows().map(|(load, left)| load * (1.0 - left)).sum::<f64>() / det::max(all, 1e-12)
    }
}

impl Alight {
    /// A fire that came at `pace` and has run `ran` already.
    const fn new(pace: MetersPerSecond, ran: [f64; 16]) -> Self {
        Self { ran, open: true, pace, line: 0.0, heat: Watts::new(0.0), flames: Meters::new(0.0) }
    }
}

#[cfg(test)]
mod tests;
