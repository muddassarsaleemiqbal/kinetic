//! What a world finds once for all who ask it the same thing between two steps: each body's touching pairs, and a ball
//! about every body. A hundred people each read the contacts on their feet, hands and trunk and look what stands before
//! their hands, every step; each such question passed over every pair or every body of the site, and took nine tenths
//! of the people's own share of the step (decisions §1368).
//!
//! Neither is any part of the world's state: each is found from it when first asked for after a step, and is read only
//! while the world is as it was then ([`World::told_at`]). Asked of a world edited since, the question passes over
//! everything, as before.

use std::sync::OnceLock;

use kn_contact::PairEntry;
use kn_math::DVec3;

use super::World;

/// The world a finding was made from: its steps, edits and moves, and how many bodies and pairs it had.
type At = (u64, u64, u64, usize, usize);

/// What was found since the last step.
#[derive(Clone, Debug, Default)]
pub(crate) struct Asked {
    pairs: OnceLock<(At, Highers)>,
    balls: OnceLock<(At, Balls)>,
}

impl Asked {
    /// Forgets it all: the world steps.
    pub(super) fn forget(&mut self) {
        (self.pairs, self.balls) = (OnceLock::new(), OnceLock::new());
    }
}

/// The places of the pairs each body is the higher one of, body after body: where each body's begin in `places`.
#[derive(Clone, Debug, Default)]
struct Highers {
    begins: Vec<usize>,
    places: Vec<usize>,
}

impl Highers {
    /// Those of `pairs` among `bodies` bodies.
    fn of(pairs: &[PairEntry], bodies: usize) -> Self {
        let mut begins = vec![0_usize; bodies + 2];
        for p in pairs {
            if let Some(n) = begins.get_mut(p.b + 2) {
                *n += 1;
            }
        }
        let mut sum = 0;
        for n in &mut begins {
            sum += *n;
            *n = sum;
        }
        // `begins[b + 1]` is where body b's next pair goes, and at the end where the body after it begins.
        let mut places = vec![0; pairs.len()];
        for (k, p) in pairs.iter().enumerate() {
            if let Some(next) = begins.get_mut(p.b + 1) {
                if let Some(slot) = places.get_mut(*next) {
                    *slot = k;
                }
                *next += 1;
            }
        }
        Self { begins, places }
    }

    fn of_body(&self, body: usize) -> &[usize] {
        let (Some(&from), Some(&to)) = (self.begins.get(body), self.begins.get(body.saturating_add(1))) else {
            return &[];
        };
        self.places.get(from..to).unwrap_or(&[])
    }
}

/// The ball about each body, whichever way it is turned, coordinate by coordinate.
#[derive(Clone, Debug, Default)]
struct Balls {
    x: Vec<f64>,
    y: Vec<f64>,
    z: Vec<f64>,
    radius: Vec<f64>,
}

/// Bodies whose balls are looked at together.
const TOGETHER: usize = 8;

impl Balls {
    fn of(world: &World) -> Self {
        let n = world.bodies.len();
        let mut balls = Self {
            x: Vec::with_capacity(n),
            y: Vec::with_capacity(n),
            z: Vec::with_capacity(n),
            radius: Vec::with_capacity(n),
        };
        for (i, body) in world.bodies.iter().enumerate() {
            let at = world.pose_of(i).position;
            balls.x.push(at.x);
            balls.y.push(at.y);
            balls.z.push(at.z);
            balls.radius.push(body.shape.local_half_extents().length());
        }
        balls
    }

    /// Calls `near` with each body, in order, whose ball grown by `radius` and a hair the straight way from `from` to
    /// `to` meets: none that [`kn_contact::probe::struck`] would find is left out, a body whose place is not a number
    /// among them.
    fn along(&self, (from, to): (DVec3, DVec3), radius: f64, mut near: impl FnMut(usize)) {
        let way = to - from;
        let over = 1.0 / way.length_squared().max(1e-300);
        let (xs, ys, zs) =
            (self.x.as_chunks::<TOGETHER>(), self.y.as_chunks::<TOGETHER>(), self.z.as_chunks::<TOGETHER>());
        let clear = |x: f64, y: f64, z: f64, r: f64| {
            let (x, y, z) = (x - from.x, y - from.y, z - from.z);
            let along = ((x * way.x + y * way.y + z * way.z) * over).clamp(0.0, 1.0);
            let (x, y, z) = (x - way.x * along, y - way.y * along, z - way.z * along);
            let reach = (r + radius) * (1.0 + 1e-9) + 1e-9;
            x * x + y * y + z * z > reach * reach
        };
        let radii = self.radius.as_chunks::<TOGETHER>();
        for (k, (((x, y), z), r)) in xs.0.iter().zip(ys.0).zip(zs.0).zip(radii.0).enumerate() {
            let mut out = [false; TOGETHER];
            for ((((out, x), y), z), r) in out.iter_mut().zip(x).zip(y).zip(z).zip(r) {
                *out = clear(*x, *y, *z, *r);
            }
            if out != [true; TOGETHER] {
                for (i, _) in out.iter().enumerate().filter(|o| !o.1) {
                    near(k * TOGETHER + i);
                }
            }
        }
        let first = xs.0.len() * TOGETHER;
        for (i, (((x, y), z), r)) in xs.1.iter().zip(ys.1).zip(zs.1).zip(radii.1).enumerate() {
            if !clear(*x, *y, *z, *r) {
                near(first + i);
            }
        }
    }
}

impl World {
    /// What tells this world from itself before a step or an edit.
    fn told_at(&self) -> At {
        (self.steps, self.edits, self.moves, self.bodies.len(), self.contacts.pairs().len())
    }

    /// Calls `each` with the place of every touching pair `body` is in, in order.
    pub(super) fn each_pair_of(&self, body: usize, mut each: impl FnMut(usize)) {
        let pairs = self.contacts.pairs();
        let (at, highers) = self.asked.pairs.get_or_init(|| (self.told_at(), Highers::of(pairs, self.bodies.len())));
        if *at != self.told_at() {
            for (k, p) in pairs.iter().enumerate() {
                if p.a == body || p.b == body {
                    each(k);
                }
            }
            return;
        }
        // The pairs it is the higher one of, their lower bodies all before it, then its own run.
        highers.of_body(body).iter().for_each(|&k| each(k));
        let first = self.contacts.lower_bound(body, 0);
        let run = pairs.get(first..).unwrap_or(&[]).iter().take_while(|p| p.a == body).count();
        (first..first + run).for_each(each);
    }

    /// Calls `near` with every body, in order, that a ball of `radius` going straight along `way` could meet, and with
    /// few others.
    pub(super) fn each_body_along(&self, way: (DVec3, DVec3), radius: f64, near: impl FnMut(usize)) {
        let (at, balls) = self.asked.balls.get_or_init(|| (self.told_at(), Balls::of(self)));
        if *at == self.told_at() {
            balls.along(way, radius, near);
        } else {
            (0..self.bodies.len()).for_each(near);
        }
    }
}

#[cfg(test)]
mod tests;
