//! A loose body in single precision: what the sweeps change, 64 bytes, and what its free motion adds a substep.

use core::sync::atomic::{AtomicU64, Ordering};

use kn_math::{DQuat, DVec3};
use wide::bytemuck::cast;

use super::eight::{Eight, LANES, near, turned};
use crate::lone::state::{BodyMass, BodyState};

/// A half of a body: four pairs of numbers. A colour never has two constraints on one body and the stages wait for one another, so
/// the atomics are plain loads and stores, there to let many threads at the bodies in safe Rust (`lone/state.rs`).
#[derive(Debug, Default)]
struct Half([AtomicU64; 4]);

impl Half {
    #[inline(always)]
    fn get(&self) -> [f32; 8] {
        cast(self.0.each_ref().map(|x| x.load(Ordering::Relaxed)))
    }

    #[inline(always)]
    fn set(&self, v: [f32; 8]) {
        let words: [u64; 4] = cast(v);
        for (x, w) in self.0.iter().zip(words) {
            x.store(w, Ordering::Relaxed);
        }
    }
}

/// A body as the sweeps have it: its velocity and spin; and how far it has moved since the step began and turned, the turn a unit
/// quaternion. Nothing in it is a place in the world.
#[repr(align(64))]
#[derive(Debug, Default)]
pub(super) struct Body {
    speed: Half,
    moved: Half,
}

/// Eight bodies' velocities and spins, or how far they have moved and turned: three numbers, one to spare or the
/// quaternion's scalar, and so again.
pub(super) type Columns = [Eight; LANES];

/// Which half of a body.
#[derive(Clone, Copy)]
pub(super) enum Which {
    Speed,
    Moved,
}

/// The bodies numbered `ids`, a number to a column. Number 0 is what never moves.
#[inline(always)]
pub(super) fn read(ids: &[u32; LANES], bodies: &[Body], which: Which) -> Columns {
    turned(ids.map(|i| {
        let body = usize::try_from(i).ok().and_then(|i| bodies.get(i));
        Eight::new(body.map_or([0.0; 8], |b| match which {
            Which::Speed => b.speed.get(),
            Which::Moved => b.moved.get(),
        }))
    }))
}

/// Writes velocities and spins back.
#[inline(always)]
pub(super) fn write(ids: &[u32; LANES], bodies: &[Body], speeds: Columns) {
    for (&i, row) in ids.iter().zip(turned(speeds)) {
        if i != 0
            && let Some(b) = usize::try_from(i).ok().and_then(|i| bodies.get(i))
        {
            b.speed.set(row.to_array());
        }
    }
}

/// A body's numbers, one after another, for its own motion: velocity, spin, displacement and turn.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Own {
    v: [f32; 3],
    w: [f32; 3],
    d: [f32; 3],
    q: [f32; 4],
}

/// What a body's free motion over the step adds in one substep: its change of velocity and of spin, an even share of what the exact
/// motion makes over the whole step (`BodyMass::integrate`: gravity, forces, and Euler's equations or the spin held), and the half of
/// the first that a substep's displacement lags its end velocity by.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Free {
    dv: [f32; 3],
    dw: [f32; 3],
    lag: [f32; 3],
    /// Whether it moves at all.
    lives: bool,
}

fn three(v: DVec3) -> [f32; 3] {
    [near(v.x), near(v.y), near(v.z)]
}

fn wide(v: [f32; 3]) -> DVec3 {
    let [x, y, z] = v.map(f64::from);
    DVec3::new(x, y, z)
}

fn sum(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    let ([a, b, c], [d, e, f]) = (a, b);
    [a + d, b + e, c + f]
}

impl Own {
    fn at_start(m: &BodyMass) -> Self {
        let s = m.start_velocity();
        Self { v: three(s.lin), w: three(s.ang), d: [0.0; 3], q: [0.0, 0.0, 0.0, 1.0] }
    }

    /// A substep's free velocities.
    fn freed(mut self, f: &Free) -> Self {
        (self.v, self.w) = (sum(self.v, f.dv), sum(self.w, f.dw));
        self
    }

    /// Its place after a substep `h` at the velocities it has: the turn by the quaternion's own equation, made a unit again.
    fn placed(mut self, f: &Free, h: f32) -> Self {
        let step = |v: [f32; 3], by: f32| v.map(|x| x * by);
        self.d = sum(sum(self.d, step(self.v, h)), f.lag);
        let ([x, y, z], [i, j, k, r]) = (step(self.w, 0.5 * h), self.q);
        let q = [
            i + (x * r + y * k - z * j),
            j + (y * r + z * i - x * k),
            k + (z * r + x * j - y * i),
            r - (x * i + y * j + z * k),
        ];
        let [i, j, k, r] = q;
        let one = 1.0 / (i * i + j * j + k * k + r * r).sqrt();
        self.q = q.map(|x| x * one);
        self
    }
}

impl Body {
    /// What never moves.
    pub(super) fn still() -> Self {
        let b = Self::default();
        b.moved.set([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        b
    }

    /// The body as the step begins, and its free motion's share for each of `n` substeps, once [`BodyMass::integrate`] has found that motion.
    pub(super) fn new(m: &BodyMass, s: &BodyState, n: f64) -> (Self, Free) {
        let b = Self::default();
        let own = Own::at_start(m);
        b.keep(&own);
        let start = m.start_velocity();
        let dv = (s.v.get() - start.lin) / n;
        let dw = (s.w.get() - start.ang) / n;
        (b, Free { dv: three(dv), dw: three(dw), lag: [0.0; 3], lives: !m.frozen() })
    }

    fn own(&self) -> Own {
        let ([a, b, c, _, x, y, z, _], [d, e, f, _, i, j, k, r]) = (self.speed.get(), self.moved.get());
        Own { v: [a, b, c], w: [x, y, z], d: [d, e, f], q: [i, j, k, r] }
    }

    fn keep(&self, o: &Own) {
        let ([a, b, c], [x, y, z]) = (o.v, o.w);
        self.speed.set([a, b, c, 0.0, x, y, z, 0.0]);
        let ([d, e, f], [i, j, k, r]) = (o.d, o.q);
        self.moved.set([d, e, f, 0.0, i, j, k, r]);
    }

    /// The substep's free velocities.
    pub(super) fn free(&self, f: &Free) {
        if f.lives {
            self.keep(&self.own().freed(f));
        }
    }

    /// The substep's end place.
    pub(super) fn place(&self, f: &Free, h: f32) {
        if f.lives {
            self.keep(&self.own().placed(f, h));
        }
    }

    /// Gives the step's end to the body's 64-bit state: the exact free motion (`m`'s), and what the contacts made of it. That is the
    /// difference between where the substeps left the body and where the same substeps leave it with no contact, so what rounding did to the free
    /// motion is not in it: a body that nothing touched ends where the exact motion takes it, to the last bit.
    pub(super) fn finish(&self, (m, s): (&BodyMass, &BodyState), f: &Free, (n, h): (usize, f64)) {
        if m.frozen() {
            return;
        }
        let (mut lone, h32) = (Own::at_start(m), near(h));
        for _ in 0..n {
            lone = lone.freed(f).placed(f, h32);
        }
        let end = self.own();
        let untouched = end == lone;
        let (dx, dth) = m.displacement(s.v.get(), s.w.get(), h);
        if untouched {
            s.dp.set(dx);
            s.dth.set(dth);
            return;
        }
        s.dp.set(dx + (wide(end.d) - wide(lone.d)));
        let q = |[x, y, z, w]: [f32; 4]| {
            DQuat::from_xyzw(f64::from(x), f64::from(y), f64::from(z), f64::from(w)).normalize()
        };
        let turn = q(end.q) * q(lone.q).inverse() * DQuat::from_scaled_axis(dth);
        s.dth.set(kn_math::rotation_vector(turn));
        s.v.set(s.v.get() + (wide(end.v) - wide(lone.v)));
        s.w.set(s.w.get() + (wide(end.w) - wide(lone.w)));
    }
}

impl Free {
    /// With the lag of a substep `h`.
    pub(super) fn over(mut self, h: f64) -> Self {
        self.lag = self.dv.map(|x| -0.5 * near(h) * x);
        self
    }

    /// The lag, for the rows (`bundle.rs`).
    pub(super) fn lag(&self) -> DVec3 {
        wide(self.lag)
    }
}
