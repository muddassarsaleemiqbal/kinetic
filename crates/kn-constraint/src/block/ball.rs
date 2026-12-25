//! A ball joint's dry friction: one torque of so much, against its turn, on three rows. Bounded each for itself, the three held
//! up to 1.73 times what the joint has, by how the turn lay to the axes; turned the axis of a ball that ran down; and held a
//! ball that spun about one axis against any push about another, where a real one's friction is all spent on its spin and
//! lets it go (decision 1571).
//!
//! The three are solved bounded each for itself first. Where that asks for no more than the joint has, all together, it sticks. Else it
//! slides, with all it has against its slip `w`: the least of the block's convex energy on the sphere `|x| <= T`. It is turned there
//! beside the block's friction ellipses (`series.rs`, `returned`), by steps that learn from one another what the slip answers
//! ([`Slide`]), and with all the block's other rows at once where a few such turns do not end (`slides.rs`; decision 1605).

use kn_math::{DMat3, DVec3};

use super::Terms;
use crate::rows::{Kind, Owner, Row, Slid};

/// The most of Newton's steps to the least on a sphere.
const NEWTON: usize = 24;
/// How far past its sphere a friction may stand and be taken as on it.
const ROUND: f64 = 1e-12;
/// The least share of what a slide was thought to answer a step with that it is learnt to answer it with. Rows that let go or take hold on
/// the way can turn the answer round, and a ball that the rest of its block holds answers next to nothing.
const CURVES: f64 = 1e-4;
/// A friction within this share of all the joint has is all of it.
const ON: f64 = 1e-9;
/// A slide's answer before a step was learnt from, as a share of its rows' own: it turns nearly straight against its slip.
const FIRST: f64 = 1e-2;
/// The change of a ball's friction, as a share of all it has, at which it stands still.
const SETTLED: f64 = 1e-6;

/// A ball joint's friction in a block: its three rows' places, and the most impulse they may have together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Ball {
    rows: [usize; 3],
    most: f64,
    /// It gives half of what it has while biased, having slid over the last substep (`Slid`).
    half: bool,
}

/// The balls whose friction is in a block. `most` says what a joint's friction may give over the substep.
pub(super) fn balls(
    rows: &[Row],
    block_rows: &[usize],
    relaxing: bool,
    most: impl Fn(usize) -> Option<f64>,
) -> Vec<Ball> {
    let mut out = Vec::new();
    for (k, &r) in block_rows.iter().enumerate() {
        let Some(Row { owner: Owner::JointFriction { joint, dof: 2 }, .. }) = rows.get(r) else { continue };
        let place = |dof: usize| {
            let its = |&r: &usize| rows.get(r).is_some_and(|o| o.owner == Owner::JointFriction { joint: *joint, dof });
            block_rows.iter().position(its)
        };
        let slides = |r: usize| {
            let row = block_rows.get(r).and_then(|&r| rows.get(r));
            matches!(row, Some(Row { kind: Kind::Bounded { slid: Slid::Now, .. }, .. }))
        };
        if let (Some(i), Some(j), Some(most)) = (place(0), place(1), most(*joint)) {
            let half = !relaxing && [i, j, k].into_iter().any(slides);
            out.push(Ball { rows: [i, j, k], most: if half { 0.5 * most } else { most }, half });
        }
    }
    out
}

/// The balls of a block as it is solved: what each pushes with where it slides.
#[derive(Default)]
pub(crate) struct Balls {
    each: Vec<Held>,
    /// The rates that the block's impulses leave can be told.
    told: bool,
}

struct Held {
    ball: Ball,
    slide: Slide,
    /// All it has, against its slip; `None` while it sticks.
    force: Option<[f64; 3]>,
}

fn of(v: &[f64], b: &Ball) -> [f64; 3] {
    b.rows.map(|k| v.get(k).copied().unwrap_or(0.0))
}

impl Balls {
    /// The `balls` of a block whose rows' own diagonals are `diag`: one that slid as the block was `previous`ly solved starts from there.
    pub(super) fn new(balls: Vec<Ball>, (previous, diag): (&[f64], &[f64]), told: bool) -> Self {
        let held = |ball: Ball| {
            let f = of(previous, &ball);
            let far = length(f);
            // Half of it may be all that a slide had then (`Ball::half`).
            let slid = told && far > 0.5 * ball.most * (1.0 - ON);
            let alone = of(diag, &ball).into_iter().fold(0.0, kn_math::det::max);
            Held { ball, slide: Slide::new(alone), force: slid.then(|| f.map(|v| v * (ball.most / far))) }
        };
        Self { each: balls.into_iter().map(held).collect(), told }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.each.is_empty()
    }

    /// Whether the block's row at `k` is one of a ball's.
    pub(super) fn has(&self, k: usize) -> bool {
        self.each.iter().any(|h| h.ball.rows.contains(&k))
    }

    /// Each one's rows, and the most impulse they may have together.
    pub(crate) fn spheres(&self) -> Vec<([usize; 3], f64)> {
        self.each.iter().map(|h| (h.ball.rows, h.ball.most)).collect()
    }

    /// Bounds their rows in `terms`: at what one pushes with where it slides, each row for itself where it sticks.
    pub(crate) fn hold(&self, terms: &mut [Terms]) {
        for Held { ball, force, .. } in &self.each {
            let (lo, hi) = force.map_or(([-ball.most; 3], [ball.most; 3]), |f| (f, f));
            for ((&k, lo), hi) in ball.rows.iter().zip(lo).zip(hi) {
                if let Some(t) = terms.get_mut(k) {
                    (t.lo, t.hi) = (lo, hi);
                }
            }
        }
    }

    /// Turns each against its slip, for the block's impulses `x` that leave the rates `w`. Whether they stood as they should.
    pub(crate) fn turn(&mut self, x: &[f64], w: &[f64]) -> bool {
        let mut rest = true;
        for Held { ball, slide, force } in &mut self.each {
            let Some(now) = *force else {
                *force = returned(of(x, ball), ball.most);
                slide.before = Some((DVec3::from_array(of(x, ball)), DVec3::from_array(of(w, ball))));
                rest &= force.is_none();
                continue;
            };
            if !self.told || ball.most <= 0.0 {
                continue;
            }
            let Some(next) = slide.step(now, of(w, ball), ball.most) else { continue };
            if !slide.stuck && length(next) < ball.most * (1.0 - ON) {
                // It would stick. Should that ask for more than it has after all, it slides for good.
                (slide.stuck, *force, rest) = (true, None, false);
                continue;
            }
            let far = length((DVec3::from_array(next) - DVec3::from_array(now)).to_array()) / ball.most;
            if far > SETTLED {
                (*force, rest) = (Some(next), false);
            }
        }
        rest
    }

    /// Gives each ball's rows the bounds that its answer `x` leaves them: at them where it slides, and where it sticks, as far as
    /// the others leave each room.
    pub(super) fn keep(&self, rows: &mut [Row], block_rows: &[usize], x: &[f64]) {
        for b in self.each.iter().map(|h| h.ball) {
            let push = of(x, &b);
            let slides = length(push) >= b.most * (1.0 - ON);
            for (&k, push) in b.rows.iter().zip(push) {
                let others = length(b.rows.map(|o| if o == k { 0.0 } else { x.get(o).copied().unwrap_or(0.0) }));
                let room = || kn_math::det::sqrt(kn_math::det::max(b.most * b.most - others * others, 0.0));
                let to = if slides { push.abs() } else { room() };
                if let Some(Kind::Bounded { max, .. }) =
                    block_rows.get(k).and_then(|&r| rows.get_mut(r)).map(|r| &mut r.kind)
                {
                    *max = if b.half { 2.0 * to } else { to };
                }
            }
        }
    }
}

/// What a sliding ball's slip answers its friction with, the rest of its block following: learnt from the steps taken, by Broyden, Fletcher,
/// Goldfarb and Shanno's update, damped as Powell has it (Nocedal and Wright, *Numerical Optimization*, 2nd ed., 2006, §6.1 and §18.3).
/// Stepped by its rows' own diagonal alone, a wheel loader's bucket link closed 0.3 to 0.6 of what was left in each solve of its block: 24 to
/// 57 solves an answer.
struct Slide {
    /// Slip by friction, symmetric and positive definite.
    s: DMat3,
    /// The rows' own answer: with the rest of the block following, none is stiffer.
    alone: f64,
    /// The friction and the slip a step ago.
    before: Option<(DVec3, DVec3)>,
    /// A step was learnt from.
    learnt: bool,
    /// It was let stick after it slid.
    stuck: bool,
}

impl Slide {
    fn new(alone: f64) -> Self {
        let s = DMat3::from_diagonal(DVec3::splat(FIRST * alone));
        Self { s, alone, before: None, learnt: false, stuck: false }
    }

    /// The least of the energy on the sphere of radius `most` as it is known, from the friction `now` that leaves the slip `slip`; `None`
    /// where nothing of the ball can move.
    fn step(&mut self, now: [f64; 3], slip: [f64; 3], most: f64) -> Option<[f64; 3]> {
        let (now, slip) = (DVec3::from_array(now), DVec3::from_array(slip));
        if let Some((f, w)) = self.before.replace((now, slip)) {
            self.learn(now - f, slip - w);
        }
        least_within(self.s, self.s * now - slip, most).map(|f| f.to_array())
    }

    /// The slip changed by `dw` as the friction did by `df`.
    fn learn(&mut self, df: DVec3, dw: DVec3) {
        let far = df.dot(df);
        if far <= 0.0 {
            return;
        }
        let bends = df.dot(dw);
        if !self.learnt {
            // Every way answers as the first one tried, until it is tried.
            let as_this = kn_math::det::max(kn_math::det::min(bends / far, self.alone), CURVES * self.alone);
            self.s = DMat3::from_diagonal(DVec3::splat(as_this));
            self.learnt = true;
        }
        let sdf = self.s * df;
        let was = df.dot(sdf);
        if was <= 0.0 {
            return;
        }
        let least = CURVES * was;
        // As much of the old answer mixed in as leaves the least.
        let share = if bends < least { (was - least) / (was - bends) } else { 1.0 };
        let (dw, bends) = (dw * share + sdf * (1.0 - share), kn_math::det::max(bends, least));
        self.s += outer(dw) * (1.0 / bends) - outer(sdf) * (1.0 / was);
    }
}

/// The least of `½ f · S f − b · f` with `|f| <= most`: `(S + μ) f = b` with the least `μ >= 0` that keeps it within, by Newton's method on
/// `1 / |f|`, which comes up to it from below (Moré and Sorensen, "Computing a trust region step", *SIAM J. Sci. Stat. Comput.* 4 (3), 1983).
/// `None` where `S` is not positive definite.
fn least_within(s: DMat3, b: DVec3, most: f64) -> Option<DVec3> {
    let mut mu = 0.0;
    let mut f = DVec3::ZERO;
    for _ in 0..NEWTON {
        let m = s + DMat3::from_diagonal(DVec3::splat(mu));
        let det = m.determinant();
        if !(det > 0.0 && det.is_finite()) {
            return None;
        }
        let inverse = m.inverse();
        f = inverse * b;
        let far = length(f.to_array());
        if far <= most * (1.0 + ROUND) {
            break;
        }
        mu += far * far / f.dot(inverse * f) * (far - most) / most;
    }
    Some(returned(f.to_array(), most).map_or(f, DVec3::from_array))
}

fn outer(v: DVec3) -> DMat3 {
    DMat3::from_cols(v * v.x, v * v.y, v * v.z)
}

/// `f` drawn in onto the sphere of radius `most`, if it is outside it.
fn returned(f: [f64; 3], most: f64) -> Option<[f64; 3]> {
    let far = length(f);
    (far > most).then(|| f.map(|v| v * (most / far)))
}

pub(super) fn length([a, b, c]: [f64; 3]) -> f64 {
    kn_math::det::sqrt(a * a + b * b + c * c)
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;

    use kn_math::{DMat3, DQuat, DVec3};

    use super::{Ball, Balls};
    use crate::block::Terms;

    /// A ball between parts whose inertias about its three axes are 1, 60 and 4,000, however it is turned: its friction comes to stand against its slip, all
    /// it has, in a dozen solves of the block.
    #[test]
    fn a_ball_between_unlike_parts_settles_in_a_few_solves() {
        for turn in 0..8_i32 {
            let axes = DMat3::from_quat(DQuat::from_rotation_x(0.7 * f64::from(turn)) * DQuat::from_rotation_z(0.4));
            let m = axes * DMat3::from_diagonal(DVec3::new(1.0, 60.0, 4000.0)) * axes.transpose();
            let base = DVec3::new(3.0, -40.0, 500.0);
            let balls = vec![Ball { rows: [0, 1, 2], most: 0.05, half: false }];
            let solves = Cell::new(0);
            let held = |balls: &Balls| {
                solves.set(solves.get() + 1);
                let mut terms = [Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 }; 3];
                balls.hold(&mut terms);
                if terms[0].lo == terms[0].hi { DVec3::from_array(terms.map(|t| t.lo)) } else { m.inverse() * -base }
            };
            let diag = [m.x_axis.x, m.y_axis.y, m.z_axis.z];
            let mut balls = Balls::new(balls, (&[0.0; 3], &diag), true);
            let mut x = held(&balls);
            while solves.get() <= 10 && !balls.turn(&x.to_array(), &(base + m * x).to_array()) {
                x = held(&balls);
            }
            let w = base + m * x;
            assert!(
                (x.length() - 0.05).abs() < 1e-10 && x.normalize().dot(w.normalize()) < -1.0 + 1e-9,
                "{x} against {w}"
            );
            assert!(solves.get() <= 10, "{} solves", solves.get());
        }
    }
}
