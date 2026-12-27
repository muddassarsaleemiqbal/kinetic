//! A joint's rows: its anchor held (three point rows, two for a slider), its axes held (two angular rows for a hinge,
//! three for a slider), and one row along its free motion that is its spring and damper, its drive's damping or its
//! limit, whichever applies this tick.

use kn_math::{DQuat, DVec3, det, rotation_vector};

use super::{Rows, Spook, dot6, late, late_of};
use crate::body::Body;
use crate::model::{Kind, Settings};
use crate::motion::Motion;
use crate::step::{Fast, find};

/// A joint between two bodies (static ones included: their rows are left out of the group).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Joint {
    pub a: usize,
    pub b: usize,
    pub kind: Kind,
    pub aa: DVec3,
    pub fa: DQuat,
    pub ab: DVec3,
    pub fb: DQuat,
    pub stiffness: f64,
    pub damping: f64,
    /// Dry (Coulomb) breakaway friction along the free motion (N or N m).
    pub friction: f64,
    pub limits: Option<[f64; 2]>,
    /// What the measured angle or travel is offset by to give the free coordinate.
    pub zero: f64,
    /// The free coordinate (unwrapped angle or travel) and its rate, after the last tick.
    pub q: f64,
    pub qd: f64,
    /// The drive line set on it: effort at zero rate and its fall per unit rate.
    pub drive: f64,
    pub drive_damping: f64,
    /// The limit held this tick: `−1` the lower, `1` the upper, `0` none.
    pub limit: i8,
    /// Dry-friction state when not on a limit: `0` sticking at `q_hold`, `−1` sliding `+q` (friction pulls `−q`),
    /// `1` sliding `−q` (friction pushes `+q`).
    pub fric: i8,
    /// Free-coordinate anchor held while sticking in dry friction (no creep).
    pub q_hold: f64,
    /// Whether its dry friction has already gone from sticking to sliding in this step's passes: it stays so to its end.
    pub turned: bool,
    /// Its row group.
    pub group: usize,
    /// Whether that has a row for its free motion ([`Joint::rows`]); once something has asked for one it keeps it.
    pub freed: bool,
    /// What share each of its bodies is of all that hangs together on that side of it (`layout.rs`).
    pub carries: [f64; 2],
    /// The force its anchor rows put on body `b` last tick (on `a` the opposite), world, N.
    pub force: DVec3,
    /// World position of the joint anchor and total reaction `(force, moment)` put on body `b` last tick (opposite on `a`).
    pub reaction_at: DVec3,
    pub reaction_force: DVec3,
    pub reaction_moment: DVec3,
}

/// The joint's geometry this tick, world: its anchor on each body, the levers of body `b`'s anchor from each body's
/// centre, and its frame on each body.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Frames {
    pa: DVec3,
    pb: DVec3,
    pub ra: DVec3,
    pub rb: DVec3,
    fa: DQuat,
    fb: DQuat,
    /// The poses it was made from: the geometry a step ends with is the next one's start, unless a body was moved
    /// between them.
    of: [(DVec3, DQuat); 2],
}

impl Frames {
    /// How far the one frame is turned from the other, a rotation vector, world.
    fn misfit(&self) -> DVec3 {
        self.fa * rotation_vector(self.fa.inverse() * self.fb)
    }

    /// The axis of its free motion, world: a hinge's or a slider's.
    pub(crate) fn axis(&self) -> DVec3 {
        self.fa * DVec3::X
    }

    /// The directions of the joint's anchor rows, world (two for a slider, three otherwise).
    pub(crate) fn anchor_axes(&self, kind: Kind) -> ([DVec3; 3], usize) {
        match kind {
            Kind::Slider => ([self.fa * DVec3::Y, self.fa * DVec3::Z, DVec3::ZERO], 2),
            _ => ([DVec3::X, DVec3::Y, DVec3::Z], 3),
        }
    }
}

impl Joint {
    /// How many rows its group has: a hinge or a slider that nothing holds, slows or drives along its free motion has none for that. It
    /// would be a row that is off, and the elimination would go through it all the same.
    pub(crate) fn rows(&self) -> usize {
        match self.kind {
            Kind::Hinge | Kind::Slider if !self.freed => 5,
            Kind::Hinge | Kind::Slider | Kind::Fixed => 6,
            Kind::Ball if self.stiffness > 0.0 || self.damping > 0.0 => 6,
            Kind::Ball => 3,
        }
    }

    /// Whether something holds, slows or drives it along its free motion.
    pub(crate) fn led(&self) -> bool {
        self.limits.is_some()
            || [self.stiffness, self.damping, self.friction, self.drive, self.drive_damping].iter().any(|&x| x != 0.0)
    }

    /// Its child anchor position in world coordinates.
    pub(crate) fn anchor_world(&self, bodies: &[Body]) -> DVec3 {
        bodies.get(self.b).map_or(DVec3::ZERO, |b| b.x + b.q * self.ab)
    }

    /// Its geometry at the bodies' poses; `None` if it names a body there is not.
    pub(crate) fn frames(&self, bodies: &[Body]) -> Option<Frames> {
        let (a, b) = (bodies.get(self.a)?, bodies.get(self.b)?);
        let pa = a.x + a.q * self.aa;
        let pb = b.x + b.q * self.ab;
        let of = [(a.x, a.q), (b.x, b.q)];
        Some(Frames { pa, pb, ra: pb - a.x, rb: pb - b.x, fa: a.q * self.fa, fb: b.q * self.fb, of })
    }

    /// Whether `f` is its geometry at the bodies' present poses.
    pub(crate) fn still_at(&self, f: &Frames, bodies: &[Body]) -> bool {
        let at = |i: usize, (x, q): (DVec3, DQuat)| bodies.get(i).is_some_and(|b| b.x == x && b.q == q);
        at(self.a, f.of[0]) && at(self.b, f.of[1])
    }

    /// The free coordinate measured from the bodies (a hinge's angle unwrapped about the last one) and its rate.
    pub(crate) fn measure(&self, bodies: &[Body]) -> (f64, f64) {
        self.frames(bodies).map_or((self.q, self.qd), |f| self.measure_in(&f, bodies, 0.0))
    }

    /// [`Joint::measure`] after a step of `h`, its geometry `f` known: a hinge's angle is the one nearest to where its rate
    /// takes it, since a shaft may turn more than half a turn in a step (1,800 rpm at 60 Hz).
    pub(crate) fn measure_in(&self, f: &Frames, bodies: &[Body], h: f64) -> (f64, f64) {
        let axis = f.fa * DVec3::X;
        let (a, b) = (bodies.get(self.a), bodies.get(self.b));
        let (va, wa) = a.map_or((DVec3::ZERO, DVec3::ZERO), |a| (a.v, a.w));
        let (vb, wb) = b.map_or((DVec3::ZERO, DVec3::ZERO), |b| (b.v, b.w));
        match self.kind {
            Kind::Hinge => {
                let yb = f.fb * DVec3::Y;
                let angle = det::atan2(yb.dot(f.fa * DVec3::Z), yb.dot(f.fa * DVec3::Y)) + self.zero;
                let turn = core::f64::consts::TAU;
                let rate = (wb - wa).dot(axis);
                let mut d = angle - self.q;
                d -= turn * ((d - rate * h) / turn).round();
                (self.q + d, rate)
            }
            Kind::Slider => {
                let rate = axis.dot(vb + wb.cross(f.rb) - va - wa.cross(f.ra)) + (wa.cross(axis)).dot(f.pb - f.pa);
                (axis.dot(f.pb - f.pa) + self.zero, rate)
            }
            Kind::Ball | Kind::Fixed => (0.0, 0.0),
        }
    }
}

/// A joint's rows being written: each row's two Jacobian blocks at once.
struct Pen<'a> {
    rows: &'a mut Rows,
    /// The slots of its bodies `a` and `b`, if they move.
    slots: [Option<usize>; 2],
    /// Its bodies' velocities.
    vel: [(DVec3, DVec3); 2],
}

impl Pen<'_> {
    /// Writes row `r`: `lin, ang_b` on body `b` and `−lin, −ang_a` on body `a`; returns its rate `G v` at the bodies'
    /// velocities. Each number is a sum from zero, as [`Rows::add`] makes it (a plain write would keep a `−0`).
    fn row(&mut self, r: usize, lin: DVec3, ang_a: DVec3, ang_b: DVec3) -> f64 {
        let Self { rows, slots, vel } = self;
        let mut rates = [None; 2];
        for ((lin, ang), ((slot, &(v, w)), rate)) in
            [(-lin, -ang_a), (lin, ang_b)].into_iter().zip(slots.iter().zip(vel.iter()).zip(&mut rates))
        {
            let Some((at, j)) = slot.and_then(|s| rows.jac.get_mut(s)?.get_mut(r).map(|j| (s, j))) else { continue };
            *j = [lin.x, lin.y, lin.z, ang.x, ang.y, ang.z].map(|x| 0.0 + x);
            *rate = Some((at, dot6(j, v, w)));
        }
        // Summed in the order of the group's bodies, from zero, as `Rows::rate` sums them.
        match rates {
            [Some((a, x)), Some((b, y))] if b < a => 0.0 + y + x,
            [x, y] => x.map_or(0.0, |(_, x)| 0.0 + x) + y.map_or(0.0, |(_, y)| y),
        }
    }
}

/// How much further the bodies' turns carry each held row of joint `j` over a step than the speeds they have, a second: what the row's aim
/// leaves room for. They turn at `w`, and `bend` tells how far a point each carries is from going straight.
pub(crate) fn bends(
    j: &Joint,
    f: &Frames,
    (xa, xb): (DVec3, DVec3),
    wa: DVec3,
    bend: [&dyn Fn(DVec3) -> DVec3; 2],
) -> [f64; 6] {
    let mut out = [0.0; 6];
    let swing = bend[1](f.pb - xb) - bend[0](f.pa - xa);
    let (axes, n) = f.anchor_axes(j.kind);
    let mut held = out.iter_mut();
    held.by_ref().zip(axes.iter().take(n)).for_each(|(o, t)| *o = t.dot(swing));
    match j.kind {
        Kind::Hinge => {
            let (a, b) = (f.fa * DVec3::X, f.fb * DVec3::X);
            // The two axes along two directions that stand still, so that neither body's spin about them comes into it. Both bodies'
            // rows are taken about `b`, as the turns they get are then equal and opposite; what that leaves out is put back.
            let left_out = wa.cross(b - a) + bend[1](b) - bend[0](a);
            held.zip([f.fa * DVec3::Y, f.fa * DVec3::Z]).for_each(|(o, u)| *o = u.dot(left_out));
        }
        Kind::Slider | Kind::Fixed => {
            // The misfit goes round with the two.
            let e = f.misfit();
            let round = wa.cross(e) + bend[0](e);
            held.zip([DVec3::X, DVec3::Y, DVec3::Z]).for_each(|(o, axis)| *o = round.dot(axis));
        }
        Kind::Ball => {}
    }
    out
}

/// Fills `rows` (its group) with the joint's rows this tick, its geometry `f` and the bodies that turn fast in `fast`; returns the free row and the
/// generalized force along its Jacobian (the drive's effort, and a held spring's force while a limit holds the row).
pub(crate) fn joint_rows(
    j: &Joint,
    (f, fast): (&Frames, &[Fast]),
    bodies: &[Body],
    s: &Settings,
    rows: &mut Rows,
) -> Option<(usize, f64)> {
    let h = s.step;
    let hold = Spook::new(s.compliance, s.eases(), h);
    let at = |i: usize| bodies.get(i).map_or((DVec3::ZERO, DVec3::ZERO, DVec3::ZERO), |b| (b.x, b.v, b.w));
    let ((xa, va, wa), (xb, vb, wb)) = (at(j.a), at(j.b));
    let slots = [rows.slot(j.a), rows.slot(j.b)];
    let mut pen = Pen { rows, slots, vel: [(va, wa), (vb, wb)] };
    let (fast_a, fast_b) = (find(fast, j.a), find(fast, j.b));
    let bend_a = |x: DVec3| fast_a.map_or_else(|| Motion::slow(wa, x, h), |f| f.goes.of(x));
    let bend_b = |x: DVec3| fast_b.map_or_else(|| Motion::slow(wb, x, h), |f| f.goes.of(x));
    let mut bent = bends(j, f, (xa, xb), wa, [&bend_a, &bend_b]).into_iter();
    let mut left = || bent.next().unwrap_or(0.0);
    let (point_axes, n_axes) = f.anchor_axes(j.kind);
    let gap = f.pb - f.pa;
    let mut r = 0;
    for &t in point_axes.iter().take(n_axes) {
        // None of the rate it has is kept: a held row has none but what the step it was found over left in it, and on a part that has turned
        // since, that is a push.
        pen.row(r, t, f.ra.cross(t), f.rb.cross(t));
        pen.rows.set(r, hold.sigma, hold.still(t.dot(gap)) - left());
        r += 1;
    }
    match j.kind {
        Kind::Hinge => {
            let b = f.fb * DVec3::X;
            for u in [f.fa * DVec3::Y, f.fa * DVec3::Z] {
                let w = b.cross(u);
                pen.row(r, DVec3::ZERO, w, w);
                pen.rows.set(r, hold.sigma, hold.still(u.dot(b)) - left());
                r += 1;
            }
        }
        Kind::Slider | Kind::Fixed => {
            let e = f.misfit();
            for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
                pen.row(r, DVec3::ZERO, axis, axis);
                pen.rows.set(r, hold.sigma, hold.still(e.dot(axis)) - left());
                r += 1;
            }
        }
        Kind::Ball => {
            if pen.rows.n > 3 {
                ball_spring(j, f, (s, bodies), &mut pen);
            }
            return None;
        }
    }
    if pen.rows.n > r { free_row(j, f, (s, bodies), &hold, &mut pen, r) } else { None }
}

/// The spring's row of a joint along or about `axis` with a damping of `c` and a drive that falls by `fall`, stable at any stiffness.
///
/// With no damping it is the trapezoidal rule, which neither damps nor feeds a straight spring, however stiff, and only
/// turns the sign of one far past the step (`ω h ≫ 1`) from step to step. On a part that turns that is no longer so: a 0.25 g pin on
/// a ball of 4e8 N m a radian gained energy without end. Such a spring is given the damping of a held row, by how far past
/// the step it is, `w² / (1 + w²)`, `w = (ω h / 2)²`: none that shows on one the step follows. Each end is as heavy as all that hangs
/// together on its side: by a strut's few kilograms alone a car taken at 60 Hz pitched a quarter less than at 240.
fn sprung(j: &Joint, axis: DVec3, (c, fall): (f64, f64), (s, bodies): (&Settings, &[Body])) -> Spook {
    let (h, moves) = (s.step, moves(j, axis, bodies));
    let w = 0.25 * h * h * j.stiffness * moves;
    let held = s.relax * h * w * w / (1.0 + w * w);
    Spook::damped(1.0 / j.stiffness, held, ((c + fall) / j.stiffness, late_of((c, fall), moves, h)), h)
}

/// How far a unit impulse along or about `axis` between the joint's bodies moves them, each as heavy as all that hangs together on
/// its side.
fn moves(j: &Joint, axis: DVec3, bodies: &[Body]) -> f64 {
    let moves = |i: usize, share: f64| {
        bodies.get(i).filter(|b| !b.fixed).map_or(0.0, |b| {
            share
                * match j.kind {
                    Kind::Slider => 1.0 / b.total_mass(),
                    _ => axis.dot(b.world_inv_inertia().mul_vec(axis)),
                }
        })
    };
    moves(j.a, j.carries[0]) + moves(j.b, j.carries[1])
}

/// A ball's spring and damper about its rest, three angular rows.
fn ball_spring(j: &Joint, f: &Frames, (s, bodies): (&Settings, &[Body]), pen: &mut Pen<'_>) {
    let e = f.misfit();
    for (k, axis) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate() {
        let r = 3 + k;
        let gv = pen.row(r, DVec3::ZERO, axis, axis);
        if j.stiffness > 0.0 {
            let spring = sprung(j, axis, (j.damping, 0.0), (s, bodies));
            pen.rows.set(r, spring.sigma, spring.target(e.dot(axis), gv));
        } else {
            let late = late(s.step * j.damping * moves(j, axis, bodies));
            pen.rows.damper(r, (j.damping, late), s.step, gv);
        }
    }
}

/// The row along a hinge's or slider's free motion.
fn free_row(
    j: &Joint,
    f: &Frames,
    (s, bodies): (&Settings, &[Body]),
    hold: &Spook,
    pen: &mut Pen<'_>,
    r: usize,
) -> Option<(usize, f64)> {
    let axis = f.fa * DVec3::X;
    let sign = if j.limit > 0 { -1.0 } else { 1.0 };
    let gv = match j.kind {
        Kind::Hinge => pen.row(r, DVec3::ZERO, axis * sign, axis * sign),
        _ => pen.row(r, axis * sign, f.ra.cross(axis) * sign, f.rb.cross(axis) * sign),
    };
    let h = s.step;
    let damps = (j.damping, j.drive_damping);
    let c = j.damping + j.drive_damping;
    let mut force = j.drive;
    // A held row (a limit, or sticking friction) sets the free motion's rate, so the joint's own spring and damper
    // are taken at the step's end as everywhere else (the free branch's rows), at that rate and the place it reaches:
    // the row's impulse is then the stop's or the friction's alone, which the active set's check reads.
    match (j.limit, j.limits) {
        (l, Some([lo, hi])) if l != 0 => {
            let g = if l < 0 { j.q - lo } else { hi - j.q };
            // Short of the stop it may come up to it in the step and no more; at it, what it came with is stopped whole.
            let target = if g > 0.0 { -g / h } else { hold.still(g) };
            pen.rows.set(r, hold.sigma, target);
            let v = sign * target;
            force -= j.stiffness * (j.q + h * v) + c * v;
        }
        _ if j.friction > 0.0 && j.fric == 0 => {
            // Sticking dry friction holds `q = q_hold` at the position level with zero creep.
            let v = hold.still(j.q - j.q_hold);
            pen.rows.set(r, hold.sigma, v);
            force -= j.stiffness * (j.q + h * v) + c * v;
        }
        _ => {
            if j.friction > 0.0 {
                force += f64::from(j.fric) * j.friction;
            }
            if j.stiffness > 0.0 {
                let spring = sprung(j, axis, damps, (s, bodies));
                pen.rows.set(r, spring.sigma, spring.target(j.q, gv));
            } else if c > 0.0 {
                pen.rows.damper(r, (c, late_of(damps, moves(j, axis, bodies), h)), h, gv);
            } else {
                pen.rows.off(r);
            }
        }
    }
    Some((r, force * sign))
}
