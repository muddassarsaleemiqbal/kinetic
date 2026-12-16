//! A joint's rows: its anchor held (three point rows, two for a slider), its axes held (two angular rows for a hinge,
//! three for a slider), and one row along its free motion that is its spring and damper, its drive's damping or its
//! limit, whichever applies this tick.

use kn_math::{DQuat, DVec3, det, rotation_vector};

use super::Rows;
use crate::body::Body;
use crate::model::{Kind, Settings};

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
    /// Whether its dry-friction state has already turned (stick to slide or back) in this step's passes.
    pub turned: bool,
    /// Its row group.
    pub group: usize,
    /// The force its anchor rows put on body `b` last tick (on `a` the opposite), world, N.
    pub force: DVec3,
    /// World position of the joint anchor and total reaction `(force, moment)` put on body `b` last tick (opposite on `a`).
    pub reaction_at: DVec3,
    pub reaction_force: DVec3,
    pub reaction_moment: DVec3,
}

/// The joint's geometry this tick, world.
struct Frames {
    pa: DVec3,
    pb: DVec3,
    ra: DVec3,
    rb: DVec3,
    fa: DQuat,
    fb: DQuat,
}

impl Joint {
    /// How many rows its group has.
    pub(crate) fn rows(&self) -> usize {
        match self.kind {
            Kind::Hinge | Kind::Slider | Kind::Fixed => 6,
            Kind::Ball if self.stiffness > 0.0 || self.damping > 0.0 => 6,
            Kind::Ball => 3,
        }
    }

    /// Its child anchor position in world coordinates.
    pub(crate) fn anchor_world(&self, bodies: &[Body]) -> DVec3 {
        bodies.get(self.b).map_or(DVec3::ZERO, |b| b.x + b.q * self.ab)
    }

    /// Its anchor's levers from body `a`'s and body `b`'s centres, world.
    pub(crate) fn levers(&self, bodies: &[Body]) -> (DVec3, DVec3) {
        self.frames(bodies).map_or((DVec3::ZERO, DVec3::ZERO), |f| (f.ra, f.rb))
    }

    /// The directions of its anchor rows, world (stack-allocated: 2 for slider, 3 otherwise).
    pub(crate) fn anchor_axes(&self, bodies: &[Body]) -> ([DVec3; 3], usize) {
        let fa = bodies.get(self.a).map_or(self.fa, |a| a.q * self.fa);
        match self.kind {
            Kind::Slider => ([fa * DVec3::Y, fa * DVec3::Z, DVec3::ZERO], 2),
            _ => ([DVec3::X, DVec3::Y, DVec3::Z], 3),
        }
    }

    fn frames(&self, bodies: &[Body]) -> Option<Frames> {
        let (a, b) = (bodies.get(self.a)?, bodies.get(self.b)?);
        let pa = a.x + a.q * self.aa;
        let pb = b.x + b.q * self.ab;
        Some(Frames { pa, pb, ra: pb - a.x, rb: pb - b.x, fa: a.q * self.fa, fb: b.q * self.fb })
    }

    /// The free coordinate measured from the bodies (a hinge's angle unwrapped about the last one) and its rate.
    pub(crate) fn measure(&self, bodies: &[Body]) -> (f64, f64) {
        let Some(f) = self.frames(bodies) else { return (self.q, self.qd) };
        let axis = f.fa * DVec3::X;
        let (a, b) = (bodies.get(self.a), bodies.get(self.b));
        let (va, wa) = a.map_or((DVec3::ZERO, DVec3::ZERO), |a| (a.v, a.w));
        let (vb, wb) = b.map_or((DVec3::ZERO, DVec3::ZERO), |b| (b.v, b.w));
        match self.kind {
            Kind::Hinge => {
                let yb = f.fb * DVec3::Y;
                let angle = det::atan2(yb.dot(f.fa * DVec3::Z), yb.dot(f.fa * DVec3::Y)) + self.zero;
                let turn = core::f64::consts::TAU;
                let mut d = angle - self.q;
                d -= turn * (d / turn).round();
                (self.q + d, (wb - wa).dot(axis))
            }
            Kind::Slider => {
                let rate = axis.dot(vb + wb.cross(f.rb) - va - wa.cross(f.ra)) + (wa.cross(axis)).dot(f.pb - f.pa);
                (axis.dot(f.pb - f.pa) + self.zero, rate)
            }
            Kind::Ball | Kind::Fixed => (0.0, 0.0),
        }
    }
}

/// Fills `rows` (its group) with the joint's rows this tick; returns the free row and the generalized force along
/// its Jacobian (the drive's effort, and a held spring's force while a limit holds the row).
pub(crate) fn joint_rows(j: &Joint, bodies: &[Body], s: &Settings, rows: &mut Rows) -> Option<(usize, f64)> {
    let f = j.frames(bodies)?;
    let h = s.step;
    let tau = s.relax * h;
    let mut r = 0;
    let (point_axes, n_axes) = match j.kind {
        Kind::Slider => ([f.fa * DVec3::Y, f.fa * DVec3::Z, DVec3::ZERO], 2),
        _ => ([DVec3::X, DVec3::Y, DVec3::Z], 3),
    };
    let wa = bodies.get(j.a).map_or(DVec3::ZERO, |b| b.w);
    let wb = bodies.get(j.b).map_or(DVec3::ZERO, |b| b.w);
    let lb = bodies.get(j.b).map_or(DVec3::ZERO, |b| f.pb - b.x);
    let la = bodies.get(j.a).map_or(DVec3::ZERO, |a| f.pa - a.x);
    let swing = wb.cross(wb.cross(lb)) - wa.cross(wa.cross(la));
    for &t in point_axes.iter().take(n_axes) {
        rows.add(r, j.b, t, f.rb.cross(t));
        rows.add(r, j.a, -t, -f.ra.cross(t));
        rows.spook(r, t.dot(f.pb - f.pa), s.compliance, tau, h, bodies);
        rows.curve(r, t.dot(swing), h);
        r += 1;
    }
    match j.kind {
        Kind::Hinge => {
            let b = f.fb * DVec3::X;
            for u in [f.fa * DVec3::Y, f.fa * DVec3::Z] {
                let w = b.cross(u);
                rows.add(r, j.b, DVec3::ZERO, w);
                rows.add(r, j.a, DVec3::ZERO, -w);
                rows.spook(r, u.dot(b), s.compliance, tau, h, bodies);
                let (du, db) = (wa.cross(u), wb.cross(b));
                rows.curve(r, wa.cross(du).dot(b) + 2.0 * du.dot(db) + u.dot(wb.cross(db)), h);
                r += 1;
            }
        }
        Kind::Slider | Kind::Fixed => {
            let e = f.fa * rotation_vector(f.fa.inverse() * f.fb);
            for (k, axis) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate() {
                rows.add(r + k, j.b, DVec3::ZERO, axis);
                rows.add(r + k, j.a, DVec3::ZERO, -axis);
                rows.spook(r + k, e.dot(axis), s.compliance, tau, h, bodies);
            }
            r += 3;
        }
        Kind::Ball => {
            if rows.n > 3 {
                ball_spring(j, &f, bodies, s, rows);
            }
            return None;
        }
    }
    free_row(j, &f, bodies, s, rows, r)
}

/// A ball's spring and damper about its rest, three angular rows.
fn ball_spring(j: &Joint, f: &Frames, bodies: &[Body], s: &Settings, rows: &mut Rows) {
    let e = f.fa * rotation_vector(f.fa.inverse() * f.fb);
    for (k, axis) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate() {
        let r = 3 + k;
        rows.add(r, j.b, DVec3::ZERO, axis);
        rows.add(r, j.a, DVec3::ZERO, -axis);
        if j.stiffness > 0.0 {
            rows.spook(r, e.dot(axis), 1.0 / j.stiffness, j.damping / j.stiffness, s.step, bodies);
        } else {
            rows.damper(r, j.damping, s.step);
        }
    }
}

/// The row along a hinge's or slider's free motion.
fn free_row(j: &Joint, f: &Frames, bodies: &[Body], s: &Settings, rows: &mut Rows, r: usize) -> Option<(usize, f64)> {
    let axis = f.fa * DVec3::X;
    let (lin_b, ang_b, lin_a, ang_a) = match j.kind {
        Kind::Hinge => (DVec3::ZERO, axis, DVec3::ZERO, -axis),
        _ => (axis, f.rb.cross(axis), -axis, -f.ra.cross(axis)),
    };
    let sign = if j.limit > 0 { -1.0 } else { 1.0 };
    rows.add(r, j.b, lin_b * sign, ang_b * sign);
    rows.add(r, j.a, lin_a * sign, ang_a * sign);
    let h = s.step;
    let c = j.damping + j.drive_damping;
    let mut force = j.drive;
    // A held row (a limit, or sticking friction) sets the free motion's rate, so the joint's own spring and damper
    // are taken at the step's end as everywhere else (the free branch's rows), at that rate and the place it reaches:
    // the row's impulse is then the stop's or the friction's alone, which the active set's check reads.
    match (j.limit, j.limits) {
        (l, Some([lo, hi])) if l != 0 => {
            let g = if l < 0 { j.q - lo } else { hi - j.q };
            rows.spook(r, g, s.compliance, s.relax * h, h, bodies);
            let v = sign * rows.target(r);
            force -= j.stiffness * (j.q + h * v) + c * v;
        }
        _ if j.friction > 0.0 && j.fric == 0 => {
            // Sticking dry friction holds `q = q_hold` at the position level with zero creep.
            rows.hold(r, j.q - j.q_hold, s.compliance, s.relax * h, h);
            let v = rows.target(r);
            force -= j.stiffness * (j.q + h * v) + c * v;
        }
        _ => {
            if j.friction > 0.0 {
                force += f64::from(j.fric) * j.friction;
            }
            if j.stiffness > 0.0 {
                rows.spook(r, j.q, 1.0 / j.stiffness, c / j.stiffness, h, bodies);
            } else if c > 0.0 {
                rows.damper(r, c, h);
            } else {
                rows.off(r);
            }
        }
    }
    Some((r, force * sign))
}
