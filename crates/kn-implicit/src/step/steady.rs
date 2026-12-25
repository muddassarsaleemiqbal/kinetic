//! What keeps a light part steady under a heavy load.
//!
//! A joint's force `F` at the lever `r` turns with its body, and the joint's rows, laid at the step's start, do not know it: a force of
//! `F` on a link of inertia `I` swings it like a spring of `F r`, and past `h² F r = 4 I` a step taken so throws it further each time.
//! That spring is the geometric stiffness (Andrews, Teichmann and Kry, "Geometric stiffness for real-time constrained multibody
//! dynamics", 2017), and a bound on it, `h² |F| |r|`, stands with the body's inertia here, and a taut span's `h² T / L` with its mass.
//! Only the part of a body's total beyond its own is added: below that the step is steady by itself and more would only slow it.
//!
//! - **By which force.** The last step's is known, and mostly near enough. A sling's leg that goes slack and snaps tight is pulled a
//!   hundred times harder from one step to the next, and links steadied for 200 N met 20 kN: a block of 4.6 t on four chain legs, set
//!   swinging at 1 m/s, threw them off. So where the force that comes out asks for [`TIGHTER`] times what was put there, the step is
//!   solved again with that force ([`Solver::solve_tight`]).
//! - **From which speed.** What is added must neither brake a body that turns steadily nor feed one that shakes. The system carries it on
//!   at a speed of its own ([`slower`]): the last two steps' mean less half of what they differ by. A steady turn goes on, what swings
//!   from step to step is stopped, and as the force comes and goes nothing is given back that was not there.

use kn_math::DVec3;

use crate::body::Body;
use crate::rope::Rope;
use crate::rows::{Frames, Joint};
use crate::solver::Solver;

/// How many times what a body was steadied for the loads that come out may ask before the step is solved again.
const TIGHTER: f64 = 1.2;
/// How often it is solved again.
const AGAIN: usize = 4;

/// What the joints' forces, `force(k, j)` in N, and the taut spans' pulls ask of each body over `h` in `k`: as mass, kg, and as
/// inertia, kg m².
fn asked(
    bodies: &[Body],
    (joints, frames): (&[Joint], &[Frames]),
    ropes: &[Rope],
    force: impl Fn(usize, &Joint) -> f64,
    h: f64,
    k: &mut Vec<(f64, f64)>,
) {
    k.clear();
    k.resize(bodies.len(), (0.0, 0.0));
    let mut add = |i: usize, lin: f64, ang: f64| {
        if let Some(e) = k.get_mut(i) {
            e.0 += lin;
            e.1 += ang;
        }
    };
    for (n, (j, at)) in joints.iter().zip(frames).enumerate() {
        let f = force(n, j);
        if f > 0.0 {
            add(j.a, 0.0, h * h * f * at.ra.length());
            add(j.b, 0.0, h * h * f * at.rb.length());
        }
    }
    for rope in ropes {
        for (i, s) in rope.spans.iter().enumerate() {
            let t = -s.impulse / h;
            let len = (s.b - s.a).length();
            if !s.taut || t <= 0.0 || len <= 0.0 {
                continue;
            }
            for (node, end) in [(i, s.a), (i + 1, s.b)] {
                let Some(n) = rope.nodes.get(node) else { continue };
                let Some(b) = bodies.get(n.body) else { continue };
                add(n.body, h * h * t / len, h * h * t * (end - b.x).length());
            }
        }
    }
}

/// What body `b` has of its own: its mass and its least inertia.
fn own(b: &Body) -> (f64, f64) {
    (b.mass, b.inertia.x_axis.x.min(b.inertia.y_axis.y).min(b.inertia.z_axis.z))
}

/// Adds to the bodies' blocks what the last step's loads ask beyond what each has of its own; leaves it in `k`.
pub(super) fn stiffen(
    bodies: &[Body],
    (joints, frames): (&[Joint], &[Frames]),
    ropes: &[Rope],
    group_of: &[Option<usize>],
    (pattern, factor): (&crate::kkt::Pattern, &mut crate::kkt::Factor),
    k: &mut Vec<(f64, f64)>,
    h: f64,
) {
    asked(bodies, (joints, frames), ropes, |_, j| j.force.length(), h, k);
    for ((b, g), more) in bodies.iter().zip(group_of).zip(k) {
        let Some(g) = *g else { continue };
        let (mass, least) = own(b);
        let (lin, ang) = ((more.0 - mass).max(0.0), (more.1 - least).max(0.0));
        *more = (lin, ang);
        let Some(blk) = pattern.diag.get(g).and_then(|&at| factor.a.get_mut(at)) else { continue };
        for (d, by) in [lin, lin, lin, ang, ang, ang].into_iter().enumerate() {
            if let Some(e) = blk.get_mut(d * 7) {
                *e += by;
            }
        }
    }
}

/// The speed what is added to a body goes on at, `now` and `before` its speeds as the last two steps ended: their mean less half of what
/// they differ by, and nothing where that is more. Along a line it is the slower of the two, and none where they point apart.
///
/// With nothing there it was a brake: a bar swung about its end by 5 N m went no faster than 49 rad/s. With the last speed alone a light
/// chain under 50 t gained 140 kJ, and with the mean a sling that snapped tight kept some of each snap, 40 J in one, until its links flew.
pub(super) fn slower(now: DVec3, before: DVec3) -> DVec3 {
    let (mean, half) = ((now + before) * 0.5, (now - before).length() * 0.5);
    let size = mean.length();
    if size > half { mean * (1.0 - half / size) } else { DVec3::ZERO }
}

/// Puts on the right side what each body brings with what [`stiffen`] added to it.
pub(super) fn carry_on(
    bodies: &[Body],
    group_of: &[Option<usize>],
    (scratch, pattern): (&mut crate::solver::Scratch, &crate::kkt::Pattern),
    x: &mut [f64],
) {
    for ((b, g), &(lin, ang)) in bodies.iter().zip(group_of).zip(&scratch.stiffen_k) {
        let Some(g) = *g else { continue };
        let (Some(to), Some(&o)) = (scratch.base_rhs.get_mut(g), pattern.offset.get(g)) else { continue };
        let (p, l) = (slower(b.v, b.prev_v) * lin, slower(b.w, b.prev_w) * ang);
        to.iter_mut().zip([p.x, p.y, p.z, l.x, l.y, l.z]).for_each(|(to, more)| *to += more);
        if let Some(x) = x.get_mut(o..o + 6) {
            x.copy_from_slice(to);
        }
    }
}

/// Joint `j`'s force on its body `b`, world, N, its anchor rows' alone, from its rows' impulses `lam` over `h`.
pub(super) fn force_in((j, frames): (&Joint, &Frames), lam: &[f64], h: f64) -> DVec3 {
    let (axes, na) = frames.anchor_axes(j.kind);
    axes.iter().take(na).zip(lam).map(|(&t, &l)| t * (-l / h)).sum()
}

impl Solver {
    /// The step's passes, taken again while the loads they leave are far more than its bodies were steadied for.
    pub(super) fn solve_tight(&mut self, free: &[(DVec3, DVec3)], x: &mut [f64]) {
        self.run_kkt_passes(free, x);
        for _ in 0..AGAIN {
            if !self.pulled_tight(x) {
                break;
            }
            kn_math::profile::count("implicit: solved again, pulled tight", 1);
            self.run_kkt_passes(free, x);
        }
    }

    /// Whether the loads in `x` ask more than [`TIGHTER`] times what a body was steadied for; the joints then take the larger force.
    fn pulled_tight(&mut self, x: &[f64]) -> bool {
        let mut forces = core::mem::take(&mut self.scratch.forces);
        let mut need = core::mem::take(&mut self.scratch.asked);
        let h = self.settings.step;
        let first = self.pattern.dims.len() - self.rows.len();
        forces.clear();
        forces.extend(self.joints.iter().zip(&self.scratch.frames).map(|(j, f)| {
            let o = self.pattern.offset.get(first + j.group).copied().unwrap_or(0);
            force_in((j, f), x.get(o..).unwrap_or(&[]), h)
        }));
        let force = |n: usize, _: &Joint| forces.get(n).map_or(0.0, |f| f.length());
        asked(&self.bodies, (&self.joints, &self.scratch.frames), &self.ropes, force, h, &mut need);
        let bodies = self.bodies.iter().zip(&self.group_of).zip(need.iter().zip(&self.scratch.stiffen_k));
        let tight = bodies.filter(|((_, g), _)| g.is_some()).any(|((b, _), (need, more))| {
            let (mass, least) = own(b);
            need.0 > TIGHTER * (mass + more.0) || need.1 > TIGHTER * (least + more.1)
        });
        if tight {
            for (j, f) in self.joints.iter_mut().zip(&forces) {
                if f.length_squared() > j.force.length_squared() {
                    j.force = *f;
                }
            }
        }
        (self.scratch.forces, self.scratch.asked) = (forces, need);
        tight
    }
}
