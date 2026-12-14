//! One pass's system: each moving body's mass block and momentum (its contacts folded in), each row group's rows,
//! its `−Σ` block, right side and Jacobian blocks, and each joint drive's effort as momentum.
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every group, slot, offset and row index comes from the pattern and row groups built once together"
)]

use kn_math::DVec3;

use crate::body::Body;
use crate::model::Settings;
use crate::rows::{Contact, Rows, coupling_rows, joint_rows};
use crate::rows::{State, dot6};
use crate::solver::{Owner, Solver};

/// A contact's active rows this pass: (Jacobian, `Σ`, right side) and how many (three sticking, one sliding).
pub(crate) fn contact_rows(c: &Contact, b: &Body, s: &Settings) -> ([([f64; 6], f64, f64); 3], usize) {
    let h = s.step;
    let ups = 1.0 / (1.0 + 4.0 * s.relax);
    let sigma = 4.0 * ups * s.contact_compliance / (h * h);
    let rows = c.rows(b);
    let out = rows.map(|(j, g)| (j, sigma, -4.0 / h * ups * g + ups * dot6(&j, b.v, b.w)));
    let n = match c.state {
        State::Stick => 3,
        State::Slip => 1,
        State::Off => 0,
    };
    (out, n)
}

/// A unit tangent's Jacobian at a contact.
pub(crate) fn tangent_row(c: &Contact, b: &Body, t: DVec3) -> [f64; 6] {
    let a = (c.point - b.x).cross(t);
    [t.x, t.y, t.z, a.x, a.y, a.z]
}

impl Solver {
    /// Fills the factor's blocks and `x` (the right side) for one pass. `again` (a pass after the first) keeps the
    /// row groups the last check left alone as they were filled, writing only their right sides and drives again,
    /// which gives the same system as filling everything.
    pub(crate) fn assemble(&mut self, free: &[(DVec3, DVec3)], x: &mut [f64], again: bool) {
        let Self {
            settings,
            bodies,
            joints,
            couplings,
            ropes,
            contacts,
            group_of,
            rows,
            drives,
            dirty,
            pattern,
            factor,
            ..
        } = self;
        let s = *settings;
        let h = s.step;
        // No clearing of the whole matrix: every block assembly accumulates into (a body's diagonal) is zeroed below
        // before it is, and every other entry is written outright, the same entries each time (a row group's
        // diagonal and its Jacobian blocks), so the rest stays zero from the factor's making.
        x.fill(0.0);
        for (i, b) in bodies.iter().enumerate() {
            let Some(g) = group_of[i] else { continue };
            if again {
                factor.touch(pattern.diag[g]);
            }
            let blk = &mut factor.a[pattern.diag[g]];
            *blk = [0.0; 36];
            let iw = b.world_inertia();
            for k in 0..3 {
                blk[k * 6 + k] = b.mass;
                for c in 0..3 {
                    blk[(3 + k) * 6 + 3 + c] = iw.col(c)[k];
                }
            }
            let (v, w) = free[i];
            let (p, l) = (v * b.mass, iw * w);
            let o = pattern.offset[g];
            x[o..o + 6].copy_from_slice(&[p.x, p.y, p.z, l.x, l.y, l.z]);
        }
        stiffen(bodies, joints, ropes, group_of, pattern, factor, h);
        fold_contacts(contacts, bodies, group_of, pattern, factor, x, &s);
        for rope in ropes.iter() {
            for (bi, f, tau) in rope.capstan_forces(bodies) {
                let Some(gb) = group_of[bi] else { continue };
                let ob = pattern.offset[gb];
                let d = [f.x, f.y, f.z, tau.x, tau.y, tau.z];
                for c in 0..6 {
                    x[ob + c] += h * d[c];
                }
            }
        }
        let first = pattern.dims.len() - rows.len();
        let mut e = 0;
        for (k, (group, owner)) in rows.iter_mut().enumerate() {
            let refill = !again || dirty[k];
            if again && refill {
                factor.touch(pattern.diag[first + k]);
                for &(at, _) in &pattern.edge[e..e + group_edges(group, group_of)] {
                    factor.touch(at);
                }
            }
            if refill {
                group.clear();
                drives[k] = fill(group, *owner, joints, couplings, ropes, bodies, &s);
            }
            let drive = drives[k];
            let gk = first + k;
            let ok = pattern.offset[gk];
            let blk = &mut factor.a[pattern.diag[gk]];
            for r in 0..group.n {
                if refill {
                    blk[r * 6 + r] = -group.sigma[r];
                }
                x[ok + r] = group.rhs[r];
            }
            for slot in 0..group.nb {
                let Some(gb) = group_of[group.bodies[slot]] else { continue };
                let (at, transposed) = pattern.edge[e];
                e += 1;
                let blk = &mut factor.a[at];
                for r in (0..group.n).filter(|_| refill) {
                    for c in 0..6 {
                        let v = group.jac[r][slot][c];
                        if transposed {
                            blk[c * 6 + r] = v;
                        } else {
                            blk[r * 6 + c] = v;
                        }
                    }
                }
                if let Some((fr, force)) = drive {
                    let ob = pattern.offset[gb];
                    for c in 0..6 {
                        x[ob + c] += h * force * group.jac[fr][slot][c];
                    }
                }
            }
        }
    }
}

/// How many of the factor's edges a row group has: one for each of its bodies that moves.
fn group_edges(group: &Rows, group_of: &[Option<usize>]) -> usize {
    group.bodies.iter().take(group.nb).filter(|&&b| group_of.get(b).copied().flatten().is_some()).count()
}

/// Each contact's active rows folded into its body's block and right side, and a sliding one's friction as momentum.
fn fold_contacts(
    contacts: &[Contact],
    bodies: &[Body],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    x: &mut [f64],
    s: &Settings,
) {
    for c in contacts.iter() {
        let Some(g) = group_of[c.body] else { continue };
        let b = &bodies[c.body];
        let (list, n) = contact_rows(c, b, s);
        let blk = &mut factor.a[pattern.diag[g]];
        let o = pattern.offset[g];
        for (j, sigma, rhs) in list.iter().take(n) {
            for r in 0..6 {
                for k in 0..6 {
                    blk[r * 6 + k] += j[r] * j[k] / sigma;
                }
                x[o + r] += j[r] * rhs / sigma;
            }
        }
        if c.state == State::Slip {
            let j = tangent_row(c, b, c.dir);
            let push = c.friction * c.impulse[0].max(0.0);
            for r in 0..6 {
                x[o + r] += j[r] * push;
            }
        }
    }
}

/// A row group's rows from what it is; a joint's free row and drive effort.
fn fill(
    group: &mut Rows,
    owner: Owner,
    joints: &[crate::rows::Joint],
    couplings: &[crate::solver::Coupling],
    ropes: &[crate::rope::Rope],
    bodies: &[Body],
    s: &Settings,
) -> Option<(usize, f64)> {
    match owner {
        Owner::Joint(j) => joints.get(j).and_then(|j| joint_rows(j, bodies, s, group)),
        Owner::Coupling(c) => {
            if let Some(c) = couplings.get(c) {
                coupling_rows(&c.terms, c.rest, joints, bodies, s, group);
            }
            None
        }
        Owner::Span(r, i) => {
            if let Some(rope) = ropes.get(r) {
                rope.span_rows(i, bodies, s.step, group);
            }
            None
        }
    }
}

/// Local geometric stiffness (after Andrews, Teichmann and Kry, "Geometric stiffness for real-time constrained
/// multibody dynamics", 2017): each joint's and taut span's last force `F` at lever `r` stiffens its bodies by
/// `h² |F| |r|` in rotation (a bound on `[F]×[r]×`) and a span its ends by `h² T / L` in translation. Only the part of
/// a body's total beyond its own inertia (or mass) is added: below that the explicit stiffness is stable at the step
/// and adding it would only damp the motion; above it a light body carrying a heavy load would go unstable.
fn stiffen(
    bodies: &[Body],
    joints: &[crate::rows::Joint],
    ropes: &[crate::rope::Rope],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    h: f64,
) {
    let mut k = vec![(0.0, 0.0); bodies.len()];
    let mut add = |i: usize, lin: f64, ang: f64| {
        if let Some(e) = k.get_mut(i) {
            e.0 += lin;
            e.1 += ang;
        }
    };
    for j in joints {
        let f = j.force.length();
        if f > 0.0 {
            let (ra, rb) = j.levers(bodies);
            add(j.a, 0.0, h * h * f * ra.length());
            add(j.b, 0.0, h * h * f * rb.length());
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
    for (i, (b, &(lin, ang))) in bodies.iter().zip(&k).enumerate() {
        let Some(g) = group_of[i] else { continue };
        let least = b.inertia.x_axis.x.min(b.inertia.y_axis.y).min(b.inertia.z_axis.z);
        let (lin, ang) = ((lin - b.mass).max(0.0), (ang - least).max(0.0));
        let blk = &mut factor.a[pattern.diag[g]];
        for d in 0..3 {
            blk[d * 6 + d] += lin;
            blk[(3 + d) * 6 + 3 + d] += ang;
        }
    }
}
