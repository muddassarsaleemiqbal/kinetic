//! One pass's system: each moving body's mass block and momentum (its contacts folded in), each row group's rows,
//! its `−Σ` block, right side and Jacobian blocks, and each joint drive's effort as momentum.
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every group, slot, offset and row index comes from the pattern and row groups built once together"
)]

use kn_math::DVec3;

use crate::body::Body;
use crate::model::Settings;
use crate::rows::{Contact, Frames, Rows, State, coupling_rows, joint_rows};
use crate::solver::{Owner, Solver};
use crate::step::{Fast, find};

/// One of a contact's rows this pass: a unit axis of the world, its two turning arms about the body's centre (the
/// Jacobian's other three numbers are zero, so nothing is multiplied by them), its `Σ` and its right side.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ContactRow {
    /// Where its three numbers stand among the body's six unknowns, in order.
    pub at: [usize; 3],
    /// The three: one along the axis, then the arms.
    pub j: [f64; 3],
    pub sigma: f64,
    pub rhs: f64,
}

impl ContactRow {
    /// `j · (v, w)`, the velocities given as the body's six unknowns.
    pub(crate) fn rate(&self, u: &[f64; 6]) -> f64 {
        let ([a, b, c], [x, y, z]) = (self.at, self.j);
        x * u[a] + y * u[b] + z * u[c]
    }
}

/// What every contact of a body shares this pass.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Footing {
    /// SPOOK's damping share, and its right side's factor on a row's violation.
    ups: f64,
    push: f64,
    /// The rows' `Σ`.
    sigma: f64,
    /// The body's centre and velocities.
    x: DVec3,
    u: [f64; 6],
}

impl Footing {
    pub(crate) fn new(b: &Body, s: &Settings) -> Self {
        let h = s.step;
        let ups = 1.0 / (1.0 + 4.0 * s.eases() / h);
        // Keep ground contact stiffness well-conditioned across mass scales (<= 0.1 mm static deflection under body
        // weight, never stiffer than `s.contact_compliance`), preventing redundant contacts on light jointed links
        // from fighting.
        let weight = b.total_mass() * s.gravity.length();
        let comp = if weight > 0.0 { s.contact_compliance.max(1e-4 / weight) } else { s.contact_compliance };
        let u = six(b.v, b.w);
        Self { ups, push: -4.0 / h * ups, sigma: 4.0 * ups * comp / (h * h), x: b.x, u }
    }
}

/// A body's linear and angular velocity (or its force and moment) as its six unknowns.
pub(crate) const fn six(v: DVec3, w: DVec3) -> [f64; 6] {
    [v.x, v.y, v.z, w.x, w.y, w.z]
}

/// A contact's active rows this pass and how many: its normal's (up), then, sticking, those along x and z.
pub(crate) fn contact_rows(c: &Contact, on: &Footing) -> ([ContactRow; 3], usize) {
    let r = c.point - on.x;
    let (gx, gz) = if c.round { (0.0, 0.0) } else { (c.point.x - c.anchor.x, c.point.z - c.anchor.z) };
    let make = |k: usize, g: f64| {
        let mut row = ContactRow { at: PLACES[k], j: arms(r, k), sigma: on.sigma, rhs: 0.0 };
        row.rhs = on.push * g + on.ups * row.rate(&on.u);
        row
    };
    let off = ContactRow::default();
    let up = c.point.y - c.anchor.y;
    match c.state {
        State::Stick => ([make(0, up), make(1, gx), make(2, gz)], 3),
        State::Slip => ([make(0, up), off, off], 1),
        State::Off => ([off; 3], 0),
    }
}

/// Where the numbers of a contact's rows along y, x and z stand among a body's six unknowns: the axis itself, then the
/// two turns that move the point along it.
const PLACES: [[usize; 3]; 3] = [[1, 3, 5], [0, 4, 5], [2, 3, 4]];

/// The numbers of a contact's row `k` ([`PLACES`]) at `r` from the body's centre: 1 and the parts of `r × t`.
const fn arms(r: DVec3, k: usize) -> [f64; 3] {
    match k {
        0 => [1.0, -r.z, r.x],
        1 => [1.0, r.z, -r.y],
        _ => [1.0, r.y, -r.x],
    }
}

/// Adds `f(j_a, j_b)` to `blk` for each two of a contact row `k`'s three numbers `j`.
#[inline(always)]
fn add_row(blk: &mut [f64; 36], k: usize, j: &[f64; 3], f: impl Fn(f64, f64) -> f64) {
    for (&r, &jr) in PLACES[k].iter().zip(j) {
        for (&c, &jc) in PLACES[k].iter().zip(j) {
            blk[r * 6 + c] += f(jr, jc);
        }
    }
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
            drags,
            units,
            contacts,
            pairs,
            group_of,
            rows,
            drives,
            dirty,
            pattern,
            factor,
            scratch,
            fast,
            ..
        } = self;
        let s = *settings;
        let h = s.step;
        let g = s.gravity;
        // No clearing of the whole matrix: every block assembly accumulates into (a body's diagonal) is zeroed below
        // before it is, and every other entry is written outright, the same entries each time (a row group's
        // diagonal and its Jacobian blocks), so the rest stays zero from the factor's making.
        x.fill(0.0);
        let n_body_groups = pattern.dims.len() - rows.len();
        if !again {
            keep_frames(joints, bodies, &mut scratch.frames);
            fill_bodies(
                (bodies, fast),
                free,
                &pairs.kkt_impulses,
                group_of,
                pattern,
                factor,
                x,
                scratch,
                n_body_groups,
                h,
                g,
            );
            stiffen(bodies, (joints, &scratch.frames), ropes, group_of, pattern, factor, &mut scratch.stiffen_k, h);
            carry_on(bodies, group_of, (scratch, pattern), x);
            for (at, c) in drags.iter().filter_map(|(body, c)| Some((pattern.diag[group_of[*body]?], c))) {
                factor.a[at].iter_mut().zip(c.as_flattened()).for_each(|(to, c)| *to += h * c);
            }
            scratch
                .base_diag
                .iter_mut()
                .zip(&pattern.diag[..n_body_groups])
                .for_each(|(kept, &at)| *kept = factor.a[at]);
        } else {
            start_again(group_of, scratch, pattern, factor, x);
        }
        fold_contacts(contacts, bodies, free, group_of, pattern, factor, x, &s, again, &scratch.body_dirty);
        fold_units(units, group_of, pattern, factor, x, (again, &scratch.body_dirty));
        rub_rims(ropes, bodies, group_of, pattern, x, h);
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
                drives[k] = fill(group, *owner, (joints, &scratch.frames, fast), couplings, (ropes, units), bodies, &s);
            }
            let drive = drives[k];
            let gk = first + k;
            let ok = pattern.offset[gk];
            let blk = &mut factor.a[pattern.diag[gk]];
            x[ok..ok + group.n].copy_from_slice(&group.rhs[..group.n]);
            for r in (0..group.n).filter(|_| refill) {
                blk[r * 6 + r] = -group.sigma[r];
            }
            for slot in 0..group.nb {
                let Some(gb) = group_of[group.bodies[slot]] else { continue };
                let (at, transposed) = pattern.edge[e];
                e += 1;
                if refill {
                    lay_edge(&mut factor.a[at], group, slot, transposed);
                }
                if let Some((fr, force)) = drive {
                    let ob = pattern.offset[gb];
                    for c in 0..6 {
                        x[ob + c] += h * force * group.jac[fr][slot][c];
                    }
                }
                if let Owner::External(u) = *owner {
                    let ob = pattern.offset[gb];
                    units[u].push_on(slot, &mut x[ob..ob + 6]);
                }
            }
        }
    }
}

/// Writes the rows of `group` on its body `slot` into their block, by rows or, `transposed`, by columns.
fn lay_edge(blk: &mut [f64; 36], group: &Rows, slot: usize, transposed: bool) {
    for (r, row) in group.jac.iter().enumerate().take(group.n) {
        for (c, &v) in row[slot].iter().enumerate() {
            blk[if transposed { c * 6 + r } else { r * 6 + c }] = v;
        }
    }
}

/// Puts on the right side what each body brings with the inertia [`stiffen`] added to it, its speed the mean of the last two steps'. With
/// nothing there it was a brake: a bar swung about its end by 5 N m went no faster than 49 rad/s. With the last speed alone it
/// neither damps nor holds back what it is there to steady, and a light chain under 50 t gained 140 kJ; the mean damps what swings from
/// step to step and lets the rest go.
fn carry_on(
    bodies: &[Body],
    group_of: &[Option<usize>],
    (scratch, pattern): (&mut crate::solver::Scratch, &crate::kkt::Pattern),
    x: &mut [f64],
) {
    for ((b, g), &(lin, ang)) in bodies.iter().zip(group_of).zip(&scratch.stiffen_k) {
        let Some(g_idx) = *g else { continue };
        let (p, l) = ((b.v + b.prev_v) * (0.5 * lin), (b.w + b.prev_w) * (0.5 * ang));
        let to = &mut scratch.base_rhs[g_idx];
        to.iter_mut().zip([p.x, p.y, p.z, l.x, l.y, l.z]).for_each(|(to, more)| *to += more);
        let o = pattern.offset[g_idx];
        x[o..o + 6].copy_from_slice(to);
    }
}

/// Every joint's geometry at the bodies' present poses, those the last step ended with taken as they are.
pub(super) fn keep_frames(joints: &[crate::rows::Joint], bodies: &[Body], frames: &mut Vec<Frames>) {
    // None made yet: an empty one would read as that of two bodies at the origin.
    let new = frames.len() != joints.len();
    frames.resize(joints.len(), Frames::default());
    for (j, f) in joints.iter().zip(frames) {
        if new || !j.still_at(f, bodies) {
            *f = j.frames(bodies).unwrap_or_default();
        }
    }
}

/// Fills pass-0 body mass/spatial-inertia blocks and momentum RHS (including P5 cargo & warm-started pair impulses).
#[expect(clippy::too_many_arguments, reason = "internal assembly helper over split Solver fields")]
fn fill_bodies(
    (bodies, fast): (&[Body], &[Fast]),
    free: &[(DVec3, DVec3)],
    kkt_impulses: &[(DVec3, DVec3)],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    x: &mut [f64],
    scratch: &mut crate::solver::Scratch,
    n_body_groups: usize,
    h: f64,
    g: DVec3,
) {
    scratch.base_diag.resize(n_body_groups, [0.0; 36]);
    scratch.base_rhs.resize(n_body_groups, [0.0; 6]);
    for (i, b) in bodies.iter().enumerate() {
        let Some(g_idx) = group_of[i] else { continue };
        let blk = &mut factor.a[pattern.diag[g_idx]];
        *blk = [0.0; 36];
        let m_tot = b.total_mass();
        let iw = find(fast, i).and_then(|f| f.turning).map_or_else(|| b.world_inertia(), |t| t.inertia);
        for k in 0..3 {
            blk[k * 6 + k] = m_tot;
            for c in 0..3 {
                blk[(3 + k) * 6 + 3 + c] = iw.col(c)[k];
            }
        }
        let (v, w) = free[i];
        let (mut p, mut l) = (v * m_tot, iw * w);
        // Exact off-diagonal spatial inertia `-[s_w]×` / `+[s_w]×` when P5 cargo is merged onto this carrier.
        if b.extra_mass > 0.0 {
            let sw = b.world_extra_moment();
            let skew = [[0.0, -sw.z, sw.y], [sw.z, 0.0, -sw.x], [-sw.y, sw.x, 0.0]];
            for r in 0..3 {
                for c in 0..3 {
                    blk[r * 6 + 3 + c] = -skew[r][c];
                    blk[(3 + r) * 6 + c] = skew[r][c];
                }
            }
            p += -sw.cross(b.w) - h * b.w.cross(b.w.cross(sw));
            l += sw.cross(b.v) + h * sw.cross(g);
        }
        if let Some(&(f_imp, t_imp)) = kkt_impulses.get(i) {
            p += f_imp;
            l += t_imp;
        }
        let rhs6 = [p.x, p.y, p.z, l.x, l.y, l.z];
        scratch.base_rhs[g_idx] = rhs6;
        let o = pattern.offset[g_idx];
        x[o..o + 6].copy_from_slice(&rhs6);
    }
}

/// How many of the factor's edges a row group has: one for each of its bodies that moves.
fn group_edges(group: &Rows, group_of: &[Option<usize>]) -> usize {
    group.bodies.iter().take(group.nb).filter(|&&b| group_of.get(b).copied().flatten().is_some()).count()
}

/// Each contact's active rows folded into its body's block and right side, and a sliding one's friction folded
/// implicitly as a dissipative Coulomb damper so sliding impulses can never overshoot zero or inject energy.
#[expect(clippy::too_many_arguments, reason = "internal assembly helper over split Solver fields")]
fn fold_contacts(
    contacts: &[Contact],
    bodies: &[Body],
    free: &[(DVec3, DVec3)],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    x: &mut [f64],
    s: &Settings,
    again: bool,
    body_dirty: &[bool],
) {
    let mut on: Option<(usize, Footing)> = None;
    for c in contacts {
        let Some(g) = group_of[c.body] else { continue };
        if c.state == State::Off {
            continue;
        }
        let b = &bodies[c.body];
        // The contacts come body by body.
        let footing = match on {
            Some((i, f)) if i == c.body => f,
            _ => Footing::new(b, s),
        };
        on = Some((c.body, footing));
        let (list, n) = contact_rows(c, &footing);
        let fill_mat = !again || body_dirty.get(c.body).copied().unwrap_or(true);
        let blk = &mut factor.a[pattern.diag[g]];
        let o = pattern.offset[g];
        let x = &mut x[o..o + 6];
        for (k, row) in list.iter().enumerate().take(n) {
            let inv_sigma = 1.0 / row.sigma;
            if fill_mat {
                add_row(blk, k, &row.j, |a, b| a * inv_sigma * b);
            }
            let scale = row.rhs * inv_sigma;
            for (&at, j) in row.at.iter().zip(row.j) {
                x[at] += j * scale;
            }
        }
        if fill_mat && c.state == State::Slip {
            let n_imp = c.impulse[0].max(0.0);
            if n_imp > 0.0 && c.friction > 0.0 {
                let pv = b.point_velocity(c.point);
                let (fv, fw) = free[c.body];
                let r = c.point - b.x;
                let pvf = fv + fw.cross(r);
                let speed = kn_math::det::hypot(pv.x, pv.z).max(kn_math::det::hypot(pvf.x, pvf.z)).max(1e-3);
                let coeff = (c.friction * n_imp) / speed;
                for k in [1, 2] {
                    add_row(blk, k, &arms(r, k), |a, b| a * b * coeff);
                }
            }
        }
    }
}

/// Each body's right side as the first pass began with it, and its block where its contacts changed.
fn start_again(
    group_of: &[Option<usize>],
    scratch: &crate::solver::Scratch,
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    x: &mut [f64],
) {
    for (i, &g_opt) in group_of.iter().enumerate() {
        let Some(g_idx) = g_opt else { continue };
        let o = pattern.offset[g_idx];
        x[o..o + 6].copy_from_slice(&scratch.base_rhs[g_idx]);
        if scratch.body_dirty.get(i).copied().unwrap_or(true) {
            factor.touch(pattern.diag[g_idx]);
            factor.a[pattern.diag[g_idx]] = scratch.base_diag[g_idx];
        }
    }
}

/// What ropes sliding over fixed rims put on the bodies there.
fn rub_rims(
    ropes: &[crate::rope::Rope],
    bodies: &[Body],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    x: &mut [f64],
    h: f64,
) {
    for (bi, f, tau) in ropes.iter().flat_map(|r| r.capstan_forces(bodies)) {
        let Some(gb) = group_of[bi] else { continue };
        let ob = pattern.offset[gb];
        for (x, d) in x[ob..ob + 6].iter_mut().zip([f.x, f.y, f.z, tau.x, tau.y, tau.z]) {
            *x += h * d;
        }
    }
}

/// Each external row on one body alone folded into its body's block and right side.
fn fold_units(
    units: &[crate::rows::Unit],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    x: &mut [f64],
    (again, body_dirty): (bool, &[bool]),
) {
    for unit in units.iter().filter(|u| u.group.is_none() && u.base.nb > 0) {
        let body = unit.base.bodies[0];
        let Some(g) = group_of[body] else { continue };
        let filling = !again || body_dirty.get(body).copied().unwrap_or(true);
        let o = pattern.offset[g];
        unit.fold(filling.then_some(&mut factor.a[pattern.diag[g]]), &mut x[o..o + 6]);
    }
}

/// A row group's rows from what it is; a joint's free row and drive effort.
fn fill(
    group: &mut Rows,
    owner: Owner,
    (joints, frames, fast): (&[crate::rows::Joint], &[Frames], &[Fast]),
    couplings: &[crate::solver::Coupling],
    (ropes, units): (&[crate::rope::Rope], &[crate::rows::Unit]),
    bodies: &[Body],
    s: &Settings,
) -> Option<(usize, f64)> {
    match owner {
        // A joint writes every number of its rows.
        Owner::Joint(j) => {
            joints.get(j).zip(frames.get(j)).and_then(|(j, f)| joint_rows(j, (f, fast), bodies, s, group))
        }
        Owner::Coupling(c) => {
            group.clear();
            if let Some(c) = couplings.get(c) {
                coupling_rows(&c.terms, c.rest, joints, bodies, s, group);
            }
            None
        }
        Owner::Span(r, i) => {
            group.clear();
            if let Some(rope) = ropes.get(r) {
                rope.span_rows(i, bodies, s.step, group);
            }
            None
        }
        Owner::External(u) => {
            if let Some(unit) = units.get(u) {
                unit.fill(group);
            }
            None
        }
    }
}

/// Local geometric stiffness (after Andrews, Teichmann and Kry, "Geometric stiffness for real-time constrained
/// multibody dynamics", 2017): each joint's and taut span's last force `F` at lever `r` stiffens its bodies by
/// `h² |F| |r|` in rotation (a bound on `[F]×[r]×`) and a span its ends by `h² T / L` in translation. Only the part of
/// a body's total beyond its own inertia (or mass) is added: below that the explicit stiffness is stable at the step
/// and adding it would only slow the motion; above it a light body carrying a heavy load would go unstable. Leaves in
/// `k` what it added to each body.
#[expect(clippy::too_many_arguments, reason = "internal assembly helper over split Solver fields")]
fn stiffen(
    bodies: &[Body],
    (joints, frames): (&[crate::rows::Joint], &[Frames]),
    ropes: &[crate::rope::Rope],
    group_of: &[Option<usize>],
    pattern: &crate::kkt::Pattern,
    factor: &mut crate::kkt::Factor,
    k: &mut Vec<(f64, f64)>,
    h: f64,
) {
    k.clear();
    k.resize(bodies.len(), (0.0, 0.0));
    let mut add = |i: usize, lin: f64, ang: f64| {
        if let Some(e) = k.get_mut(i) {
            e.0 += lin;
            e.1 += ang;
        }
    };
    for (j, at) in joints.iter().zip(frames) {
        let f = j.force.length();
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
    for (i, (b, more)) in bodies.iter().zip(k.iter_mut()).enumerate() {
        let Some(g) = group_of[i] else { continue };
        let least = b.inertia.x_axis.x.min(b.inertia.y_axis.y).min(b.inertia.z_axis.z);
        let (lin, ang) = ((more.0 - b.mass).max(0.0), (more.1 - least).max(0.0));
        *more = (lin, ang);
        let blk = &mut factor.a[pattern.diag[g]];
        for d in 0..3 {
            blk[d * 6 + d] += lin;
            blk[(3 + d) * 6 + 3 + d] += ang;
        }
    }
}
