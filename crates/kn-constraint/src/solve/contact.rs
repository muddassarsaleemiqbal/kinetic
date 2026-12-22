//! One contact row of the general solver's sweep (`solve.rs`): a normal by its soft (biased) or rigid (relaxing)
//! update, a point's two friction rows together onto their disk.

use kn_math::det::{clamp, max};

use super::cluster::Cluster;
use super::{Soft, disk, row_trees, speculative};
use crate::part::Part;
use crate::rows::{Kind, Row};
use crate::view::View;
use kn_body::Sv;

/// The contact rows are swept until no row's velocity changes by more than this in a sweep, in m/s. A sliding point's
/// friction leans off its slip by about what the sweeps leave of its velocity over the slip speed, and its neighbours'
/// leans cancel only when they settle: at 1e-4 m/s, a welded pair of cubes sliding at 3 m/s on a face's four points
/// turned and its weld read a sideways 4e-6 N, four times what it read at 12 m/s (#90). A nanometre a second leaves
/// that below the loads' rounding (projected Gauss-Seidel's residual, Erleben, *ACM TOG* 26(2), 2007).
pub(super) const SETTLED: f64 = 1e-9;

/// A sweep's state across its contact rows.
pub(super) struct Sweep {
    pub(super) h: f64,
    pub(super) contact: Soft,
    pub(super) bias: bool,
    pub(super) cl: Option<Cluster>,
    /// A point's second friction row's impulse, decided with its first.
    pub(super) second: Option<f64>,
    pub(super) touched: Vec<bool>,
    /// Whether the friction rows are swept too: the normals settle first with the friction as it stands
    /// (`Part::sweep`).
    pub(super) friction: bool,
    /// Whether the contact rows are swept once only, not to `SETTLED`: a later turn with the joint blocks
    /// (`Part::sweep`).
    pub(super) once: bool,
}

impl Part<'_> {
    /// Updates contact row `i` and returns its velocity's change.
    pub(super) fn contact_row(&mut self, rows: &mut [Row], i: usize, st: &mut Sweep) -> f64 {
        let Some(row) = rows.get(i).copied() else { return 0.0 };
        // A tied normal is solved in its rope's block (`block.rs`); its friction is swept here.
        if !st.friction && matches!(row.kind, Kind::Friction { .. }) || crate::block::is_tied(&row) {
            return 0.0;
        }
        let paired = st.second.take();
        if row.mass == 0.0 && paired.is_none() {
            return 0.0;
        }
        let slow = matches!(row.fast, [None, _]);
        let single = if slow { self.single_link(&row) } else { None };
        let mut slot = self.join_cluster(&mut st.cl, single, slow);
        // The row's link's velocity, local to its cluster.
        let local: Option<Sv> = slot.and_then(|k| st.cl.as_ref().map(|c| self.cluster_velocity(c, k)));
        let read = |part: &mut Self, row: &Row| match (single, local) {
            (Some((_, _, j)), Some(v)) => j.dot(v),
            _ => part.row_velocity(row),
        };
        let idle = row.lambda == 0.0 && row.mass.is_nan();
        let new = match row.kind {
            Kind::Normal { push, .. } => {
                let v = read(self, &row);
                // The biased pass reads where the row was built, with its drift; the relaxing one reads the
                // positions already moved.
                let s = if st.bias { row.c } else { self.gap(&row.kind) };
                let (b, soft) = speculative(s, st.h, st.bias, (st.contact, push));
                // A row with no impulse that its velocity does not close stays at none, whatever its mass.
                if idle && v + b >= 0.0 {
                    return 0.0;
                }
                let mass = self.mass_of(rows, i);
                // Its spring and damper on its bodies' own inertia, not the joint springs' armature (`Soft::shared`):
                // the bias rate is the same either way, so `b` stands. Read after the mass, found with it.
                let soft = soft.shared(rows.get(i).map_or(1.0, |r| r.share));
                let d = -mass * soft.mass_scale * (v + b) - soft.impulse_scale * row.lambda;
                max(row.lambda + d, 0.0)
            }
            Kind::Friction { normal, mu, .. } => {
                let limit = rows.get(normal).map_or(0.0, |n| n.lambda) * mu;
                // Friction with no impulse under a contact that does not push stays at none.
                if idle && limit == 0.0 {
                    return 0.0;
                }
                // Sticking, the biased pass also takes the anchors back to where they were: a row on a tree
                // integrated to its free motion's end is built there, so its `c` is how far the anchors have
                // moved apart along it since they were found, the free motion's drift beyond `h J v` included
                // (`drift.rs`), and `c + h J v = 0` holds them, as the packed solver's friction cancels its drift
                // (`lone/solve.rs`). Read from the velocity alone, with contacts no longer held through the free
                // motion (`held.rs`), a welded box on a 20° slope crept by its drift, 3.4 mm in 10 s. A row on
                // the other trees is put back by the projection (`project.rs`).
                // A round side's `c` is its slip over the free motion, integrated (`rows.rs`, `round_slip`): its
                // anchors, its centre of curvature plus its radius, travel with a rolling hub, and its material
                // point turns away from the contact, so neither is where the slip has carried it, and either
                // braked a rolling wheel at its friction limit (the round 11b review, finding 1).
                let anchored = st.bias && row_trees(&row).into_iter().flatten().any(|t| self.holds(t));
                let bias_of = |r: &Row| if anchored { r.c / st.h } else { 0.0 };
                if let Some(new) = paired {
                    new
                } else {
                    let v = read(self, &row) + bias_of(&row);
                    let mass = self.mass_of(rows, i);
                    // The point's other friction row, if it follows: both together, onto the disk.
                    let next = rows
                        .get(i + 1)
                        .copied()
                        .filter(|n| matches!(n.kind, Kind::Friction { normal: m, .. } if m == normal) && n.mass != 0.0);
                    match next {
                        Some(n) => {
                            let v2 = match (self.single_link(&n), single, local) {
                                (Some((tn, ln, j)), Some((t, l, _)), Some(v)) if (tn, ln) == (t, l) => j.dot(v),
                                _ if local.is_some() => {
                                    // The point's rows on two links (not met): read the general way.
                                    self.end_cluster(&mut st.cl);
                                    self.chain_commit();
                                    slot = None;
                                    self.row_velocity(&n)
                                }
                                _ => self.row_velocity(&n),
                            } + bias_of(&n);
                            let m2 = self.mass_of(rows, i + 1);
                            let inverse = |m: f64| if m > 0.0 { 1.0 / m } else { 0.0 };
                            let (k11, k22) = (inverse(mass), inverse(m2));
                            let k12 = if k11 > 0.0 && k22 > 0.0 { self.cross_response(&row, &n) } else { 0.0 };
                            let (a, b) = disk::disk_block([row.lambda, n.lambda], [v, v2], [k11, k12, k22], limit);
                            st.second = Some(b);
                            a
                        }
                        None => clamp(row.lambda - mass * v, -limit, limit),
                    }
                }
            }
            Kind::Limit
            | Kind::Bounded { .. }
            | Kind::Equality
            | Kind::Rope { .. }
            | Kind::External { .. }
            | Kind::Compliant { .. } => {
                return 0.0;
            }
        };
        let delta = new - row.lambda;
        match (slot, st.cl.as_mut(), single) {
            (Some(k), Some(c), Some((_, _, j))) => {
                if delta != 0.0 {
                    self.cluster_apply(c, k, j * delta);
                    self.touch(&row, &mut st.touched);
                }
            }
            _ => self.push(&row, delta, &mut st.touched),
        }
        if let Some(r) = rows.get_mut(i) {
            r.lambda = new;
        }
        // The row's velocity change: its impulse's change over its effective mass.
        let mass = rows.get(i).map_or(0.0, |r| r.mass);
        if mass > 0.0 { (delta / mass).abs() } else { 0.0 }
    }
}
