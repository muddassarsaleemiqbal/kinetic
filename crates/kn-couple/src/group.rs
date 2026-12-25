//! A network's ports coupled through its nodes, solved implicitly in the multibody step (`docs/decisions.md`, §133).
//!
//! Each port's drive line ([`crate::Line`]) carries its own fall with its rate, the diagonal of the part's port matrix;
//! two stiff ports on one chamber push each other only from one step to the next, a block-Jacobi split that diverges
//! where both are stiff against their joints (§103). A part's group (`kn-net-core`, [`PortGroup`]) is that matrix's
//! network part as rows, one a node, `J` the oil the ports move there per unit of their rates and `Z` the part's
//! impedance between the nodes: `C ≈ Jᵀ Z J`. Here it becomes a compliant coupling of the world (`kn-physics`,
//! [`World::set_compliant_coupling`]): rows `J q̇ − J r + Γ λ = 0`, `Γ = Z⁻¹ / h`, whose impulses are the nodes'
//! pressures' fall over the substep, solved with every joint's motion in each substep, and the ports' lines give up
//! what it carries, `(Jᵀ Z J)_ii`, so nothing is counted twice.
//!
//! A row may act on at most [`MOST_ROW_JOINTS`] joints, and `Z` (its symmetric part) must be positive definite over
//! the rows kept: a row past either is left out, its ports keeping that part in their lines. A group whose rows reach
//! fewer than two joints is left to its lines: it couples nothing new.

use kn_net_core::PortGroup;
use kn_physics::{Absorbed, CouplingId, JointId, MOST_ROW_JOINTS, World};
use rayon::prelude::*;

use crate::Line;

/// A pivot of `Z` below this fraction of its diagonal leaves its row out: the node is all but tied to the rows
/// before it (two ends of an open valve), and its admittance would be their difference's rounding.
const INDEPENDENT: f64 = 1e-9;

/// From so many groups on, their rows are found side by side.
const SIDE_BY_SIDE: usize = 4;

/// A group's coupling in the world, by the joints its rows act on (sorted).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Kept {
    joints: Vec<JointId>,
    coupling: Option<CouplingId>,
    /// The world refused the coupling: the group is left to its lines, and not asked for again.
    refused: bool,
    /// Set by the step that last gave it rows.
    used: bool,
}

/// A network's port groups and the world's compliant couplings that carry them (see the module documentation). It
/// derives `serde` so a save (decisions §124) keeps which couplings it made and which the world refused.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Groups {
    kept: Vec<Kept>,
}

/// A group's rows over its joints, ready for the world.
struct Rows {
    joints: Vec<JointId>,
    rows: Vec<Vec<(usize, f64)>>,
    admittance: Vec<f64>,
    targets: Vec<f64>,
    /// What each port's line gives up.
    given: Vec<Given>,
}

/// What a port's line gives up to its group's rows: its push from the rows' nodes at the rate it was solved at and its
/// fall with its rate through them.
struct Given {
    joint: JointId,
    /// `(Jᵀ Z J)_ii`.
    fall: f64,
    /// `(Jᵀ x)_i`.
    push: f64,
    rate: f64,
}

impl Groups {
    /// No groups yet.
    #[must_use]
    pub const fn new() -> Self {
        Self { kept: Vec::new() }
    }

    /// Before a step: adds the couplings that groups found at the last step lack. A coupling changes the world's
    /// structure, which a step's own solve must not, so a group is taken one step after it first appears.
    pub fn prepare(&mut self, world: &mut World) {
        for k in self.kept.iter_mut().filter(|k| k.coupling.is_none() && !k.refused) {
            // A coupling the world refuses (a joint broken since, a tree a loop joint closes on) is not asked for
            // again.
            k.coupling = world.add_compliant_coupling(&k.joints).ok();
            k.refused = k.coupling.is_none();
        }
    }

    /// After the network's solve: each group's rows on its coupling, and the lines of its ports (`ports`: each
    /// port's element and joint) given up what the rows carry. A coupling no group uses this step goes slack.
    pub fn couple(&mut self, world: &mut World, groups: &[PortGroup], ports: &[(usize, JointId)], lines: &mut [Line]) {
        for k in &mut self.kept {
            k.used = false;
        }
        // Each port by its element, the first of several first.
        let mut seats = ports.to_vec();
        seats.sort_by_key(|p| p.0);
        // And each joint's line, the first of several first.
        let mut line_of: Vec<(JointId, usize)> = lines.iter().enumerate().map(|(k, l)| (l.joint, k)).collect();
        line_of.sort_by_key(|l| l.0);
        // Each group's rows are its own work, a quarter of a million instructions for ten cylinders' twenty-two; what they do to
        // the world goes one after another.
        let made: Vec<Option<Rows>> = if groups.len() < SIDE_BY_SIDE {
            groups.iter().map(|g| rows(g, &seats)).collect()
        } else {
            groups.par_iter().map(|g| rows(g, &seats)).collect()
        };
        for r in made.into_iter().flatten() {
            // Two parts can couple the same joints (a shaft's motor and pump, on two shafts): one coupling each.
            let at = self.kept.iter().position(|k| k.joints == r.joints && !k.used);
            let Some(k) = at.and_then(|at| self.kept.get_mut(at)) else {
                self.kept.push(Kept { joints: r.joints, coupling: None, refused: false, used: true });
                continue;
            };
            k.used = true;
            let Some(coupling) = k.coupling else { continue };
            world.set_compliant_coupling(coupling, &r.rows, &r.admittance, &r.targets);
            // The lines give up only what the coupling took: one the world left slack carries nothing.
            if world.compliant_coupling(coupling).is_some_and(|c| !c.rows.is_empty()) {
                give_up((&mut *lines, &line_of), &r.given);
            }
        }
        for k in self.kept.iter().filter(|k| !k.used) {
            if let Some(c) = k.coupling {
                world.set_compliant_coupling(c, &[], &[], &[]);
            }
        }
    }

    /// Whether any group has a coupling in the world: the step's rows may then carry its ports.
    #[must_use]
    pub fn coupled(&self) -> bool {
        self.kept.iter().any(|k| k.coupling.is_some())
    }

    /// Every coupling and joint renumbered, its world taken into another ([`World::absorb`]).
    pub fn renumber(&mut self, ids: &Absorbed) {
        for k in &mut self.kept {
            for j in &mut k.joints {
                *j = ids.joint(*j);
            }
            k.coupling = k.coupling.map(|c| ids.coupling(c));
        }
    }
}

/// The lines on joints with ports in a group, each given up its ports' part that the group's rows carry: its value
/// at the rate it was solved at by the nodes' push, and its fall with its rate. A fall would go below zero only by
/// rounding. `line_of` has the lines' places by their joints.
fn give_up((lines, line_of): (&mut [Line], &[(JointId, usize)]), given: &[Given]) {
    for g in given {
        let at = line_of.get(line_of.partition_point(|l| l.0 < g.joint)).filter(|l| l.0 == g.joint).map(|l| l.1);
        if let Some(l) = at.and_then(|at| lines.get_mut(at)) {
            let value = l.effort - l.damping * g.rate - g.push;
            l.damping = kn_math::det::max(l.damping - g.fall, 0.0);
            l.effort = value + l.damping * g.rate;
        }
    }
}

/// Group `g`'s rows over its ports' joints: each node's ports merged by joint, a row on more than
/// [`MOST_ROW_JOINTS`] joints left out, and then each row whose node is all but tied to the rows kept before it (see
/// [`INDEPENDENT`]); its admittance the inverse of `Z`'s symmetric part over the rows kept. `None` if fewer than two
/// joints are left. `seats` are the ports sorted by their elements.
fn rows(g: &PortGroup, seats: &[(usize, JointId)]) -> Option<Rows> {
    let joints_of: Vec<Option<JointId>> = g
        .ports
        .iter()
        .map(|&(element, _)| {
            seats.get(seats.partition_point(|p| p.0 < element)).filter(|p| p.0 == element).map(|p| p.1)
        })
        .collect();
    let joint_of = |place: usize| joints_of.get(place).copied().flatten();
    let n = g.rows.len();
    // Each row merged by joint, with its node's place in `Z`.
    let mut merged: Vec<(usize, Vec<(JointId, f64)>)> = Vec::new();
    for (t, row) in g.rows.iter().enumerate() {
        let mut terms: Vec<(JointId, f64)> = Vec::new();
        for &(place, j) in row {
            let Some(joint) = joint_of(place) else { continue };
            match terms.iter_mut().find(|x| x.0 == joint) {
                Some(x) => x.1 += j,
                None => terms.push((joint, j)),
            }
        }
        terms.retain(|x| x.1 != 0.0 && x.1.is_finite());
        if !terms.is_empty() && terms.len() <= MOST_ROW_JOINTS {
            merged.push((t, terms));
        }
    }
    let z = |a: usize, b: usize| {
        let at = |r: usize, c: usize| g.impedance.get(r * n + c).copied().unwrap_or(f64::NAN);
        0.5 * (at(a, b) + at(b, a))
    };
    // Rows kept in turn while `Z` stays positive definite over them, by its Cholesky factor grown a row at a time.
    let mut kept: Vec<(usize, Vec<(JointId, f64)>)> = Vec::new();
    let mut factor: Vec<Vec<f64>> = Vec::new();
    for (t, terms) in merged {
        let mut l: Vec<f64> = Vec::with_capacity(kept.len() + 1);
        for (i, (s, _)) in kept.iter().enumerate() {
            let row = factor.get(i).map_or(&[][..], Vec::as_slice);
            let dot: f64 = row.iter().zip(&l).map(|(a, b)| a * b).sum();
            let pivot = row.get(i).copied().unwrap_or(f64::NAN);
            l.push((z(t, *s) - dot) / pivot);
        }
        let diagonal = z(t, t);
        let rest = diagonal - l.iter().map(|x| x * x).sum::<f64>();
        if diagonal.is_finite() && rest.is_finite() && rest > INDEPENDENT * diagonal && l.iter().all(|x| x.is_finite())
        {
            l.push(kn_math::det::sqrt(rest));
            factor.push(l);
            kept.push((t, terms));
        }
    }
    let mut joints: Vec<JointId> = kept.iter().flat_map(|(_, terms)| terms.iter().map(|x| x.0)).collect();
    joints.sort_unstable();
    joints.dedup();
    if joints.len() < 2 {
        return None;
    }
    let m = kept.len();
    let admittance = inverse(&factor, m)?;
    let rate_of = |joint: JointId| {
        g.ports.iter().enumerate().find(|&(place, _)| joint_of(place) == Some(joint)).map_or(0.0, |(_, p)| p.1)
    };
    let rows: Vec<Vec<(usize, f64)>> = kept
        .iter()
        .map(|(_, terms)| {
            terms.iter().filter_map(|&(joint, j)| joints.binary_search(&joint).ok().map(|place| (place, j))).collect()
        })
        .collect();
    // Each row's target `J r + Y x`: its rows' impulse over a substep is then the nodes' potentials at the rates
    // solved at, less their fall with the joints' motion from those rates, `h (x − Z (J q̇ − J r))`.
    let potential = |t: usize| g.pushes.get(t).copied().unwrap_or(f64::NAN);
    let targets: Vec<f64> = kept
        .iter()
        .enumerate()
        .map(|(a, (_, terms))| {
            let flow: f64 = terms.iter().map(|&(joint, j)| j * rate_of(joint)).sum();
            let pushed: f64 = kept
                .iter()
                .enumerate()
                .map(|(b, (s, _))| admittance.get(a * m + b).copied().unwrap_or(0.0) * potential(*s))
                .sum();
            flow + pushed
        })
        .collect();
    if targets.iter().any(|x| !x.is_finite()) {
        return None;
    }
    // Each port's diagonal `Σ_ts J_ti Z_ts J_si` over the rows kept, from its own coefficients (not merged by joint:
    // two ports on one joint pushed each other only through the step before, and their cross term is new).
    let own = own_coefficients(g, kept.iter().map(|k| k.0));
    let mut given = Vec::new();
    for ((place, &(_, rate)), own) in g.ports.iter().enumerate().zip(&own) {
        let Some(joint) = joint_of(place) else { continue };
        if joints.binary_search(&joint).is_err() {
            continue;
        }
        let d: f64 = own.iter().map(|&(t, a)| own.iter().map(|&(s, b)| a * z(t, s) * b).sum::<f64>()).sum();
        let push: f64 = own.iter().map(|&(t, a)| a * potential(t)).sum();
        if d.is_finite() && d > 0.0 && push.is_finite() {
            given.push(Given { joint, fall: d, push, rate });
        }
    }
    Some(Rows { joints, rows, admittance, targets, given })
}

/// Each port's own coefficients on the rows `kept` (their nodes' places in `Z`, in order), none of them zero.
fn own_coefficients(g: &PortGroup, kept: impl Iterator<Item = usize>) -> Vec<Vec<(usize, f64)>> {
    let mut own: Vec<Vec<(usize, f64)>> = vec![Vec::new(); g.ports.len()];
    for t in kept {
        for &(place, j) in g.rows.get(t).map_or(&[][..], Vec::as_slice) {
            if let Some(list) = own.get_mut(place).filter(|l| l.last().is_none_or(|x| x.0 != t)) {
                list.push((t, j));
            }
        }
    }
    own
}

/// The inverse of `L Lᵀ` (`factor` its rows, lower-triangular, `m` by `m`), row-major and exactly symmetric; `None`
/// if not finite. Eight columns are found together, each by its own substitutions in their own order.
fn inverse(factor: &[Vec<f64>], m: usize) -> Option<Vec<f64>> {
    const K: usize = 8;
    // The factor's columns below the diagonal, for `Lᵀ`.
    let columns: Vec<Vec<f64>> =
        (0..m).map(|c| factor.iter().skip(c + 1).map(|row| row.get(c).copied().unwrap_or(0.0)).collect()).collect();
    let mut out = vec![0.0; m * m];
    let mut y = vec![[0.0; K]; m];
    for first in (0..m).step_by(K) {
        // L y = e, one unit a column; nothing stands above the first of them.
        for (r, row) in factor.iter().enumerate().skip(first) {
            let mut left = [0.0; K];
            if let Some(slot) = left.get_mut(r - first) {
                *slot = 1.0;
            }
            let (above, here) = y.split_at_mut(r);
            let mut known = [0.0; K];
            for (l, x) in row.iter().zip(above.iter()).skip(first) {
                for (k, &v) in known.iter_mut().zip(x) {
                    *k += l * v;
                }
            }
            let pivot = row.get(r).copied().unwrap_or(0.0);
            if let Some(slot) = here.first_mut() {
                *slot = core::array::from_fn(|j| {
                    (left.get(j).copied().unwrap_or(0.0) - known.get(j).copied().unwrap_or(0.0)) / pivot
                });
            }
        }
        for v in y.iter_mut().take(first) {
            *v = [0.0; K];
        }
        // Then Lᵀ x = y, in y's place.
        for (r, column) in columns.iter().enumerate().rev() {
            let (here, below) = y.split_at_mut(r + 1);
            let mut known = [0.0; K];
            for (l, x) in column.iter().zip(below.iter()) {
                for (k, &v) in known.iter_mut().zip(x) {
                    *k += l * v;
                }
            }
            let pivot = factor.get(r).and_then(|row| row.get(r)).copied().unwrap_or(0.0);
            if let Some(slot) = here.last_mut() {
                for (x, k) in slot.iter_mut().zip(known) {
                    *x = (*x - k) / pivot;
                }
            }
        }
        for (row, x) in out.chunks_exact_mut(m).zip(&y) {
            for (slot, &v) in row.iter_mut().skip(first).zip(x) {
                *slot = v;
            }
        }
    }
    for r in 0..m {
        for c in 0..r {
            let v = 0.5 * (out.get(r * m + c).copied().unwrap_or(0.0) + out.get(c * m + r).copied().unwrap_or(0.0));
            if let Some(slot) = out.get_mut(r * m + c) {
                *slot = v;
            }
            if let Some(slot) = out.get_mut(c * m + r) {
                *slot = v;
            }
        }
    }
    out.iter().all(|x| x.is_finite()).then_some(out)
}
