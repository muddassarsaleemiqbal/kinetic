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

use crate::Line;

/// A pivot of `Z` below this fraction of its diagonal leaves its row out: the node is all but tied to the rows
/// before it (two ends of an open valve), and its admittance would be their difference's rounding.
const INDEPENDENT: f64 = 1e-9;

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
        for g in groups {
            let Some(r) = rows(g, ports) else { continue };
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
                give_up(lines, &r.given);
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
/// rounding.
fn give_up(lines: &mut [Line], given: &[Given]) {
    for g in given {
        if let Some(l) = lines.iter_mut().find(|l| l.joint == g.joint) {
            let value = l.effort - l.damping * g.rate - g.push;
            l.damping = kn_math::det::max(l.damping - g.fall, 0.0);
            l.effort = value + l.damping * g.rate;
        }
    }
}

/// Group `g`'s rows over its ports' joints: each node's ports merged by joint, a row on more than
/// [`MOST_ROW_JOINTS`] joints left out, and then each row whose node is all but tied to the rows kept before it (see
/// [`INDEPENDENT`]); its admittance the inverse of `Z`'s symmetric part over the rows kept. `None` if fewer than two
/// joints are left.
fn rows(g: &PortGroup, ports: &[(usize, JointId)]) -> Option<Rows> {
    let joint_of = |place: usize| {
        let element = g.ports.get(place)?.0;
        ports.iter().find(|p| p.0 == element).map(|p| p.1)
    };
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
    let potential = |t: usize| g.potentials.get(t).copied().unwrap_or(f64::NAN);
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
    let kept_nodes: Vec<usize> = kept.iter().map(|(t, _)| *t).collect();
    let mut given = Vec::new();
    for (place, &(_, rate)) in g.ports.iter().enumerate() {
        let Some(joint) = joint_of(place) else { continue };
        if joints.binary_search(&joint).is_err() {
            continue;
        }
        let coefficient =
            |t: usize| g.rows.get(t).and_then(|row| row.iter().find(|x| x.0 == place)).map_or(0.0, |x| x.1);
        let d: f64 = kept_nodes
            .iter()
            .map(|&t| kept_nodes.iter().map(|&s| coefficient(t) * z(t, s) * coefficient(s)).sum::<f64>())
            .sum();
        let push: f64 = kept_nodes.iter().map(|&t| coefficient(t) * potential(t)).sum();
        if d.is_finite() && d > 0.0 && push.is_finite() {
            given.push(Given { joint, fall: d, push, rate });
        }
    }
    Some(Rows { joints, rows, admittance, targets, given })
}

/// The inverse of `L Lᵀ` (`factor` its rows, lower-triangular, `m` by `m`), row-major and exactly symmetric; `None`
/// if not finite.
fn inverse(factor: &[Vec<f64>], m: usize) -> Option<Vec<f64>> {
    let l = |r: usize, c: usize| factor.get(r).and_then(|row| row.get(c)).copied().unwrap_or(0.0);
    let mut out = vec![0.0; m * m];
    let mut y = vec![0.0; m];
    for col in 0..m {
        // L y = e_col, then Lᵀ x = y.
        for r in 0..m {
            let known: f64 = (0..r).map(|c| l(r, c) * y.get(c).copied().unwrap_or(0.0)).sum();
            let e = if r == col { 1.0 } else { 0.0 };
            if let Some(slot) = y.get_mut(r) {
                *slot = (e - known) / l(r, r);
            }
        }
        for r in (0..m).rev() {
            let known: f64 = (r + 1..m).map(|c| l(c, r) * out.get(c * m + col).copied().unwrap_or(0.0)).sum();
            let x = (y.get(r).copied().unwrap_or(0.0) - known) / l(r, r);
            if let Some(slot) = out.get_mut(r * m + col) {
                *slot = x;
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
