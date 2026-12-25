//! The ports of one part coupled through its nodes, for the multibody solver to take inside its own step
//! (`docs/decisions.md`, §133).
//!
//! A port's own line (`ports.rs`) is its effort's fall with its own rate, every other port held at its rate: the
//! diagonal of the part's port matrix `C_ij = −∂effort_i/∂rate_j`. Two stiff ports on one chamber (a pump and the
//! cylinder it feeds) push each other through the chamber's oil; taken only from one step to the next, that push is a
//! block-Jacobi split of the step's implicit solve, which diverges where both ports are stiff against their joints
//! (`docs/decisions.md`, §103; Felippa, Park and Farhat, "Partitioned analysis of coupled mechanical systems", *CMAME*
//! 190, 2001, §4).
//!
//! A port that moves oil (or charge) at a node in proportion to its rate, and is pushed by that node's potential in the
//! same proportion (a cylinder's area, a pump's displacement: a transformer, power-conjugate), couples to the others
//! through the part's nodes alone. With `F_ti = ∂flow_t/∂rate_i` (the flow it draws from node `t`), `E_ti =
//! ∂effort_i/∂x_t` and `Z = G⁻¹` the part's impedance between the nodes at its ports (the step's own factorisation,
//! `G` the Newton matrix), the network part of the port matrix is `C = Eᵀ Z F`. Where `E = F` it is symmetric and
//! positive semidefinite, and the multibody solver can take it exactly as rows, one a node, `F_t · rate`, with the
//! node's pressure `p = −Z (F rate − F rate₀)` their impulse over the step: a ratio coupling with the part's admittance
//! `Z⁻¹` as its compliance. A pump's efficiency makes `E_t = F_t r` (`r` its ratio of shaft torque to ideal torque, `1/η`
//! pumping, `η` motoring, between them in its switch: `kn-net-fluid`, `shaft.rs`); each row takes the geometric mean,
//! `J_ti = sgn(F_ti) √(E_ti F_ti)`, so `Jᵀ Z J` keeps `C`'s rank and its diagonal and leaves only the off-diagonal
//! difference, of the order of `1/η − 1/√η` of the coupling, from one step to the next. A port whose `E_ti F_ti` is
//! not positive (a motor's back-EMF behind its own resistance, a source behind its impedance) has no row there and
//! keeps its old line.

use rayon::prelude::*;

use super::Network;
use super::shares::PARTS_IN_TURN;
use crate::Scalar;

/// A part's ports coupled through its nodes (see the module documentation), found at each solve for every part with
/// two or more such ports.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PortGroup {
    /// Its ports: each one's element ([`crate::Handle::index`]) and the rate it was solved at.
    pub ports: Vec<(usize, f64)>,
    /// Its rows, one a node: each port's coefficient there `J_ti` (its place in [`PortGroup::ports`], the value),
    /// in m³/rad, m² (or A·s/rad) of flow per unit of the port's rate.
    pub rows: Vec<Vec<(usize, f64)>>,
    /// The part's impedance between its rows' nodes, `Z` (row-major, rows by rows): each node's change in potential
    /// per unit of flow injected at each, the step's own `G⁻¹` there.
    pub impedance: Vec<f64>,
    /// Each row's node's potential at the solve (Pa, V), at the step's end.
    pub potentials: Vec<f64>,
    /// The potentials the rows push the ports with over the step, at the rates they were solved at: with `Jᵀ x` the
    /// multibody solver carries that push as their impulse. The step's end's, but where what the ports move is stored
    /// (`network/shares.rs`).
    pub pushes: Vec<f64>,
    /// Each row's node in the network (its index, as [`crate::Node`] numbers them).
    pub nodes: Vec<usize>,
    /// Its part.
    pub(crate) component: usize,
}

/// A port's terminals in its part's solve, its potentials there, its effort at them, and its element.
struct Seat<S: Scalar> {
    element: usize,
    rate: f64,
    /// (local node, flow per unit of rate `F_t`).
    flows: Vec<(usize, f64)>,
    terms: Vec<usize>,
    v: Vec<S>,
    effort: f64,
}

/// The relative size of the step in a potential its effort's slope is read over: well inside a chamber's and a
/// supply's ranges, well above the rounding of either.
const NUDGE: f64 = 1e-6;

impl<S: Scalar> Network<S> {
    /// Finds each part's group from its lines just found, keeping the group of a part whose solve was skipped
    /// (latency, `latency.rs`): its lines are kept from the step that solved it, as it is.
    pub(super) fn group_ports(&mut self) {
        let kept = core::mem::take(&mut self.kept_groups);
        self.groups.clear();
        if !self.grouping {
            return;
        }
        // Each part's lines, found in one sort (a network of thousands of ports and parts: the vehicle's harness), in
        // the order of the parts' first lines.
        let mut by_part: Vec<(usize, usize)> = self.lines.iter().enumerate().map(|(i, l)| (l.component, i)).collect();
        by_part.sort_unstable();
        let mut parts: Vec<(usize, usize, Vec<usize>)> = Vec::new();
        for (part, line) in by_part {
            match parts.last_mut() {
                Some(p) if p.1 == part => p.2.push(line),
                _ => parts.push((line, part, vec![line])),
            }
        }
        parts.sort_unstable_by_key(|p| p.0);
        let asleep = |part: usize| self.components.get(part).is_some_and(|c| c.skipped);
        parts.retain(|(_, part, lines)| lines.len() >= 2 || asleep(*part));
        let of = |(_, part, lines): &(usize, usize, Vec<usize>)| -> Vec<PortGroup> {
            if asleep(*part) {
                return kept.iter().filter(|g| g.component == *part).cloned().collect();
            }
            self.group_of(*part, lines).into_iter().collect()
        };
        // A part with ten cylinders on its manifold takes some twenty microseconds, and a yard has 32 such.
        self.groups = if self.settings.parallel && parts.iter().filter(|p| !asleep(p.1)).count() > PARTS_IN_TURN {
            parts.par_iter().flat_map_iter(of).collect()
        } else {
            parts.iter().flat_map(of).collect()
        };
    }

    /// Part `part`'s group (`lines`: its ports' lines), if it has two or more ports that move charge or oil at its nodes in proportion to their
    /// rates and are pushed there in the same sense, its potentials real.
    fn group_of(&self, part: usize, lines: &[usize]) -> Option<PortGroup> {
        let c = self.components.get(part)?;
        let ctx = &self.ctx;
        let mut seats: Vec<Seat<S>> = Vec::new();
        for line in lines.iter().filter_map(|&i| self.lines.get(i)) {
            let e = self.elements.get(line.element)?;
            let terms = c.elements.binary_search(&line.element).ok().and_then(|i| c.terms.get(i))?.clone();
            let v: Vec<S> = terms.iter().map(|&t| c.x.get(t).copied().unwrap_or(S::ZERO)).collect();
            if v.iter().any(|x| x.parts()[1] != 0.0) {
                return None;
            }
            // The line's right-hand side is the flow it draws per unit of rate, negated (`ports.rs`).
            let mut flows: Vec<(usize, f64)> = Vec::new();
            for &(u, r) in line.rhs.as_slice() {
                let [re, im] = r.parts();
                if im != 0.0 {
                    return None;
                }
                match flows.iter_mut().find(|f| f.0 == u + 1) {
                    Some(f) => f.1 -= re,
                    None => flows.push((u + 1, -re)),
                }
            }
            flows.retain(|f| f.1 != 0.0);
            let effort = e.effort(ctx, &v);
            seats.push(Seat { element: line.element, rate: line.rate, flows, terms, v, effort });
        }
        // Each port's row coefficients: (node, place among the ports, J).
        let mut entries: Vec<(usize, usize, f64)> = Vec::new();
        let mut nudged = Vec::new();
        for (i, s) in seats.iter().enumerate() {
            let Some(e) = self.elements.get(s.element) else { continue };
            for &(node, flow) in &s.flows {
                let Some(k) = s.terms.iter().position(|&t| t == node) else { continue };
                let at = s.v.get(k).map_or(0.0, |x| x.parts()[0]);
                let step = NUDGE * kn_math::det::max(at.abs(), 1.0);
                nudged.clone_from(&s.v);
                // Every terminal on this node moves (a port may have two on one node).
                for (x, &t) in nudged.iter_mut().zip(&s.terms) {
                    if t == node {
                        *x += S::real(step);
                    }
                }
                let slope = (e.effort(ctx, &nudged) - s.effort) / step;
                let product = slope * flow;
                if product > 0.0 && product.is_finite() {
                    entries.push((node, i, flow.signum() * kn_math::det::sqrt(product)));
                }
            }
        }
        let mut nodes: Vec<usize> = entries.iter().map(|e| e.0).collect();
        nodes.sort_unstable();
        nodes.dedup();
        let mut ports: Vec<usize> = entries.iter().map(|e| e.1).collect();
        ports.sort_unstable();
        ports.dedup();
        if ports.len() < 2 {
            return None;
        }
        let rows: Vec<Vec<(usize, f64)>> =
            nodes.iter().map(|&n| entries.iter().filter(|e| e.0 == n).map(|&(_, i, j)| (i, j)).collect()).collect();
        let impedance = impedance(c, &nodes)?;
        let potentials = nodes.iter().map(|&t| c.x.get(t).map_or(0.0, |x| x.parts()[0])).collect();
        let ports = seats.iter().map(|s| (s.element, s.rate)).collect();
        let ends = nodes.iter().map(|&t| c.x.get(t).copied().unwrap_or(S::ZERO)).collect::<Vec<S>>();
        let nodes: Vec<usize> =
            nodes.iter().map(|&t| t.checked_sub(1).and_then(|k| c.nodes.get(k)).copied()).collect::<Option<_>>()?;
        let pushes = nodes.iter().zip(ends).map(|(&n, end)| self.shares.push(n).unwrap_or(end).parts()[0]).collect();
        Some(PortGroup { ports, rows, impedance, potentials, pushes, nodes, component: part })
    }

    /// Whether each solve finds its parts' groups ([`Network::port_groups`]): off until asked for, as only a caller
    /// that couples them in its multibody step uses them, and finding them takes a back-substitution a node of each
    /// part with two or more ports (64 parts of 11 motors each in the vehicle's AC network doubled its network time).
    pub fn find_port_groups(&mut self, on: bool) {
        self.grouping = on;
    }

    /// Each part's group of ports over the step just solved (see [`PortGroup`]), in the order of the parts' first
    /// ports.
    #[must_use]
    pub fn port_groups(&self) -> &[PortGroup] {
        &self.groups
    }

    /// The potentials at every group's nodes, in the groups' order: read at the commit once the ports' motion has
    /// moved them along the step's linearisation, which is where the multibody solver's rows put them.
    pub(super) fn group_potentials(&self) -> Vec<f64> {
        let at = |n: &usize| self.x.get(*n).map_or(f64::NAN, |x| x.parts()[0]);
        self.groups.iter().flat_map(|g| g.nodes.iter().map(at)).collect()
    }

    /// The commit's departure from the rows' line (see [`Network::departure`]), from the potentials the
    /// linearisation gave (`linearised`, [`Network::group_potentials`]) and those the commit ends with.
    pub(super) fn note_departure(&mut self, linearised: &[f64]) {
        let mut worst = 0.0_f64;
        let mut at = linearised.iter();
        for g in &self.groups {
            for (&n, &solved) in g.nodes.iter().zip(&g.potentials) {
                let Some(&line) = at.next() else { break };
                let end = self.x.get(n).map_or(f64::NAN, |x| x.parts()[0]);
                let floor = self.domains.get(n).map_or(0.0, |d| DEPARTURE_FLOOR * d.potential_tolerance());
                let ratio = (end - line).abs() / kn_math::det::max((line - solved).abs(), floor);
                // A potential that is not finite departs without bound.
                worst = if ratio.is_nan() { f64::INFINITY } else { kn_math::det::max(worst, ratio) };
            }
        }
        self.departure = worst;
    }

    /// How far the last commit landed from the line the step's ports were coupled on, at its groups' nodes: the
    /// largest move of its Newton finish from the potentials the step's linearisation gave at the ports' motion, as
    /// a multiple of the move the linearisation itself made from the solve (at least [`DEPARTURE_FLOOR`] times the
    /// node's potential tolerance). Small where the part is near linear over the ports' motion; past one where the
    /// motion crossed a valve's or a relief's opening, which the multibody solver's rows did not see. Zero without
    /// groups.
    #[must_use]
    pub fn departure(&self) -> f64 {
        self.departure
    }
}

/// The least move a departure is measured against, in multiples of a node's potential tolerance: a hundredth of a
/// bar in oil (1e3 Pa), 1e-4 V. Below it the linearisation's move is the Newton finish's own convergence.
const DEPARTURE_FLOOR: f64 = 1e5;

/// The part's `G⁻¹` between `nodes` (local nodes, none the reference), row-major: a unit flow solved at each, read at
/// all of them, with the step's own factorisation (`Lu::inverse_at`, over their paths alone). `None` if any is not
/// finite or real.
fn impedance<S: Scalar>(c: &super::component::Component<S>, nodes: &[usize]) -> Option<Vec<f64>> {
    let at: Vec<usize> = nodes.iter().filter_map(|&t| t.checked_sub(1)).collect();
    let mut z = Vec::new();
    c.lu.inverse_at(&at, &mut z);
    z.iter()
        .map(|x| {
            let [re, im] = x.parts();
            (im == 0.0 && re.is_finite()).then_some(re)
        })
        .collect()
}
