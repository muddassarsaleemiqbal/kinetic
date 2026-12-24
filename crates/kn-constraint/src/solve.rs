//! Soft projected Gauss-Seidel over the rows (Catto, "Solver2D", 2024): each row is a stiff spring-damper of
//! frequency `f` and damping ratio `ζ` while biased, then relaxed rigidly without bias so the position correction
//! adds no energy.

use kn_body::profile::phase;
use kn_math::det::max;

use super::block::Block;
use super::rows::{CONTACT_DAMPING, Kind, NO_FAST, Owner, Row, Side, contact_hertz, row_trees, sources};
use crate::Scene;
use crate::held::persisted;
use crate::part::Part;
use crate::view::View;
use kn_articulation::{JointPlace, Source, Tree};
use kn_body::Sv;

mod chain;
mod cluster;
mod contact;

mod disk;
mod jammed;
mod near;
pub(crate) use near::Among;
#[cfg(test)]
mod tests;
pub(crate) use chain::Chain;
use contact::{SETTLED, Sweep};
pub(crate) use disk::disk_block;

/// The largest speed at which overlap is pushed out, in m/s, where a body has none of its own (`BodyEntry::push_out`).
pub(crate) const MAX_PUSH: f64 = 3.0;

/// The most turns the contacts and the joint blocks take in one pass of a part where a block's rows stand on a tree a
/// contact's rows stand on too (`Part::sweep`).
const AGREE_TURNS: usize = 8;
/// The same where a spring too stiff for the substep to follow is among a block's rows ([`Part::hangs_stiff`]): what the turns
/// leave between them is a small speed, and to such a spring a large force. A 100 kg leg between the ground and a stop of 47
/// radians a substep went back and forth between the two, 3 m/s and then 9.5, until it was thrown (decisions §1227).
const STIFF_TURNS: usize = 64;
/// The joint blocks agree with the contacts once a solve of them changes no row's own velocity by more than this, in m/s
/// (rad/s on a joint's coordinate): a micrometre a second.
const AGREED: f64 = 1e-6;

/// A row whose response `J M⁻¹ Jᵀ` is below this fraction of its sides' responses as free bodies moves nothing: what
/// is left is rounding in a direction its joints block. Ω's product is rounding linear in `ε` there (the round 11b
/// review, finding 3), of order `ε` times the free response, measured at 1e-16 of it (a 1.25 mg foam lever: 8e-11
/// against 8e5; a 10 g steel one: 1e-14 against 100): an absolute cutoff of 1e-12 let the foam lever's thrust face
/// push with a mass of up to 1e12 along its hinge's axis and spin it at 7 rad/s. A real row can be far below its
/// lightest side's free response, though: a 1 g part on a slider on a 50 t turntable meets a stop across its slider
/// with `r² / I`, 4e-13 of the part's own, and at 1e-12 the turntable swept the part through the stop (the round 12
/// review, risk 8). So a hundred times rounding: 1e-14.
pub(super) const BLOCKED: f64 = 1e-14;

/// A soft constraint's coefficients for a substep `h` (Catto 2024, "soft step").
#[derive(Clone, Copy, Debug)]
pub(crate) struct Soft {
    pub(crate) bias_rate: f64,
    pub(crate) mass_scale: f64,
    pub(crate) impulse_scale: f64,
}

impl Soft {
    pub(crate) fn new(hertz: f64, zeta: f64, h: f64) -> Self {
        let omega = core::f64::consts::TAU * hertz;
        let a1 = 2.0 * zeta + h * omega;
        let a2 = h * omega * a1;
        let a3 = 1.0 / (1.0 + a2);
        Self { bias_rate: omega / a1, mass_scale: a2 * a3, impulse_scale: a3 }
    }

    pub(super) const RIGID: Self = Self { bias_rate: 0.0, mass_scale: 1.0, impulse_scale: 0.0 };

    /// The soft step for a row of which only the share `s` of its effective mass `m` is its bodies' own inertia, the
    /// rest the joint springs' armature (`Row::share`): the spring and damper of a contact on the inertia `s m` alone,
    /// `k = s m ω²` and `c = 2 ζ s m ω`, met by the row's whole mass `m`. In Catto's terms for a spring of `k` and `c`
    /// ("Soft constraints: reinventing the spring", GDC 2011), the bias rate `k / (c + h k)` is as it was and
    /// `h (c + h k) / m` is `s` times what it was, so the softness's `h ω (2 ζ + h ω)` is scaled by `s`. A spring's
    /// armature `¼ H² k_j` stands for the spring within the step (`kn-articulation`, `compliance`), not for inertia:
    /// counted in the contact's stiffness, the contact grew as stiff as the spring and pushed an overlap out at its
    /// own rate whatever the spring held, winding it (decisions §106, §151).
    pub(crate) fn shared(self, s: f64) -> Self {
        if s >= 1.0 || self.impulse_scale <= 0.0 {
            return self;
        }
        let a2 = max(s, 0.0) * self.mass_scale / self.impulse_scale;
        let a3 = 1.0 / (1.0 + a2);
        Self { bias_rate: self.bias_rate, mass_scale: a2 * a3, impulse_scale: a3 }
    }
}

impl Part<'_> {
    /// `J v` for a row, the trees' pending impulses included (`kn-articulation`, `sparse.rs`).
    pub(super) fn row_velocity(&mut self, row: &Row) -> f64 {
        let mut v = 0.0;
        for s in &row.sides {
            v += match *s {
                Side::Still => 0.0,
                Side::Body { tree, link, j, .. } => {
                    self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).0.dot(j))
                }
                Side::Dof { tree, link, j } => self.trees.get_mut(tree).map_or(0.0, |t| t.velocity_at(link).1.dot(j)),
            };
        }
        v
    }

    /// Applies an impulse `lambda` along a row.
    pub(super) fn apply_row(&mut self, row: &Row, lambda: f64) {
        if matches!(row.fast, [Some(_), _]) {
            for &(tree, response) in row.fast.iter().flatten() {
                if let Some(t) = self.trees.get_mut(tree) {
                    let d = response * lambda;
                    t.root_sv += d;
                    if let Some(l) = t.links.first_mut() {
                        l.v += d;
                    }
                }
            }
            return;
        }
        for tree in row_trees(row).into_iter().flatten() {
            let (sources, n) = sources(&row.sides, tree, lambda);
            if let (Some(t), Some(src)) = (self.trees.get_mut(tree), sources.get(..n)) {
                t.push_impulse(src);
            }
        }
    }

    /// Adds the impulses pushed on the general solver's trees to their velocities (`kn-articulation`, `sparse.rs`).
    pub(crate) fn flush_trees(&mut self) {
        let general = self.general_trees;
        for (ti, t) in self.trees.mine_mut() {
            if general.binary_search(&ti).is_ok() {
                t.flush();
            }
        }
    }

    /// The row's effective mass, `1 / (J M⁻¹ Jᵀ)`, or 0 if nothing can move.
    /// Sets a row's effective mass and, when its moving sides are all lone bodies, their responses.
    pub(crate) fn prepare_row(&mut self, row: &mut Row) {
        let mut fast = NO_FAST;
        let mut all_lone = true;
        let mut slot = 0;
        for s in &row.sides {
            match *s {
                Side::Still => {}
                Side::Body { tree, j, .. } if self.trees.get(tree).is_some_and(Tree::is_lone) && slot < 2 => {
                    let distinct = fast.iter().flatten().all(|&(other, _)| other != tree);
                    let response = self.trees.get(tree).map_or(Sv::ZERO, |t| t.root_ia_inv.mul_motion(j));
                    if let (true, Some(f)) = (distinct, fast.get_mut(slot)) {
                        *f = Some((tree, response));
                        slot += 1;
                    } else {
                        all_lone = false;
                    }
                }
                _ => all_lone = false,
            }
        }
        if all_lone && slot > 0 {
            let k: f64 = row
                .sides
                .iter()
                .filter_map(|s| match *s {
                    Side::Body { tree, j, .. } => fast.iter().flatten().find(|f| f.0 == tree).map(|f| f.1.dot(j)),
                    _ => None,
                })
                .sum();
            row.mass = if k > 1e-12 { 1.0 / k } else { 0.0 };
            row.share = 1.0;
            row.fast = fast;
        } else {
            row.fast = NO_FAST;
            // A contact row on a tree with no kept impulse waits for its mass until a pass needs it (`mass_of`): most
            // are speculative points across gaps that never close, and the mass costs a pass along each side's path.
            // A joint row has none: its block's matrix holds its response (`block.rs`), and nothing reads its own (scene
            // A's 280 joint rows paid 0.03 ms a step for it).
            let contact = matches!(row.kind, Kind::Normal { .. } | Kind::Friction { .. });
            (row.mass, row.share) = if !contact {
                (0.0, 1.0)
            } else if row.lambda == 0.0 {
                (f64::NAN, 1.0)
            } else {
                self.row_mass(row)
            };
        }
        // A friction direction nothing can move along takes no impulse: the sweeps skip a row of no mass, and one
        // kept from a step when it could move stayed at any normal force, even none, and was read as a load on the
        // joints that block it (round 13 review, finding 8).
        if row.mass == 0.0 && matches!(row.kind, Kind::Friction { .. }) {
            row.lambda = 0.0;
        }
    }

    /// Row `i`'s effective mass, found now if it was left for later (`prepare_row`).
    fn mass_of(&mut self, rows: &mut [Row], i: usize) -> f64 {
        let Some(row) = rows.get(i).copied() else { return 0.0 };
        if !row.mass.is_nan() {
            return row.mass;
        }
        let (mass, share) = self.row_mass(&row);
        if let Some(r) = rows.get_mut(i) {
            (r.mass, r.share) = (mass, share);
        }
        mass
    }

    /// The one link a row moves, if every side of it that moves is a body side on that link of a tree the general
    /// solver steps (not a lone body, whose response is its inverse inertia already), and the row's summed direction
    /// there.
    fn single_link(&self, row: &Row) -> Option<(usize, usize, Sv)> {
        let mut found: Option<(usize, usize, Sv)> = None;
        for s in &row.sides {
            match *s {
                Side::Still => {}
                Side::Body { tree, link, j, .. } => match found {
                    None => found = Some((tree, link, j)),
                    Some((t, l, sum)) if t == tree && l == link => found = Some((t, l, sum + j)),
                    Some(_) => return None,
                },
                Side::Dof { .. } => return None,
            }
        }
        found.filter(|&(tree, ..)| self.trees.get(tree).is_some_and(|t| !t.is_lone()))
    }

    /// A row's effective mass `1 / (J M⁻¹ Jᵀ)` (0 if nothing can move) and, for a contact's normal, the share of it
    /// that is its bodies' own inertia rather than the joint springs' armature (`Row::share`; 1 for any other row).
    /// The response to a unit impulse along the row, `Δq̇ = M⁻¹ Jᵀ`, has `Δq̇ᵀ M Δq̇ = J M⁻¹ Jᵀ`, of which the springs'
    /// armature holds `Σ Aᵢ |Δq̇ᵢ|²` (`kn-articulation`, `spring_energy`); the rest, over the whole, is the bodies'
    /// share. As `1 / (J M⁻¹ Jᵀ)` is the least `q̇ᵀ M q̇` with `J q̇ = 1`, the bodies' inertia so found is at least the
    /// row's mass with the armature taken out of the tree and at most the mass with it in (minimum principles: Strang,
    /// *Linear Algebra and Its Applications*, 4th ed., §6.4): it is the inertia the row's push sets moving, less what
    /// moves only as the spring's stand-in.
    pub(crate) fn row_mass(&mut self, row: &Row) -> (f64, f64) {
        let normal = matches!(row.kind, Kind::Normal { .. });
        // A row on one link alone: `1 / (Jᵀ Ω J)` from the link's operational-space inverse inertia (`kn-articulation`,
        // `omega.rs`), the same as the response along its path to the root, to rounding.
        if let Some((tree, link, j)) = self.single_link(row) {
            let (k, free) =
                self.trees.get(tree).map_or((0.0, 0.0), |t| (j.dot(t.omega_mul(link, j)), t.free_response(link, j)));
            let answer = kn_math::det::max(k, self.jammed(row));
            let mass = if k > 0.0 && k > BLOCKED * free { 1.0 / answer } else { 0.0 };
            let share = if normal && mass > 0.0 { self.link_share(tree, link, j) } else { 1.0 };
            return (mass, if normal { self.own_share(row, mass, share) } else { share });
        }
        let h = self.substep();
        let free = self.free_scale(row);
        let (mut k, mut springs) = (0.0, 0.0);
        for tree in row_trees(row).into_iter().flatten() {
            let (sources, n) = sources(&row.sides, tree, 1.0);
            let Some(t) = self.trees.get_mut(tree) else { continue };
            let src = sources.get(..n).unwrap_or(&[]);
            // The response along the row's own paths to the root: its links are all it reads.
            let mut span = core::mem::take(&mut t.path);
            t.span(
                src.iter().map(|s| match *s {
                    Source::Link(i, _) | Source::Joint(i, _) => i,
                }),
                &mut span,
            );
            t.respond(&span, src);
            if normal {
                springs += t.spring_energy(&span, h);
            }
            t.path = span;
            for s in &row.sides {
                k += match *s {
                    Side::Body { tree: tt, link, j, .. } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dv.dot(j))
                    }
                    Side::Dof { tree: tt, link, j } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dqd.dot(j))
                    }
                    _ => 0.0,
                };
            }
        }
        let floor = free.map_or(1e-12, |f| BLOCKED * f);
        let jammed = if free.is_some() { self.jammed(row) } else { 0.0 };
        if k > 0.0 && k > floor {
            let mass = 1.0 / kn_math::det::max(k, jammed);
            let share = bodies_share(springs, k);
            (mass, if normal { self.own_share(row, mass, share) } else { share })
        } else {
            (0.0, 1.0)
        }
    }

    /// The share of a contact's `mass` its stiffness is reckoned from: its bodies' own, `share`, and no more than the
    /// mass it parts (`jammed.rs`).
    fn own_share(&self, row: &Row, mass: f64, share: f64) -> f64 {
        match self.stiffest(row) {
            Some(most) if share * mass > most => most / mass,
            _ => share,
        }
    }

    /// The bodies' share of a contact's normal on one link of `tree` along `j` ([`Self::row_mass`]), from its response
    /// along the link's path to the root, found only where a spring on that path can hold some of it.
    fn link_share(&mut self, tree: usize, link: usize, j: Sv) -> f64 {
        let h = self.substep();
        let Some(t) = self.trees.get_mut(tree) else { return 1.0 };
        let mut span = core::mem::take(&mut t.path);
        t.span([link], &mut span);
        let share = if t.springs_on(&span) {
            t.respond(&span, &[Source::Link(link, j)]);
            let k = t.links.get(link).map_or(0.0, |l| l.dyn_.dv.dot(j));
            bodies_share(t.spring_energy(&span, h), k)
        } else {
            1.0
        };
        t.path = span;
        share
    }

    /// The sum of a row's body sides' responses as free bodies ([`Tree::free_response`]), or `None` if a side is a
    /// joint's own degree of freedom, whose rows keep an absolute cutoff.
    fn free_scale(&self, row: &Row) -> Option<f64> {
        let mut free = 0.0;
        for s in &row.sides {
            match *s {
                Side::Still => {}
                Side::Body { tree, link, j, .. } => {
                    free += self.trees.get(tree).map_or(0.0, |t| t.free_response(link, j))
                }
                Side::Dof { .. } => return None,
            }
        }
        Some(free)
    }

    /// Applies every row's kept impulse.
    /// A row held through the free motion (a loop joint's linear row, a contact's) skips the trees that held it (`held.rs`).
    /// Each tree's impulses go up it in one push, not one a row: there is no read between them, so by linearity the
    /// pending sums are the same, to rounding (spike `train`).
    pub(crate) fn warm_start(&mut self, rows: &[Row]) {
        let mut all: Vec<(usize, Source)> = Vec::new();
        for row in rows {
            if row.lambda == 0.0 {
                continue;
            }
            let holds = row.held != 0.0 && row_trees(row).into_iter().flatten().any(|t| self.holds(t));
            if matches!(row.fast, [Some(_), _]) && !holds {
                self.apply_row(row, row.lambda);
                continue;
            }
            for tree in row_trees(row).into_iter().flatten() {
                let lambda =
                    if holds && self.applied_in_free_motion(row, tree) { row.lambda - row.held } else { row.lambda };
                if lambda == 0.0 {
                    continue;
                }
                let (sources, n) = sources(&row.sides, tree, lambda);
                all.extend(sources.iter().take(n).map(|&s| (tree, s)));
            }
        }
        self.push_all(all);
    }

    /// Gives each of `pushes`' rows its impulse.
    pub(crate) fn push_rows<'r>(&mut self, pushes: impl Iterator<Item = (&'r Row, f64)>) {
        let mut all: Vec<(usize, Source)> = Vec::new();
        for (row, lambda) in pushes.filter(|p| p.1 != 0.0) {
            if matches!(row.fast, [Some(_), _]) {
                self.apply_row(row, lambda);
                continue;
            }
            for tree in row_trees(row).into_iter().flatten() {
                let (sources, n) = sources(&row.sides, tree, lambda);
                all.extend(sources.iter().take(n).map(|&s| (tree, s)));
            }
        }
        self.push_all(all);
    }

    /// Gives each tree its impulses of `all` in one push: there is no read between them.
    fn push_all(&mut self, mut all: Vec<(usize, Source)>) {
        all.sort_by_key(|&(tree, _)| tree);
        let mut batch: Vec<Source> = Vec::new();
        for same in all.chunk_by(|a, b| a.0 == b.0) {
            batch.clear();
            batch.extend(same.iter().map(|&(_, s)| s));
            if let Some(t) = same.first().and_then(|&(t, _)| self.trees.get_mut(t)) {
                t.push_impulse(&batch);
            }
        }
    }

    /// The rows' pass, with position correction (`bias`) or without (relaxing): sweeps until the contacts' velocities
    /// settle (`SETTLED`, at most `Settings::contact_sweeps`). One sweep a pass, as the soft step has it (Catto,
    /// "Solver2D", 2024), left a contact's points solved one after another short of their answer and leaning: a welded
    /// pair of cubes sliding at 3 m/s read 1e-2 rad/s of yaw and a sideways weld load four times what it read at
    /// 12 m/s, and at rest 2 mm/s of velocity its pose never showed (#90).
    /// The joint rows are then solved exactly, block by block, so a gear train ends each pass in mesh.
    ///
    /// Where a block's rows stand on a tree a contact's rows stand on too, the contacts are swept again against the
    /// blocks' answer, and the blocks solved again against theirs, until the blocks' answer stands (`AGREED`) or for
    /// `AGREE_TURNS` turns (`STIFF_TURNS` with a stiff spring among them): block Gauss-Seidel between the two sets (Saad, *Iterative Methods for Sparse Linear
    /// Systems*, 2nd ed., 2003, chapter 4, block relaxation; over contacts, Jean, "The non-smooth contact dynamics
    /// method", *CMAME* 177, 1999), each set solved as before, the contacts' later sweeps once each. Solved once each, a
    /// pass left them disagreeing (issue #132). The contacts were solved against the blocks' kept impulses, which are
    /// the other pass's: a compliant row gives half its substep's impulse while biased and the whole while relaxing
    /// (`external.rs`), and a drive's kept impulse was about twice its biased answer. The blocks then moved what the
    /// contacts had just stopped, after the friction had settled: a pushed person's stance foot, the drives on the
    /// tree above it, slid 6 mm at 1 to 2 cm/s while its friction stood at about a tenth of its load, pointing the way
    /// it slid (`kn-physics`, `tests/pushed_foot.rs`).
    pub(crate) fn sweep(&mut self, rows: &mut [Row], blocks: &mut [Block], bias: bool) {
        let h = self.substep();
        let contact = Soft::new(contact_hertz(h, self.contact_scale()), CONTACT_DAMPING, h);
        let first_contact = first_contact(rows);
        // In the relaxing sweep a block's answer from the biased one still holds unless a velocity it reads has
        // changed since: a contact row here, or the packed solver's relaxing pass on a body it shares.
        // Each of the part's trees, by its slot.
        let mut touched = if bias { Vec::new() } else { vec![false; self.trees.len()] };
        for &t in self.shared_trees {
            if let Some(slot) = self.trees.slot(t).and_then(|s| touched.get_mut(s)) {
                *slot = true;
            }
        }
        // A run of consecutive rows each on one link, the links a handle and its children (a wagon's chassis and its
        // wheels: a normal and two friction rows a point), is solved against the cluster's exact local response: one
        // read at the handle, each row's velocity and impulse local, and the members' impulses pushed up the tree
        // once when it ends (`solve/cluster.rs`); a cluster's read and push go along the chain of handles from the
        // last one where the next is its child or its parent (`solve/chain.rs`), so a sweep along a train of wagons
        // pays a step a wagon, not a walk to the root and back. The rows' order is unchanged and the velocities are
        // the same, to rounding: a push and a read along the path to the root each row cost the solve nine tenths of
        // a 100,000-part vehicle's physics (decisions §26); the clusters and the chain took the train's physics from
        // 3.26 to 1.22 ms a step (spike `train`, decisions §34).
        let turns = if self.blocks_reach_contacts(rows, blocks, first_contact) { STIFF_TURNS } else { 1 };
        let kept = blocks.first_mut().and_then(|b| b.near.take());
        let mut near = if turns > 1 { self.near(rows, (first_contact, blocks), (contact, bias), kept) } else { None };
        if let Some(near) = &mut near {
            let _ = self.read_near(rows, near);
        }
        let mut taken = 0_u64;
        for turn in 0..turns {
            taken += 1;
            // The normals settle first, the friction held as it stands (last step's, or none), and then the normals and
            // the friction together: one stagger of a staggered projection (Kaufman, Sueda, James and Pai, "Staggered
            // projections for frictional contact in multibody systems", ACM TOG 27(5), 2008), which solves the normal
            // problem with the friction fixed, then the friction with the normals fixed. Swept together from the
            // start, a point's friction took up the slip the points solved before it left in the others before their
            // pushes took it back, and kept it: a rigid wagon laid on its eight tread points held each wheel toward its
            // middle by 0.37 of its weight, a pair of pushes nothing applied, and its rims read it as a sideways bend
            // (#107).
            let once = turn > 0;
            let before = near.as_ref().and_then(|near| near.stands(rows, blocks));
            if let Some(near) = &mut near {
                let once = once && !near.together();
                self.sweep_near(rows, near, &mut touched, once);
            } else {
                let mut st = Sweep { h, contact, bias, cl: None, second: None, touched, friction: false, once };
                self.sweep_contacts(rows, first_contact, &mut st);
                st.friction = true;
                self.sweep_contacts(rows, first_contact, &mut st);
                let mut cl;
                Sweep { cl, touched, .. } = st;
                self.end_cluster(&mut cl);
                self.chain_commit();
            }
            let changed =
                phase("sweep.blocks", || self.solve_blocks(rows, blocks, h, (!bias).then_some(touched.as_mut_slice())));
            // Blocks that share a tree have each answered before the next: once more, so that what is left between them is not taken
            // for the contacts'.
            let apart = match &near {
                Some(near) if near.shared() => {
                    let again = phase("sweep.blocks", || {
                        self.solve_blocks(rows, blocks, h, (!bias).then_some(touched.as_mut_slice()))
                    });
                    again <= AGREED
                }
                near => near.as_ref().is_some_and(near::Near::together),
            };
            let off = near.as_mut().map(|near| self.read_near(rows, near));
            // The blocks' answer stood: the contacts took it already. Or it left the contacts as they reckoned, and the blocks
            // stand by it.
            if changed <= AGREED || apart && off.is_some_and(|off| off <= AGREED) {
                break;
            }
            if let (Some(near), Some(off)) = (near.as_mut().filter(|near| near.together()), off) {
                self.keep_or_undo(rows, (near, blocks), (before, off), &mut touched);
            }
            if turn + 1 >= AGREE_TURNS && !blocks.iter().any(|b| self.hangs_stiff(rows, b)) {
                break;
            }
            if let Some(near) = near.as_mut().filter(|near| near.together()) {
                self.answer_near(rows, near, blocks, !bias);
            }
        }
        if kn_body::profile::ENABLED && turns > 1 {
            kn_body::profile::count("contacts beside blocks: turns", taken);
        }
        if let (Some(first), Some(near)) = (blocks.first_mut(), near) {
            first.near = Some(near.into_among());
        }
        self.flush_trees();
    }
}

impl Part<'_> {
    /// Sweeps the contact rows from `first` (the friction rows too if `st.friction`) until no velocity changes by more
    /// than `SETTLED`, at most `contact_sweeps` times: a Gauss-Seidel solve run to its residual rather than a fixed
    /// count, as one sweep left a sliding pair leaning and a wheel's load short through the tree it shares with its
    /// neighbours (#90).
    /// Swept `once`, it stops after one sweep.
    fn sweep_contacts(&mut self, rows: &mut [Row], first: usize, st: &mut Sweep) {
        for _ in 0..if st.once { 1 } else { self.contact_sweeps.max(1) } {
            let mut most = 0.0_f64;
            for k in first..rows.len() {
                most = max(most, self.contact_row(rows, k, st));
            }
            if most <= SETTLED {
                break;
            }
        }
    }

    /// Whether a block's rows stand on a tree that a contact's rows (from `first`) stand on too.
    fn blocks_reach_contacts(&self, rows: &[Row], blocks: &[Block], first: usize) -> bool {
        let contacts = rows.get(first..).unwrap_or(&[]);
        if blocks.is_empty() || contacts.is_empty() {
            return false;
        }
        let mut on = vec![false; self.trees.len()];
        for t in contacts.iter().flat_map(|r| row_trees(r).into_iter().flatten()) {
            if let Some(slot) = self.trees.slot(t).and_then(|s| on.get_mut(s)) {
                *slot = true;
            }
        }
        let touches = |t: usize| self.trees.slot(t).and_then(|s| on.get(s)).copied().unwrap_or(false);
        blocks
            .iter()
            .flat_map(|b| b.rows.iter().filter_map(|&i| rows.get(i)))
            .any(|r| row_trees(r).into_iter().flatten().any(touches))
    }

    /// Applies an impulse `delta` along a row up its trees, and marks them touched.
    fn push(&mut self, row: &Row, delta: f64, touched: &mut [bool]) {
        if delta == 0.0 {
            return;
        }
        self.apply_row(row, delta);
        self.touch(row, touched);
    }

    /// Marks a row's trees touched.
    fn touch(&self, row: &Row, touched: &mut [bool]) {
        for t in row_trees(row).into_iter().flatten() {
            if let Some(slot) = self.trees.slot(t).and_then(|s| touched.get_mut(s)) {
                *slot = true;
            }
        }
    }
}

impl Scene<'_> {
    /// Keeps each row's impulse for the next substep and step.
    pub(crate) fn store_impulses(&mut self, rows: &[Vec<Row>]) {
        let h = View::substep(self);
        for island in rows {
            // Stops, couplings and external rows kept with a loop joint's rows are held only as far as they persisted (`held.rs`).
            let looped = island.iter().any(|r| matches!(r.owner, Owner::Loop { .. } | Owner::Loose { .. }));
            for row in island {
                self.store_impulse(row, h, looped);
            }
        }
    }

    /// Keeps one row's impulse (`store_impulses`), its island `looped` if it has a loop joint's rows.
    fn store_impulse(&mut self, row: &Row, h: f64, looped: bool) {
        match row.owner {
            Owner::Contact { point, axis } => {
                if let Some(p) = self.contacts.points_mut().get_mut(point) {
                    match axis {
                        0 => {
                            let kept = persisted(row.lambda * p.lambda_n, row.lambda * row.lambda);
                            p.blow = if row.lambda == 0.0 { 0.0 } else { 1.0 - kept };
                            p.lambda_n = row.lambda;
                        }
                        k => {
                            if let Some(t) = p.lambda_t.get_mut(k - 1) {
                                *t = row.lambda;
                            }
                        }
                    }
                }
            }
            Owner::Loop { joint, row: r } => {
                if let Some(j) = self.joints.get_mut(joint) {
                    // A linear row's force before, for what persisted (`held.rs`), at its own substep.
                    let step = j.lambda_step;
                    if let (Some(before), Some(&last)) = (j.before.get_mut(r), j.lambda.get(r)) {
                        *before = if step > 0.0 { last / step } else { 0.0 };
                    }
                    if let Some(slot) = j.lambda.get_mut(r) {
                        *slot = row.lambda;
                    }
                    // Set by the last linear row, after the three have read the step before (`loop_rows` builds
                    // them in order).
                    if r == 2 {
                        j.lambda_step = h;
                    }
                }
            }
            Owner::Loose { joint, row: r } => self.store_loose(joint, r, row, h),
            Owner::Limit { joint, upper } => {
                if let Some(j) = self.joints.get_mut(joint) {
                    let at = if upper { 4 } else { 3 };
                    // The force before, at this substep's length (`World::rescale_impulses`).
                    if let (Some(before), Some(&last)) = (j.before.get_mut(at), j.lambda.get(at)) {
                        *before = if h > 0.0 { last / h } else { 0.0 };
                    }
                    if let Some(slot) = j.lambda.get_mut(at) {
                        *slot = row.lambda;
                    }
                    j.persist = looped;
                }
            }
            // A tree joint's is not kept: its slots are its stops'.
            Owner::JointFriction { joint, dof } => {
                if let (Kind::Bounded { max, .. }, Some(slot)) =
                    (row.kind, self.joints.get_mut(joint).and_then(|j| j.slid.get_mut(dof)))
                {
                    *slot = row.lambda.abs() >= max * (1.0 - 1e-9);
                }
                if let Some(j) = self.joints.get_mut(joint).filter(|j| j.place == JointPlace::Loop)
                    && let at = crate::turning::slot(j.desc.kind, dof)
                    && let (Some(slot), Some(before)) = (j.lambda.get_mut(at), j.before.get_mut(at))
                {
                    *before = if h > 0.0 { *slot / h } else { 0.0 };
                    *slot = row.lambda;
                }
            }
            Owner::Rope { rope, segment } => {
                if let Some(s) = self.ropes.get_mut(rope).and_then(|r| r.segments.get_mut(segment)) {
                    s.lambda = row.lambda;
                    s.lambda_step = h;
                    s.slide = match row.kind {
                        Kind::Rope { slide, .. } => slide,
                        _ => 0.0,
                    };
                }
            }
            Owner::Coupling(c) => {
                if let Some(c) = self.couplings.get_mut(c) {
                    match (row.kind, c.compliant.as_deref_mut()) {
                        (Kind::Compliant { row: t, .. }, Some(compliant)) => {
                            if let Some(slot) = compliant.lambda.get_mut(t) {
                                *slot = row.lambda;
                            }
                        }
                        _ => {
                            let kept = persisted(row.lambda * c.lambda, row.lambda * row.lambda);
                            c.let_go = if looped { 1.0 - kept } else { 0.0 };
                            c.lambda = row.lambda;
                        }
                    }
                }
            }
            Owner::External(ei) => self.store_external(ei, row, h, looped),
        }
    }
}

/// A one-sided row's bias and softness: a gap closes at most to zero this substep (speculative), an overlap is
/// pushed out softly while biased, at no more than `push` m/s.
pub(crate) fn speculative(c: f64, h: f64, bias: bool, (soft, push): (Soft, f64)) -> (f64, Soft) {
    if c > 0.0 {
        (c / h, Soft::RIGID)
    } else if bias {
        (max(soft.bias_rate * c, -push), soft)
    } else {
        (0.0, Soft::RIGID)
    }
}

/// The bodies' share of a row's response `k = J M⁻¹ Jᵀ` of which the joint springs' armature holds `springs`
/// ([`Part::row_mass`]), between 0 and 1.
fn bodies_share(springs: f64, k: f64) -> f64 {
    if k > 0.0 && springs > 0.0 { kn_math::det::clamp(1.0 - springs / k, 0.0, 1.0) } else { 1.0 }
}

/// Whether no two blocks stand on one tree.
fn on_trees_of_their_own(blocks: &[Block]) -> bool {
    let mut trees: Vec<usize> = blocks.iter().flat_map(|b| b.spans.iter().map(|(tree, _)| *tree)).collect();
    let all = trees.len();
    trees.sort_unstable();
    trees.dedup();
    trees.len() == all
}

/// The index of the first contact row: the joint rows come first.
pub(crate) fn first_contact(rows: &[Row]) -> usize {
    rows.iter().position(|r| matches!(r.kind, Kind::Normal { .. } | Kind::Friction { .. })).unwrap_or(rows.len())
}
