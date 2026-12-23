//! The table: each beam's load for a unit of each mode, solved once on the frame's own factors.

use kn_math::DVec3;

use super::cut::Cut;
use super::ports::{Common, PointLoad, Port};
use crate::{Frame, JointLoad, Load, Member, Scratch};

/// Modes a port has: its force's three components, then its moment's.
pub(super) const PER_PORT: usize = 6;

/// The turning rate's modes, in order: `ωx²`, `ωy²`, `ωz²`, `ωx ωy`, `ωx ωz`, `ωy ωz`; and the rate each is
/// solved at (the mixed ones at the sum of two axes, then polarised).
const SPIN: [DVec3; 6] =
    [DVec3::X, DVec3::Y, DVec3::Z, DVec3::new(1.0, 1.0, 0.0), DVec3::new(1.0, 0.0, 1.0), DVec3::new(0.0, 1.0, 1.0)];

/// Why a table could not be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfluenceError {
    /// The port with this index stands on a node.
    Port(usize),
    /// A [`Common`] group names a component past 5, fewer than two ports, a port twice or one past the last, or a
    /// port's component already in another group.
    Common(usize),
    /// A reference load acts at no port.
    Reference,
}

/// A case's weight on each of a table's modes ([`Influence::coefficients`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Coefficients(pub(super) Vec<f64>);

/// A frame's influence table (see the module documentation).
#[derive(Clone, Debug)]
pub struct Influence {
    pub(super) ports: Vec<Port>,
    pub(super) common: Vec<Common>,
    /// Modes a beam: six a port, six for the turning rate, and one for each elastic mode's motion.
    pub(super) modes: usize,
    /// Each beam's load for a unit of each mode, beam by beam.
    pub(super) rows: Vec<JointLoad>,
    /// Each beam's section and material.
    pub(super) members: Vec<Member>,
    /// Each beam's utilisation under a unit of each mode, `U(Rⱼ)`, beam by beam.
    pub(super) bounds: Vec<f64>,
    /// The beams in the order the screen visits them, the likeliest to carry the most first, and each tile's
    /// largest bound for each mode.
    pub(super) order: Vec<usize>,
    pub(super) tiles: Vec<f64>,
    /// Per-beam bounds reordered by `order` in SoA tile layout `[tile][mode][TILE]` for contiguous SIMD screening.
    pub(super) tile_bounds: Vec<f64>,
    /// Per-beam influence rows and members reordered sequentially by `order` for cache-local combination.
    pub(super) ordered_rows: Vec<JointLoad>,
    pub(super) ordered_members: Vec<Member>,
    /// The reference case's coefficients, which order the beams.
    pub(super) reference: Coefficients,
    /// How many of the modes, the last, are the frame's elastic modes' motion ([`Influence::vibrate`]), not loads.
    pub(super) vibration: usize,
    /// Each elastic mode's force under a unit of each of the modes before the turning rate's, mode by mode.
    pub(super) forcing: Vec<f64>,
    /// The breaks applied so far, in order.
    pub(super) cuts: Vec<Cut>,
    /// The fingerprint of the frame it was built on ([`Frame::fingerprint`]).
    pub(super) frame: u64,
}

/// A unit of component `k` (0 to 2 force, 3 to 5 moment).
fn unit(k: usize) -> (DVec3, DVec3) {
    let axis = [DVec3::X, DVec3::Y, DVec3::Z].get(k % 3).copied().unwrap_or(DVec3::ZERO);
    if k < 3 { (axis, DVec3::ZERO) } else { (DVec3::ZERO, axis) }
}

impl Influence {
    /// The table of `frame` for loads at `ports` (frame coordinates), with the modes `common` shares, its beams
    /// visited in the order of their bound under `reference` (the scene's usual loads, which only speeds the
    /// screen).
    ///
    /// # Errors
    ///
    /// See [`InfluenceError`].
    pub fn new(
        frame: &Frame,
        ports: &[DVec3],
        common: Vec<Common>,
        reference: &[PointLoad],
    ) -> Result<Self, InfluenceError> {
        let ports: Vec<Port> = ports
            .iter()
            .enumerate()
            .map(|(i, &at)| Port::new(frame, at).ok_or(InfluenceError::Port(i)))
            .collect::<Result<_, _>>()?;
        check_common(&common, ports.len())?;
        let modes = PER_PORT * ports.len() + SPIN.len();
        let mut cases: Vec<(Vec<Load>, DVec3)> =
            unit_loads(frame, &ports, &common).into_iter().map(|l| (l, DVec3::ZERO)).collect();
        cases.extend(SPIN.iter().map(|&w| (Vec::new(), w)));
        let solve: Vec<(&[Load], DVec3, DVec3)> =
            cases.iter().map(|(loads, w)| (loads.as_slice(), *w, DVec3::ZERO)).collect();
        let columns = frame.member_loads_many(&solve, &mut Scratch::default());
        let beams = frame.beam_count();
        let mut rows = Vec::with_capacity(beams * modes);
        for b in 0..beams {
            let start = rows.len();
            rows.extend(columns.iter().map(|(loads, _)| loads.get(b).copied().unwrap_or_default()));
            polarise(rows.get_mut(start + PER_PORT * ports.len()..).unwrap_or_default());
        }
        let members = (0..beams).filter_map(|b| frame.beam(b).map(|beam| beam.member)).collect();
        let mut table = Self {
            ports,
            common,
            modes,
            rows,
            members,
            bounds: Vec::new(),
            order: Vec::new(),
            tiles: Vec::new(),
            tile_bounds: Vec::new(),
            ordered_rows: Vec::new(),
            ordered_members: Vec::new(),
            reference: Coefficients::default(),
            vibration: 0,
            forcing: Vec::new(),
            cuts: Vec::new(),
            frame: frame.fingerprint(),
        };
        table.reference = table.coefficients(reference, DVec3::ZERO).ok_or(InfluenceError::Reference)?;
        table.index();
        Ok(table)
    }

    /// The table's ports, frame coordinates.
    pub fn ports(&self) -> impl Iterator<Item = DVec3> + '_ {
        self.ports.iter().map(|p| p.at)
    }

    /// `loads` (frame coordinates) with each that acts at a port moved to it ([`Influence::coefficients`]): what a
    /// direct solve of the same case spreads, so that it and the table answer the same loads.
    #[must_use]
    pub fn at_ports(&self, loads: &[PointLoad]) -> Vec<PointLoad> {
        loads.iter().map(|l| self.ports.iter().find(|p| p.captures(l.at)).map_or(*l, |p| p.moved(l))).collect()
    }

    /// The coefficients of `loads` (frame coordinates) on a frame turning at `omega` (rad/s, frame axes), each load
    /// moved to its port (`ports.rs`); `None` if a load acts at no port: such a case is solved directly.
    #[must_use]
    pub fn coefficients(&self, loads: &[PointLoad], omega: DVec3) -> Option<Coefficients> {
        let mut c = vec![0.0; self.modes];
        for l in loads {
            let p = self.ports.iter().position(|port| port.captures(l.at))?;
            let moved = self.ports.get(p)?.moved(l);
            let slots = c.get_mut(PER_PORT * p..PER_PORT * (p + 1))?;
            for (slot, v) in slots.iter_mut().zip(moved.force.to_array().into_iter().chain(moved.moment.to_array())) {
                *slot += v;
            }
        }
        for g in &self.common {
            let reference = g.ports.last().and_then(|&r| c.get(PER_PORT * r + g.component).copied()).unwrap_or(0.0);
            for (idx, &p) in g.ports.iter().enumerate().take(g.ports.len().saturating_sub(1)) {
                if let Some(slot) = c.get_mut(PER_PORT * p + g.component) {
                    *slot -= g.sign(idx) * reference;
                }
            }
        }
        let [x, y, z] = omega.to_array();
        if let Some(spin) = c.get_mut(PER_PORT * self.ports.len()..) {
            for (slot, v) in spin.iter_mut().zip([x * x, y * y, z * z, x * y, x * z, y * z]) {
                *slot = v;
            }
        }
        Some(Coefficients(c))
    }

    /// Every beam's load for coefficients `c`, in the frame's order; a removed beam's is zero.
    #[must_use]
    pub fn loads(&self, c: &Coefficients) -> Vec<JointLoad> {
        self.rows.chunks_exact(self.modes.max(1)).map(|row| combine(row, &c.0)).collect()
    }

    /// Beam `b`'s load for coefficients `c` ([`Influence::loads`] of one beam); zero past the beams.
    #[must_use]
    pub fn load(&self, b: usize, c: &Coefficients) -> JointLoad {
        let modes = self.modes.max(1);
        self.rows.get(b * modes..(b + 1) * modes).map_or_else(JointLoad::default, |row| combine(row, &c.0))
    }

    /// The bounds, the order the screen visits the beams in, and its tiles, from the rows as they stand.
    pub(super) fn index(&mut self) {
        let modes = self.modes.max(1);
        self.bounds = self
            .rows
            .chunks_exact(modes)
            .zip(&self.members)
            .flat_map(|(row, m)| {
                row.iter().map(|l| {
                    let uses = |l: &JointLoad| m.section.stress(l, &m.material).utilisation;
                    // A brittle member is weaker pulled than pressed, and a mode may come either way round.
                    if m.material.crushes.is_some() {
                        uses(l).max(uses(&JointLoad { force: -l.force, moment: -l.moment }))
                    } else {
                        uses(l)
                    }
                })
            })
            .collect();
        let reference: Vec<f64> = self.reference.0.iter().map(|v| v.abs()).collect();
        let mut keyed: Vec<(f64, usize)> = self
            .bounds
            .chunks_exact(modes)
            .enumerate()
            .filter(|&(b, _)| !self.cuts.iter().any(|c| c.beam == b))
            .map(|(b, bound)| (super::screen::bound(bound, &reference), b))
            .collect();
        keyed.sort_unstable_by(|x, y| y.0.total_cmp(&x.0).then(x.1.cmp(&y.1)));
        self.order = keyed.into_iter().map(|(_, b)| b).collect();
        let tile_size = super::screen::TILE;
        let num_tiles = self.order.len().div_ceil(tile_size);
        let mut tiles = vec![0.0_f64; num_tiles * modes];
        let mut tile_bounds = vec![0.0_f64; num_tiles * modes * tile_size];
        let mut ordered_rows = Vec::with_capacity(self.order.len() * modes);
        let mut ordered_members = Vec::with_capacity(self.order.len());
        for (ti, chunk) in self.order.chunks(tile_size).enumerate() {
            let tile = tiles.get_mut(ti * modes..(ti + 1) * modes).unwrap_or_default();
            for (slot, &b) in chunk.iter().enumerate() {
                if let Some(bound) = self.bounds.get(b * modes..(b + 1) * modes) {
                    for (m, &v) in bound.iter().enumerate() {
                        if let Some(t) = tile.get_mut(m) {
                            *t = kn_math::det::max(*t, v);
                        }
                        if let Some(tb) = tile_bounds.get_mut((ti * modes + m) * tile_size + slot) {
                            *tb = v;
                        }
                    }
                }
                if let Some(row) = self.rows.get(b * modes..(b + 1) * modes) {
                    ordered_rows.extend_from_slice(row);
                }
                if let Some(&mem) = self.members.get(b) {
                    ordered_members.push(mem);
                }
            }
        }
        self.tiles = tiles;
        self.tile_bounds = tile_bounds;
        self.ordered_rows = ordered_rows;
        self.ordered_members = ordered_members;
    }
}

/// A unit of each port's each component, or of a common group's components at all its ports at once: the loads of
/// the table's modes before the turning rate's, in order.
pub(super) fn unit_loads(frame: &Frame, ports: &[Port], common: &[Common]) -> Vec<Vec<Load>> {
    let mut cases = Vec::with_capacity(PER_PORT * ports.len());
    for (p, port) in ports.iter().enumerate() {
        for k in 0..PER_PORT {
            let (force, moment) = unit(k);
            let mut loads = Vec::new();
            match common.iter().find(|g| g.component == k && g.ports.last() == Some(&p)) {
                Some(g) => {
                    for (idx, &q) in g.ports.iter().enumerate() {
                        let s = g.sign(idx);
                        let at = ports.get(q).map_or(port.at, |o| o.at);
                        frame.spread(at, force * s, moment * s, &mut loads);
                    }
                }
                None => frame.spread(port.at, force, moment, &mut loads),
            }
            cases.push(loads);
        }
    }
    cases
}

/// The table's mixed spin columns, solved at the sum of two axes, less the two axes' own: `Q(eᵢ + eⱼ) − Q(eᵢ) −
/// Q(eⱼ) = 2 Qᵢⱼ`, which the coefficient `ωᵢ ωⱼ` weighs.
fn polarise(spin: &mut [JointLoad]) {
    if let [xx, yy, zz, xy, xz, yz] = spin {
        for (mixed, a, b) in [(xy, *xx, *yy), (xz, *xx, *zz), (yz, *yy, *zz)] {
            mixed.force -= a.force + b.force;
            mixed.moment -= a.moment + b.moment;
        }
    }
}

/// `Σ cⱼ Rⱼ`, in the modes' order.
pub(super) fn combine(row: &[JointLoad], c: &[f64]) -> JointLoad {
    let mut out = JointLoad::default();
    for (r, &k) in row.iter().zip(c) {
        out.force += r.force * k;
        out.moment += r.moment * k;
    }
    out
}

/// Whether `common` is a valid set of groups for `ports` ports.
fn check_common(common: &[Common], ports: usize) -> Result<(), InfluenceError> {
    let mut taken = vec![false; ports * PER_PORT];
    for (i, g) in common.iter().enumerate() {
        if g.component >= PER_PORT || g.ports.len() < 2 {
            return Err(InfluenceError::Common(i));
        }
        if !g.signs.is_empty()
            && (g.signs.len() != g.ports.len()
                || g.signs.last().copied() != Some(1)
                || g.signs.iter().any(|&s| s != 1 && s != -1))
        {
            return Err(InfluenceError::Common(i));
        }
        for &p in &g.ports {
            match taken.get_mut(PER_PORT * p + g.component) {
                Some(t) if !*t && p < ports => *t = true,
                _ => return Err(InfluenceError::Common(i)),
            }
        }
    }
    Ok(())
}
