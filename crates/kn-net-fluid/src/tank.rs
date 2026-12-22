//! A vented tank: its outlet at the bottom sees the liquid's head, `p = ρ g h`, and the tank's contents rise and
//! fall with the flows through it (continuity). The outlet fitting is a stiff linear conductance.
//!
//! A real tank has a fitting for each line (the suction, each return, each relief's drain), all in one body of oil.
//! [`Tank::port`] is one such fitting on a store the network keeps ([`Network::add_store`]): each fitting passes its
//! own line's flow against the head the contents left at the last commit, and the network sums every fitting's flow
//! into the contents. One outlet shared by every line put their summed flow through one fitting, `Σq / G` above the
//! head (0.5 bar at 5 L/s), and joined every pump's circuit into one part of the network to be solved together; the
//! head is the last commit's either way, so the fittings do not couple within a step.

use kn_units::{CubicMeters, Meters, Pascals, SquareMeters};

use super::Fluid;
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Network, Node, Store};

/// Standard gravity, m/s² (ISO 80000-3).
const G: f64 = 9.806_65;
/// The outlet fitting's conductance, m³/(s·Pa).
const OUTLET: f64 = 1e-7;

/// A vented tank with one outlet, or one fitting on a tank the network keeps as a store.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Tank {
    terminals: [Node; 1],
    floor: SquareMeters,
    capacity: CubicMeters,
    contents: CubicMeters,
    density: f64,
    /// The store it is a fitting of, and what it has passed into it since the network last took it.
    store: Option<Store>,
    moved: f64,
}

impl Tank {
    /// A tank of `floor` area and `capacity`, holding `contents` of `fluid`, with one outlet.
    #[must_use]
    pub fn new(outlet: Node, floor: SquareMeters, capacity: CubicMeters, contents: CubicMeters, fluid: Fluid) -> Self {
        Self { terminals: [outlet], floor, capacity, contents, density: fluid.density.value(), store: None, moved: 0.0 }
    }

    /// One fitting, at `outlet`, of the tank of `floor` area and `capacity` whose oil the network keeps as `store`
    /// (made with that capacity and its contents: [`Network::add_store`]).
    #[must_use]
    pub fn port(
        outlet: Node,
        store: Store,
        net: &Network<f64>,
        floor: SquareMeters,
        capacity: CubicMeters,
        fluid: Fluid,
    ) -> Self {
        let contents = CubicMeters::new(net.store(store));
        Self { store: Some(store), ..Self::new(outlet, floor, capacity, contents, fluid) }
    }

    /// The liquid's depth.
    #[must_use]
    pub fn level(&self) -> Meters {
        self.contents / self.floor
    }

    /// The liquid it holds.
    #[must_use]
    pub fn contents(&self) -> CubicMeters {
        self.contents
    }

    /// Its fill, 0 to 1.
    #[must_use]
    pub fn fill(&self) -> f64 {
        self.contents / self.capacity
    }

    /// The head at its outlet.
    #[must_use]
    pub fn head(&self) -> Pascals {
        Pascals::new(self.density * G * self.level().value())
    }

    /// Takes up to `volume` straight out of it: a spill, or what an engine burns of its own oil. A fitting on a store the
    /// network keeps gives nothing this way.
    pub fn take(&mut self, volume: CubicMeters) -> CubicMeters {
        if self.store.is_some() {
            return CubicMeters::ZERO;
        }
        let taken = volume.clamp(CubicMeters::ZERO, self.contents);
        self.contents -= taken;
        taken
    }

    fn flow(&self, p: f64) -> f64 {
        let q = OUTLET * (p - self.head().value());
        // An empty tank delivers nothing: only inflow is allowed.
        if self.contents.value() <= 0.0 { kn_math::det::max(q, 0.0) } else { q }
    }
}

impl Element<f64> for Tank {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.flow(at(v, 0));
        let g = if self.contents.value() <= 0.0 && q <= 0.0 { 0.0 } else { OUTLET };
        shunt(flows, jac, 1, 0, q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let q = self.flow(at(v, 0));
        self.pass(ctx, q);
    }

    fn commit_linear(&mut self, ctx: &Ctx, from: &[f64], v: &[f64]) {
        let p0 = at(from, 0);
        let q0 = self.flow(p0);
        let g = if self.contents.value() <= 0.0 && q0 <= 0.0 { 0.0 } else { OUTLET };
        self.pass(ctx, q0 + g * (at(v, 0) - p0));
    }

    fn store(&self) -> Option<Store> {
        self.store
    }

    fn take_stored(&mut self) -> f64 {
        core::mem::take(&mut self.moved)
    }

    fn set_store(&mut self, contents: f64) {
        self.contents = CubicMeters::new(contents);
    }
}

impl Tank {
    /// Passes `q` over the step into its store, or its own contents.
    fn pass(&mut self, ctx: &Ctx, q: f64) {
        if self.store.is_some() {
            self.moved += q * ctx.dt.value();
        } else {
            self.contents =
                (self.contents + CubicMeters::new(q * ctx.dt.value())).clamp(CubicMeters::ZERO, self.capacity);
        }
    }
}
