//! The one element interface every domain's elements implement, and the types it speaks in.
//!
//! An element reports, at given terminal potentials, the flow from each terminal's node into it and the Jacobian
//! of those flows. The network turns that into its Newton companion stamp (Ho, Ruehli & Brennan, "The modified nodal
//! approach to network analysis", *IEEE Trans. Circuits Syst.* 22(6), 1975; Nagel, *SPICE2*, UCB/ERL M520, 1975,
//! ch. 4), sums the flows into each node's conservation law, and checks convergence on them. One function gives
//! both the stamp and the residual, so they can never disagree.
//!
//! The interface's numbers are SI values of the element's domain: volts and amperes (phasors for AC), pascals and
//! m³/s, kelvin and watts. Each element's own constructor and readouts are typed with `kn-units`.

use core::any::Any;
use core::marker::PhantomData;

use kn_units::{
    Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons, Radians,
    RadiansPerSecond, Seconds,
};

use crate::Scalar;

/// A node of a network. [`Node::REFERENCE`] is the datum: earth, the tank's atmosphere, or absolute zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct Node(pub(crate) usize);

impl Node {
    /// The reference node, at zero potential.
    pub const REFERENCE: Self = Self(0);

    /// The node's index (0 is the reference).
    #[must_use]
    pub const fn index(self) -> usize {
        self.0
    }
}

/// What flows through a node: it sets the node's units and the solver's tolerances there.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Domain {
    /// Electricity: volts and amperes.
    Electric,
    /// Hydraulic oil: pascals (gauge) and m³/s.
    Hydraulic,
    /// Fuel: pascals (gauge) and m³/s.
    Fuel,
    /// Coolant: pascals (gauge) and m³/s.
    Coolant,
    /// Heat: kelvin and watts.
    Thermal,
    /// Compressed air (any ideal gas): pascals (gauge, the reference is the atmosphere) and kg/s of mass flow.
    Pneumatic,
}

impl Domain {
    /// The potential change below which Newton's method has converged, in SI units.
    pub(crate) const fn potential_tolerance(self) -> f64 {
        match self {
            Self::Electric => 1e-7,
            Self::Hydraulic | Self::Fuel | Self::Coolant | Self::Pneumatic => 1e-2,
            Self::Thermal => 1e-7,
        }
    }

    /// The shunt from a node to the reference that keeps an isolated node (behind an open switch or a shut
    /// valve) from making the matrix singular, in the domain's conductance units (SPICE's `GMIN`; Nagel 1975):
    /// far below any real path, so it moves no reading.
    pub(crate) const fn gmin(self) -> f64 {
        match self {
            Self::Electric => 1e-12,
            Self::Hydraulic | Self::Fuel | Self::Coolant | Self::Pneumatic => 1e-20,
            Self::Thermal => 1e-9,
        }
    }

    /// The part of a node's shunt to the reference scaled to its own diagonal conductance, which keeps the
    /// factorisation's pivots above its rounding (about 2.2e-16 of the diagonal; `network/component.rs`). An electric
    /// node's is in its equations too (see [`Domain::conserves`]), a real current to the reference: at 1e-13 a node
    /// beside a closed 2e4 S contact leaks 2e-9 S, 0.8 µA at 400 V, so some 37,000 such nodes behind one 30 mA
    /// residual-current device before it could read them. At 1e-10, as the conserved domains keep in their matrices
    /// alone, it leaked 0.8 mA at 400 V and 22 mA at 11 kV a node (the round 12 review, risk 7).
    pub(crate) const fn shunt_per_diagonal(self) -> f64 {
        match self {
            Self::Electric => 1e-13,
            Self::Hydraulic | Self::Fuel | Self::Coolant | Self::Thermal | Self::Pneumatic => 1e-10,
        }
    }

    /// Whether its nodes' shunts to the reference are in the matrix alone (`network/component.rs`): a domain whose
    /// quantity is conserved (oil, fuel, coolant, heat) keeps all of it; an electric node keeps SPICE's `GMIN` in its
    /// equations too, with its share of its diagonal ([`Domain::shunt_per_diagonal`]): a leak of nanoamps to
    /// microamps that a floating node behind an open switch needs to converge in a few
    /// iterations (`kn-net-dc` test `a_switched_diode_and_lamp_converge_every_step`).
    pub(crate) const fn conserves(self) -> bool {
        !matches!(self, Self::Electric)
    }

    /// The conservation error that counts as zero, in SI units.
    pub(crate) const fn flow_tolerance(self) -> f64 {
        match self {
            Self::Electric => 1e-6,
            Self::Hydraulic | Self::Fuel | Self::Coolant | Self::Pneumatic => 1e-10,
            Self::Thermal => 1e-4,
        }
    }

    /// Reciprocal of [`Domain::flow_tolerance`], exact power of 10 so residual scaling multiplies instead of dividing.
    pub(crate) const fn inv_flow_tolerance(self) -> f64 {
        match self {
            Self::Electric => 1e6,
            Self::Hydraulic | Self::Fuel | Self::Coolant | Self::Pneumatic => 1e10,
            Self::Thermal => 1e4,
        }
    }
}

/// What the elements see of the step being solved.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ctx {
    /// The step's length (backward Euler for every stored quantity).
    pub dt: Seconds,
    /// The AC network's electrical angular frequency (unused elsewhere).
    pub omega: RadiansPerSecond,
}

/// The kind of mechanical port an element has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortKind {
    /// A shaft: rate in rad/s, effort in N·m.
    Rotary,
    /// A rod: rate in m/s, effort in N.
    Linear,
}

/// Where a mechanical port's joint is and how fast it moves, read from the multibody solver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PortMotion {
    /// A shaft.
    Turning {
        /// Its angle.
        angle: Radians,
        /// Its rate of turn.
        rate: RadiansPerSecond,
    },
    /// A rod.
    Sliding {
        /// Its travel.
        travel: Meters,
        /// Its rate of travel.
        rate: MetersPerSecond,
    },
}

/// The effort a network puts on a mechanical port over the next step, as a straight line in the port's rate: the
/// network's own linearisation at the step's start. Hand it to the multibody solver's joint drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PortDrive {
    /// On a shaft: `τ = torque − damping · ω`.
    Torque {
        /// The torque at zero rate.
        torque: NewtonMeters,
        /// The fall in torque per unit of rate.
        damping: NewtonMeterSecondsPerRadian,
    },
    /// On a rod: `F = force − damping · v`.
    Force {
        /// The force at zero rate.
        force: Newtons,
        /// The fall in force per unit of rate.
        damping: NewtonSecondsPerMeter,
    },
}

/// How an element limits its Newton steps ([`Element::limit`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// It does not: the default.
    None,
    /// It limits, and the network's line search still guards the step: a valve's knee.
    Knee,
    /// Its limit is a junction's own damping, as SPICE's is: a Newton step it limited is taken whole, with no line
    /// search (for the first iterations). The residual at the unlimited potentials reads the exponential where the
    /// junction was not let go, so a line search on it backed a lamp's rectifier off to a thirty-second of each step
    /// and took ten iterations a switching.
    Junction,
}

/// One of an element's branches, by its own terminal indices: what lets a part whose branches form a forest off the
/// reference be solved by eliminating its tree from the leaves (`network/component/radial.rs`).
///
/// A declaration is a promise about [`Element::eval`] at every point: its flows at a branch's terminals depend only on
/// those terminals' potentials, and its Jacobian has no entry between two of its branches. The radial solve checks
/// the promise at each evaluation (the entries between branches exactly zero, a pair's flows and Jacobian of the form
/// below, every conductance real and not negative) and hands the part to the general solver where it fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Branch {
    /// A branch between terminals `a` and `b`: the flow into the element at `a` is the flow out of it at `b`, and its
    /// Jacobian is `g [[1, −1], [−1, 1]]` with `g ≥ 0`, a function of `v_a − v_b` (a resistor, a battery behind its
    /// internal resistance, a diode, a relay's coil or its contact).
    Pair(usize, usize),
    /// Terminal `a`'s flow into the element, to the reference within it, a function of `a`'s potential alone with a
    /// slope `≥ 0` (a heat capacity, convection to still air, a cable's heat terminal carrying the last step's heat).
    Shunt(usize),
}

/// A copy of an element in a box, for any element that is [`Clone`]: a network keeps a part's elements as they were
/// at a step's start while it steps that part in shorter steps of its own (`network::substep`).
pub trait ElementClone<S: Scalar> {
    /// A boxed copy of it.
    fn clone_box(&self) -> Box<dyn Element<S>>;
}

impl<S: Scalar, T: Element<S> + Clone> ElementClone<S> for T {
    fn clone_box(&self) -> Box<dyn Element<S>> {
        Box::new(self.clone())
    }
}

/// An element's save (plan 1.06): every element is plain data that `serde` can write, so a saved network's
/// elements are written with `kn-save` and read back into the same elements of a network built the same way
/// ([`crate::Network::load`]), each into its own type.
pub trait ElementSave {
    /// Writes it.
    ///
    /// # Errors
    ///
    /// If one of its numbers cannot be written (a sequence of unknown length).
    fn save(&self) -> Result<Vec<u8>, kn_save::Error>;
    /// Reads it back from what [`ElementSave::save`] wrote, over itself.
    ///
    /// # Errors
    ///
    /// If `bytes` is not the save of an element of its type.
    fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error>;
}

impl<T: serde::Serialize + serde::de::DeserializeOwned> ElementSave for T {
    fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(self)
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        *self = kn_save::from_bytes(bytes)?;
        Ok(())
    }
}

/// One branch of an element, linearised ([`Element::lines`]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Line<S: Scalar> {
    /// The flow into it at its first terminal.
    pub flow: S,
    /// How that flow grows with the potential across it (a shunt's: with its terminal's potential).
    pub slope: S,
}

/// A network element.
pub trait Element<S: Scalar>: Any + Send + Sync + ElementClone<S> + ElementSave + core::fmt::Debug {
    /// The nodes it connects, in its own terminal order.
    fn terminals(&self) -> &[Node];

    /// At terminal potentials `v`, writes the flow from each terminal's node into the element (`flows[i]`) and
    /// its Jacobian (`jac[i · n + j] = ∂flows[i]/∂v[j]`, `n` terminals). Both arrive zeroed.
    fn eval(&self, ctx: &Ctx, v: &[S], flows: &mut [S], jac: &mut [S]);

    /// [`Element::eval`] told branch by branch: `lines[k]` takes the `k`th of [`Element::branches`] at the potentials
    /// `v`, the same numbers to the bit, and nothing need be written into a Jacobian and read out of it again. The
    /// `k`th branch must then be on terminals `2k` and `2k + 1` (a shunt on `2k`), at most two in all. An element gives
    /// them always (`true`) or, the default, never. One that does may write its `eval` with [`crate::stamp::whole`].
    fn lines(&self, ctx: &Ctx, v: &[S], lines: &mut [Line<S>; 2]) -> bool {
        let _ = (ctx, v, lines);
        false
    }

    /// [`Element::eval`]'s flows alone, the same to the bit, for a residual: `flows` arrives zeroed, `jac` is scratch.
    /// An element of many terminals of which a network holds thousands (a cable) may give them without its Jacobian.
    fn flows(&self, ctx: &Ctx, v: &[S], flows: &mut [S], jac: &mut Vec<S>) {
        jac.clear();
        jac.resize(v.len() * v.len(), S::ZERO);
        self.eval(ctx, v, flows, jac);
    }

    /// Whether its flows are nonlinear in the potentials (Newton then iterates).
    fn nonlinear(&self) -> bool {
        false
    }

    /// Its branches ([`Branch`]), each terminal in exactly one; empty, the default, if it does not declare them, and
    /// then a part it is in is solved by the general solver alone.
    fn branches(&self) -> &[Branch] {
        &[]
    }

    /// Moves the terminal potentials `v` a nonlinear element is linearised at, given those it was last linearised
    /// at, `prev`: a junction's exponential limits its own step, as SPICE does (Nagel, *SPICE2*, UCB/ERL M520,
    /// 1975, section 4.4), since the network's line search can only shorten the whole step at once. The residual
    /// the line search reads is the true one. The default leaves them. An element that limits says how in
    /// [`Element::limiting`]; one that says [`Limit::None`] is never asked.
    fn limit(&self, prev: &[S], v: &mut [S]) {
        let _ = (prev, v);
    }

    /// How its [`Element::limit`] limits a Newton step, if it does. The network asks only elements that limit, so
    /// the rest (a hydraulic rig's hoses and oil volumes) skip the limit's bookkeeping at every stamp: a ninth of
    /// scene E's network step.
    fn limiting(&self) -> Limit {
        Limit::None
    }

    /// The potential its first terminal starts at, if it sets one (a heat capacity's starting temperature): its node
    /// is first solved from there rather than from zero ([`crate::Network::add`]). From 0 K a cable's heat node, its
    /// resistance a function of its temperature, did not converge in its first step once no shunt drained it.
    fn start(&self) -> Option<f64> {
        None
    }

    /// Whether its commit is a function of its terminal potentials and the step alone, writing nothing its
    /// [`Element::eval`] reads, so committing it again at the same potentials changes nothing: a line's or a load's
    /// readouts. The network may then skip its commit in a part whose solve was skipped as latent
    /// (`network/latency.rs`). The default, `false`, is always safe: the element commits every step, and a part it
    /// belongs to is latent only once a commit is seen to leave its stamp unchanged.
    fn steady(&self) -> bool {
        false
    }

    /// A number that is the same exactly when everything its [`Element::eval`] reads of its own state is the same (a
    /// breaker: whether it is closed), if it can give one; the network then compares it rather than evaluating the
    /// element to tell whether its stamp changed (`network/latency.rs`). `None`, the default, is always safe.
    fn stamp_key(&self) -> Option<u64> {
        None
    }

    /// Takes the liquid it carries to be `ratio` times as thick as the one it was made for ([`crate::Network::set_viscosity`]). What does not
    /// go by its liquid's viscosity, the default, takes no notice.
    fn set_viscosity(&mut self, ratio: f64) {
        let _ = ratio;
    }

    /// Advances its stored state to the end of the step, at the step's final potentials.
    fn commit(&mut self, ctx: &Ctx, v: &[S]) {
        let _ = (ctx, v);
    }

    /// The linear step's commit (`Settings::linear`), at the final potentials `v` of a step linearised at `from`.
    /// An element that stores (a volume, a chamber, a tank) moves what it holds by its flow linearised at `from` and
    /// taken to `v`, `f(from) + J (v − from)`, the flow the step's solve balanced at its node, so what is stored
    /// is conserved exactly (flux form); its readouts may still be found at `v`. Every other element commits at `v`
    /// as [`Element::commit`] does, the default.
    fn commit_linear(&mut self, ctx: &Ctx, from: &[S], v: &[S]) {
        let _ = from;
        self.commit(ctx, v);
    }

    /// Whether every flow into it is what it stores: `(what it holds − what it held) / Δt` at each terminal, so that the
    /// diagonal of its Jacobian is the slope of what it holds over the step (a volume, a cylinder's chambers, an
    /// accumulator). What a port moves in a part closed by such elements it gets back (`network/shares.rs`). The
    /// default, `false`, takes all that goes into it for lost.
    fn stores(&self) -> bool {
        false
    }

    /// The store it draws on and fills, if it shares one with other elements ([`crate::Network::add_store`]): a tank
    /// whose every line has its own fitting.
    fn store(&self) -> Option<Store> {
        None
    }

    /// What it has moved into its store since it was last asked, at its commits, and starts again from zero.
    fn take_stored(&mut self) -> f64 {
        0.0
    }

    /// Its store's contents once the step's moves are summed.
    fn set_store(&mut self, contents: f64) {
        let _ = contents;
    }

    /// Whether it asks the network for its sensitivity after each solve ([`crate::Network::response`]): its part is
    /// then solved by the general solver with its factorisation kept at the answer, never by the radial elimination.
    /// The default, `false`, leaves the part to be solved however is fastest.
    fn sensitive(&self) -> bool {
        false
    }

    /// Its mechanical port, if it has one.
    fn port(&self) -> Option<PortKind> {
        None
    }

    /// The port's rate and position (SI), from the multibody solver.
    fn set_motion(&mut self, rate: f64, position: f64) {
        let _ = (rate, position);
    }

    /// The port's rate and position (SI).
    fn motion(&self) -> (f64, f64) {
        (0.0, 0.0)
    }

    /// The effort the element puts on its port (N·m or N, positive along the port's positive rate) at terminal
    /// potentials `v`.
    fn effort(&self, ctx: &Ctx, v: &[S]) -> f64 {
        let _ = (ctx, v);
        0.0
    }
}

/// A store several elements of a network share, its contents moved on at each commit by the sum of their moves (a
/// tank's oil, each of its lines through a fitting of its own). Within a step each element reads the contents the
/// last commit left, so elements on one store do not join their parts of the network into one: each part is solved
/// on its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct Store(pub(crate) usize);

/// A typed handle to an element in a network, saved as the element's index.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound = "")]
pub struct Handle<T> {
    pub(crate) index: usize,
    kind: PhantomData<fn() -> T>,
}

impl<T> Handle<T> {
    pub(crate) const fn new(index: usize) -> Self {
        Self { index, kind: PhantomData }
    }

    /// The element's index in its network.
    #[must_use]
    pub const fn index(&self) -> usize {
        self.index
    }
}

impl<T> Clone for Handle<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for Handle<T> {}

impl<T> PartialEq for Handle<T> {
    fn eq(&self, other: &Self) -> bool {
        self.index == other.index
    }
}
