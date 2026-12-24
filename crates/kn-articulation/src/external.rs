//! A row the world's users put to the constraint solver (`consistency.md` §2, `ExternalRow`): a clutch or a brake, a
//! freewheel or a lash stop, a viscous coupling or a soil's elastoplastic support, a crush zone. It is one scalar
//! velocity constraint `J v` on up to two sides, each a body or a joint's coordinates, solved with the joint rows, block
//! by block and exactly (`kn-constraint`). Its impulse `λ` pushes `J v` up: a positive `λ` on a side is a force along
//! its direction. Its generalized force is in newtons where its sides are bodies' forces or sliders' rates and in
//! newton-metres where they are hinges' rates (as a coupling's is); the world's interface (`kn-physics`) names it so.

use kn_math::DVec3;

/// One side of an external row.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ExternalSide {
    /// A body: the row's direction as a force `force` (world) through its point `local` (the body's own frame), and
    /// a moment `moment` (world).
    Body {
        /// The body's index.
        body: usize,
        /// The force, world axes.
        force: DVec3,
        /// The point it acts through, in the body's frame.
        local: DVec3,
        /// The moment, world axes.
        moment: DVec3,
    },
    /// A tree joint's coordinates: the row's direction as a generalized force on its degrees of freedom.
    Dof {
        /// The joint's index.
        joint: usize,
        /// The generalized force, by degree of freedom.
        j: DVec3,
    },
}

/// What an external row is: its bounds and the position or rate it holds. Forces are the row's generalized force
/// (module documentation); each bound is taken over a substep `h` as an impulse `h F`. A gap or a position is the
/// row's as the kind was set; the solver carries it on with the row's own motion, `Σ h J v` over every substep since
/// ([`ExternalEntry::moved`]), so it need not be set again each step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ExternalKind {
    /// Holds `J v` at `rate` while `|F| ≤ max(0, cap + slope |J v|)`: a dry clutch or a brake that sticks, then
    /// slips at its cap. The cap is read from the row's velocity as the solve stands (its current iterate), so a
    /// clutch whose friction changes with its slip is solved with the slip it ends with.
    Bounded {
        /// The cap at no slip.
        cap: f64,
        /// The cap's change per unit of `|J v|`.
        slope: f64,
        /// The rate held, `J v`.
        rate: f64,
    },
    /// One-sided on the rate alone: `F ≥ 0`, `J v ≥ rate`, whatever the sides' positions: a sprag freewheel or an
    /// overrunning clutch, which locks at any angle the moment one side would turn back past the other.
    OneWay {
        /// The least rate.
        rate: f64,
    },
    /// One-sided: `F ≥ 0`, closing a gap `gap` at most to zero (`J v ≥ −gap / h`). A freewheel or a pawl at `gap` 0;
    /// a lash stop across its deadband at the gap to it. An overlap (`gap` < 0) is pushed out while biased.
    Unilateral {
        /// The distance (along `J`) to closing, as set.
        gap: f64,
    },
    /// A spring and a damper on the row's position `x` (along `J`): `F = −k (x + h J v) − c J v`, implicit
    /// (backward Euler), within `[least, most]`. With `k` 0 it is a pure damper (a torque converter, a viscous
    /// coupling); with `least` 0 and a cap `most` it is one-sided and yields (a soil's elastoplastic support).
    Compliant {
        /// `k`, per unit of position.
        stiffness: f64,
        /// `c`, per unit of rate.
        damping: f64,
        /// `x`, as set.
        position: f64,
        /// The least force.
        least: f64,
        /// The greatest force.
        most: f64,
    },
    /// One-sided as [`ExternalKind::Unilateral`], capped at `cap` while `stroke` remains: a crush zone folding at
    /// its plastic force, rigid once it bottoms out.
    Crush {
        /// The distance to touching, as set.
        gap: f64,
        /// The crushing force.
        cap: f64,
        /// The stroke left to crush.
        stroke: f64,
    },
    /// One-sided on the rate as [`ExternalKind::OneWay`], capped: `0 ≤ F ≤ cap`, holding `J v ≥ rate` while it can.
    /// A soil's plastic resistance to a tool's advance (`terrain.md` §6.2): it holds a bucket still against a bank
    /// that is stronger than the cylinder's push, yields at its cap once the push is greater, and never pulls the
    /// bucket back into the cut.
    Resist {
        /// The greatest force.
        cap: f64,
        /// The least rate held.
        rate: f64,
    },
    /// A tangential contact's series row (`tyres-tracks-rail.md` §4.2): a carcass spring `k` and damper `c` in
    /// series with the tread's damper `c_s`, whose compliance `1 / c_s` is `tread` (a brush tyre's `V_r / C_sec`,
    /// a rail wheel's `V / (G a b C₁₁)`), the force bounded by `±cap`, its tread slipping on its own at `drift` with
    /// the rim still. Over a substep `h`, by backward Euler on the carcass, `J v + γ λ + b − drift = 0` with
    /// `γ = 1 / (h (h k + c)) + tread / h` and `b = k u₀ / (h k + c)`, `u₀` the
    /// carcass's deflection, which the solver carries on from the force it solves, `u₁ = (c u₀ − λ) / (h k + c)`. With
    /// neither spring nor damper the carcass is rigid and the row is the tread's damper alone (rail creep); with
    /// `tread` 0 the tread sticks, and the row holds by the carcass alone, without creep. Two series rows may be paired
    /// ([`ExternalEntry::partner`]), and their forces then share one friction ellipse of semi-axes their caps.
    Series {
        /// The carcass's `k`, per unit of position.
        stiffness: f64,
        /// The carcass's `c`, per unit of rate.
        damping: f64,
        /// The carcass's deflection `u` along `J`, as set; the solver carries it on.
        deflection: f64,
        /// The tread damper's compliance `1 / c_s`, per unit of force and rate.
        tread: f64,
        /// The tread's own slip rate along `J`, at which it carries force with the rim point still: a brush tyre's
        /// equivalent slip `s₀` (camber thrust, ply-steer, conicity) times its rolling speed, `V_r s₀` (Pacejka, *Tire
        /// and Vehicle Dynamics*, 3rd ed. 2012, §3.2.4; Gillespie, *Fundamentals of Vehicle Dynamics*, 1992, ch. 10).
        #[serde(default)]
        drift: f64,
        /// The greatest force either way.
        cap: f64,
    },
}

/// Coulomb's law for a bounded or series row: its cap is `cohesion + mu N`, `N` the force another row of the world
/// carries as the solve stands, so a wheel's or a shoe's grip follows its load within the step rather than the load
/// of the step before (Mohr–Coulomb with the cohesion term for soil: Wong, *Theory of Ground Vehicles*, 4th ed. 2008,
/// §2.4; the friction cone of projected Gauss–Seidel: Catto, *Iterative Dynamics with Temporal Coherence*, 2005).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coulomb {
    /// The row whose force is `N`, by index; only its push counts (a pull gives no grip).
    pub normal: usize,
    /// The friction coefficient.
    pub mu: f64,
    /// The cohesion's force, `A c`.
    pub cohesion: f64,
}

/// An external row as a world keeps it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ExternalEntry {
    /// Its sides; a side that is gone (a removed body, a broken joint) stands still.
    pub sides: [Option<ExternalSide>; 3],
    /// What it is.
    pub kind: ExternalKind,
    /// Its impulse, kept across substeps and steps.
    pub lambda: f64,
    /// The substep `lambda` was taken over (0 for none).
    pub lambda_step: f64,
    /// How far its position has moved since its kind was set: `Σ h J v` over every substep since, at the velocity its
    /// positions were moved with (the biased pass's); for a row on joints' coordinates alone, re-read each substep from
    /// its joints' travel once the projection has moved them (`kn-constraint`, `Scene::measure_externals`).
    pub moved: f64,
    /// Its generalized force over the last substep, `λ / h`.
    pub load: f64,
    /// Its rate `J v` at the end of the last substep.
    pub rate: f64,
    /// Whether, a bounded or a resisting row, it was held at its cap over the last substep: a steady force on its
    /// sides, which moves the positions with half its impulse while biased (`kn-constraint`, `external.rs`).
    #[serde(default)]
    pub saturated: bool,
    /// A series row's partner ([`ExternalKind::Series`]): the other row whose force shares its friction ellipse, by
    /// index; `None` for an unpaired row.
    #[serde(default)]
    pub partner: Option<usize>,
    /// A bounded or series row's Coulomb law ([`Coulomb`]): its cap then follows another row's force within the
    /// solve, and the cap in its kind stands only where that row is not solved with it.
    #[serde(default)]
    pub coulomb: Option<Coulomb>,
    /// Whether, a compliant row, its force is its mean over the substep, which takes no energy from what it springs,
    /// in place of the one at its end, which damps it (`kn-constraint`, `external.rs`).
    #[serde(default)]
    pub mean: bool,
    /// Whether its force is held through this substep's free motion, where nothing bears on its trees from outside that
    /// is not: a compliant row on joints' coordinates (`kn-constraint`, `Scene::carry_externals`), or a row on bodies
    /// whose tree a loop closes (`held/shoves.rs`).
    #[serde(default)]
    pub carried: bool,
    /// The share of its last impulse that the next free motion does not hold: solved with a loop joint's rows, what it
    /// did not carry the substep before too (`kn-constraint`, `held.rs`).
    #[serde(default)]
    pub let_go: f64,
    /// Whether, a compliant row, its spring turned what it stands on round within the last substep: the free motion then
    /// holds its force as it holds a rigid row's (`kn-constraint`, `held/cut.rs`).
    #[serde(default)]
    pub stiff: bool,
    /// Whether the row acts along the line between its two body sides' points, and how far apart they stood when its
    /// kind was set, m: a spring or a strut between two bodies, whose way and length are then read anew each substep
    /// (`kn-constraint`, `external/line.rs`). `None` for a row that keeps the way it was given.
    #[serde(default)]
    pub line: Option<f64>,
}

impl ExternalEntry {
    /// A row of `kind` on `sides`, holding nothing yet.
    #[must_use]
    pub const fn new(sides: [Option<ExternalSide>; 3], kind: ExternalKind) -> Self {
        Self {
            sides,
            kind,
            lambda: 0.0,
            lambda_step: 0.0,
            moved: 0.0,
            load: 0.0,
            rate: 0.0,
            saturated: false,
            partner: None,
            coulomb: None,
            mean: false,
            carried: false,
            let_go: 0.0,
            stiff: false,
            line: None,
        }
    }
}
