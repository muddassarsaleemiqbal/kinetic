//! The toroidal crown (`tyres.md` §2.2; Pacejka 2012, ch. 10, the Swift contact): the tyre's cross-section a tube of
//! radius `r_b` around a centre circle of radius `R_c = r₀ − r_b`, the tread a band `b` wide along the tube.
//!
//! **Under camber `γ`** (the wheel's top leaning toward `+y`) on a flat road, the contact is below the centre
//! circle's lowest point, which lies `R_c sin γ` from the hub's foot away from the lean; the hub stands
//! `R_c cos γ + r_b − δ` high; and the wheel plane meets the ground `(R_c cos γ + r_b − δ) tan γ` from the hub's foot,
//! so the contact sits `(r_b − δ) tan γ` from that line **toward the lean**. The load there gives the overturning
//! moment `M_x = −F_z (r_b − δ) tan γ` about the plane's ground line (`+x` forward, so a positive camber's moment is
//! negative: it tips the wheel further over).
//!
//! **Across the tread**, the crown pressed `δ` into the road carries its load where it interferes, in proportion to
//! the interference, a Winkler bed (the brush's own vertical counterpart): at tube angle `β` from the wheel plane,
//! `d(β) = δ − r_b (1 − cos(β − γ))` over the tread's `|β| ≤ b / (2 r_b)`. Its centroid is where the load acts across
//! the tread, and each half's share is what each rim flange carries (issue #107: a rigid cylinder put 0.965 of a
//! wheel's load on one tread edge).

use kn_units::{Meters, NewtonMeters, Newtons, Radians};

/// A tyre's crown.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crown {
    /// The free radius `r₀`, to the crown's top.
    pub free_radius: Meters,
    /// The crown's cross-section radius `r_b` (0.5–1.5 of the section width for radial car tyres).
    pub crown_radius: Meters,
    /// The tread's width along the crown `b`.
    pub tread_width: Meters,
}

/// Where a cambered tyre stands on a flat road.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cambered {
    /// The hub's height over the road.
    pub hub_height: Meters,
    /// The contact centre from the hub's foot, along the road toward the lean (negative: it lies away from it).
    pub from_hub: Meters,
    /// The contact centre from where the wheel plane meets the road, toward the lean.
    pub shift: Meters,
    /// The load's overturning moment about the plane's ground line (`+x` forward).
    pub overturning: NewtonMeters,
}

/// How the load spreads across the tread.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LateralLoad {
    /// The load's centroid across the tread, along the crown from its middle, toward the lean.
    pub centre: Meters,
    /// The shares on the tread's two halves: away from the lean, toward it. They sum to one under load.
    pub shares: [f64; 2],
    /// The contact's width across the road.
    pub width: Meters,
}

impl Crown {
    /// The contact under camber `camber` at radial deflection `deflection` (the crown's interference with the road)
    /// and load `load`.
    #[must_use]
    pub fn cambered(&self, camber: Radians, deflection: Meters, load: Newtons) -> Cambered {
        let (rb, d, g) = (self.crown_radius.value(), deflection.value(), camber.value());
        let rc = self.free_radius.value() - rb;
        let hub = rc * libm::cos(g) + rb - d;
        let shift = (rb - d) * libm::tan(g);
        Cambered {
            hub_height: Meters::new(hub),
            from_hub: Meters::new(-rc * libm::sin(g)),
            shift: Meters::new(shift),
            overturning: NewtonMeters::new(-load.value() * shift),
        }
    }

    /// The load's spread across the tread under camber `camber` at the crown's interference `deflection`.
    #[must_use]
    pub fn lateral_load(&self, camber: Radians, deflection: Meters) -> LateralLoad {
        let (rb, d, g) = (self.crown_radius.value(), deflection.value(), camber.value());
        let edge = 0.5 * self.tread_width.value() / rb;
        if !(rb > 0.0 && d > 0.0 && edge > 0.0) {
            return LateralLoad { centre: Meters::new(0.0), shares: [0.0; 2], width: Meters::new(0.0) };
        }
        // Interference is positive where |β − γ| < θ_c, cos θ_c = 1 − δ / r_b.
        let tc = libm::acos((1.0 - d / rb).max(-1.0));
        let (lo, hi) = ((g - tc).max(-edge), (g + tc).min(edge));
        if hi <= lo {
            return LateralLoad { centre: Meters::new(0.0), shares: [0.0; 2], width: Meters::new(0.0) };
        }
        // ∫ d(β) dβ and ∫ β d(β) dβ over [p, q], d(β) = (δ − r_b) + r_b cos(β − γ).
        let area = |p: f64, q: f64| (d - rb) * (q - p) + rb * (libm::sin(q - g) - libm::sin(p - g));
        let first = |b: f64| 0.5 * (d - rb) * b * b + rb * (b * libm::sin(b - g) + libm::cos(b - g));
        let total = area(lo, hi);
        let away = if lo < 0.0 { area(lo, hi.min(0.0)) } else { 0.0 };
        let centroid = (first(hi) - first(lo)) / total;
        LateralLoad {
            centre: Meters::new(rb * centroid),
            shares: [away / total, 1.0 - away / total],
            width: Meters::new(rb * (libm::sin(hi - g) - libm::sin(lo - g))),
        }
    }
}
