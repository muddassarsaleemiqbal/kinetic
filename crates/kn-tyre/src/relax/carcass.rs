//! The carcass between the rim and the tread base: its stiffness, and the state each step carries to the next.

use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Radians};

/// The carcass's stiffness and damping, along, across and in twist about the patch normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarcassStiffness {
    /// The spring `k_c` along and across, N/m. The relaxation length is `σ = C / k_c` (Pacejka 2012, §7.2).
    pub spring: [f64; 2],
    /// The damper `c_c` along and across, N·s/m.
    pub damper: [f64; 2],
    /// The torsional spring about the patch normal, N·m/rad.
    pub torsion: f64,
    /// The torsional damper, N·m·s/rad.
    pub torsion_damper: f64,
}

/// What a tyre's tangential rows carry from one step to the next.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Carcass {
    /// The tread base's displacement from the rim, along and across: the carcass's deflection `u`.
    pub deflection: [Meters; 2],
    /// The tangential force the last step solved, on the wheel from the ground.
    pub force: [Newtons; 2],
    /// The net rolling transport over the last contact length, `s = clamp(∫ ω r_e dt, ±2a)`.
    pub transport: Meters,
    /// The tread base's twist from the rim about the patch normal.
    pub twist: Radians,
    /// The torque about the normal the last step solved.
    pub torque: NewtonMeters,
    /// The rim point's slip speed over the ground the last step solved, for the sliding friction.
    pub slip_speed: MetersPerSecond,
}

impl Carcass {
    /// A carcass at rest on a wheel rolling at `rolling` (`ω r_e`), its transport gate open if the wheel rolls (so a
    /// tyre put on a rolling wheel does not start as a stiff spring against its rolling slip; `tyre-RESULTS.md`).
    #[must_use]
    pub fn on(rolling: MetersPerSecond, half_length: Meters) -> Self {
        let r = rolling.value();
        let s = if r > 0.0 {
            2.0 * half_length.value()
        } else if r < 0.0 {
            -2.0 * half_length.value()
        } else {
            0.0
        };
        Self { transport: Meters::new(s), ..Self::default() }
    }
}
