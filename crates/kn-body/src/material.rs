//! Materials: density, stiffness and strength, from published handbook values.

use kn_units::{KilogramsPerCubicMeter, Pascals};

/// A structural material.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Material {
    /// Density.
    pub density: KilogramsPerCubicMeter,
    /// Young's modulus.
    pub youngs_modulus: Pascals,
    /// Yield strength (0.2 % offset): past it the member bends for good.
    pub yield_strength: Pascals,
    /// Ultimate tensile strength: past it the member breaks.
    pub ultimate_strength: Pascals,
    /// Poisson's ratio: the shear modulus is `E / (2 (1 + ν))` (Gere & Goodno, *Mechanics of Materials*, 8th ed.,
    /// eq. 3-34).
    pub poissons_ratio: f64,
    /// Coulomb friction coefficient against a similar surface, dry.
    pub friction: f64,
    /// What crushes it, for a brittle material: it does not yield, breaks where it is pulled past its ultimate strength, and bears many times
    /// that pressed. `None` for one that yields, and is as strong either way.
    #[serde(default)]
    pub crushes: Option<Pascals>,
}

impl Material {
    /// Structural steel S355 (EN 10025-2): 7850 kg/m³, E = 210 GPa, yield 355 MPa, ultimate 470 MPa; dry
    /// steel-on-steel friction about 0.6 (Engineering ToolBox, "Friction and friction coefficients"); Poisson's
    /// ratio 0.3 (EN 1993-1-1, section 3.2.6).
    pub const STEEL: Self = Self {
        density: KilogramsPerCubicMeter::new(7850.0),
        youngs_modulus: Pascals::new(210e9),
        yield_strength: Pascals::new(355e6),
        ultimate_strength: Pascals::new(470e6),
        friction: 0.6,
        poissons_ratio: 0.3,
        crushes: None,
    };

    /// Aluminium alloy 6061-T6 (ASM Aerospace Specification Metals): 2700 kg/m³, E = 68.9 GPa, yield 276 MPa,
    /// ultimate 310 MPa, Poisson's ratio 0.33; friction 0.6.
    pub const ALUMINIUM: Self = Self {
        density: KilogramsPerCubicMeter::new(2700.0),
        youngs_modulus: Pascals::new(68.9e9),
        yield_strength: Pascals::new(276e6),
        ultimate_strength: Pascals::new(310e6),
        friction: 0.6,
        poissons_ratio: 0.33,
        crushes: None,
    };

    /// Softwood (spruce/pine, along the grain; Wood Handbook FPL-GTR-190, table 5-3a, 12 % moisture): about
    /// 450 kg/m³, E = 10 GPa, ultimate (modulus of rupture) 70 MPa, yield taken as 0.7 of it; Poisson's ratio
    /// `ν_LR` 0.37 (table 5-2); wood on wood 0.4.
    pub const WOOD: Self = Self {
        density: KilogramsPerCubicMeter::new(450.0),
        youngs_modulus: Pascals::new(10e9),
        yield_strength: Pascals::new(49e6),
        ultimate_strength: Pascals::new(70e6),
        friction: 0.4,
        poissons_ratio: 0.37,
        crushes: None,
    };

    /// Concrete, plain (EN 1992-1-1, C30/37): 2400 kg/m³, E = 33 GPa; tensile strength 2.9 MPa governs breaking, and
    /// 30 MPa crushes it;
    /// Poisson's ratio 0.2 (section 3.1.3); friction 0.6.
    pub const CONCRETE: Self = Self {
        density: KilogramsPerCubicMeter::new(2400.0),
        youngs_modulus: Pascals::new(33e9),
        yield_strength: Pascals::new(2.0e6),
        ultimate_strength: Pascals::new(2.9e6),
        friction: 0.6,
        poissons_ratio: 0.2,
        crushes: Some(Pascals::new(30e6)),
    };

    /// Grey cast iron EN-GJL-250 (EN 1561, annex A): 7200 kg/m³, E about 110 GPa, tensile strength 250 MPa, compressive strength 840 MPa,
    /// Poisson's ratio 0.26; it does not yield; friction 0.4, its own graphite between.
    pub const IRON: Self = Self {
        density: KilogramsPerCubicMeter::new(7200.0),
        youngs_modulus: Pascals::new(110e9),
        yield_strength: Pascals::new(250e6),
        ultimate_strength: Pascals::new(250e6),
        friction: 0.4,
        poissons_ratio: 0.26,
        crushes: Some(Pascals::new(840e6)),
    };

    /// Natural rubber (Engineering ToolBox): 930 kg/m³, E about 0.05 GPa, tensile strength 25 MPa, Poisson's ratio
    /// 0.49 (nearly incompressible); rubber on a dry hard surface about 0.9.
    pub const RUBBER: Self = Self {
        density: KilogramsPerCubicMeter::new(930.0),
        youngs_modulus: Pascals::new(0.05e9),
        yield_strength: Pascals::new(15e6),
        ultimate_strength: Pascals::new(25e6),
        friction: 0.9,
        poissons_ratio: 0.49,
        crushes: None,
    };
}
