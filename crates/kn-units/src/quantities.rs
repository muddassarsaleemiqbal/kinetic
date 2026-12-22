//! The quantity types and their non-SI constructors.

quantity!(
    /// Time in seconds (s).
    Seconds, "s"
);
quantity!(
    /// Frequency in hertz (Hz = 1/s).
    Hertz, "Hz"
);
quantity!(
    /// Length in metres (m).
    Meters, "m"
);
quantity!(
    /// Area in square metres (m²).
    SquareMeters, "m²"
);
quantity!(
    /// Volume in cubic metres (m³).
    CubicMeters, "m³"
);
quantity!(
    /// Volumetric flow in cubic metres per second (m³/s).
    CubicMetersPerSecond, "m³/s"
);
quantity!(
    /// Mass in kilograms (kg).
    Kilograms, "kg"
);
quantity!(
    /// Mass flow in kilograms per second (kg/s).
    KilogramsPerSecond, "kg/s"
);
quantity!(
    /// Density in kilograms per cubic metre (kg/m³).
    KilogramsPerCubicMeter, "kg/m³"
);
quantity!(
    /// Moment of inertia in kilogram square metres (kg·m²).
    KilogramMetersSquared, "kg·m²"
);
quantity!(
    /// Velocity in metres per second (m/s).
    MetersPerSecond, "m/s"
);
quantity!(
    /// Acceleration in metres per second squared (m/s²).
    MetersPerSecondSquared, "m/s²"
);
quantity!(
    /// Angle in radians (rad).
    Radians, "rad"
);
quantity!(
    /// Angular velocity in radians per second (rad/s).
    RadiansPerSecond, "rad/s"
);
quantity!(
    /// Angular acceleration in radians per second squared (rad/s²).
    RadiansPerSecondSquared, "rad/s²"
);
quantity!(
    /// Force in newtons (N).
    Newtons, "N"
);
quantity!(
    /// Torque in newton metres (N·m). Dimensionally equal to energy, but a different quantity: see
    /// [`Newtons::torque_at`].
    NewtonMeters, "N·m"
);
quantity!(
    /// Pressure in pascals (Pa).
    Pascals, "Pa"
);
quantity!(
    /// Energy in joules (J).
    Joules, "J"
);
quantity!(
    /// Power in watts (W).
    Watts, "W"
);
quantity!(
    /// Apparent power in volt-amperes (VA): the product of RMS voltage and RMS current in an AC circuit.
    VoltAmperes, "VA"
);
quantity!(
    /// Reactive power in volt-amperes reactive (var): the part of an AC circuit's power that flows to and fro
    /// between source and load each cycle (positive for an inductive load).
    VoltAmperesReactive, "var"
);
quantity!(
    /// Electric potential difference in volts (V).
    Volts, "V"
);
quantity!(
    /// Electric current in amperes (A).
    Amps, "A"
);
quantity!(
    /// Electrical resistance in ohms (Ω).
    Ohms, "Ω"
);
quantity!(
    /// Electrical conductance in siemens (S = 1/Ω).
    Siemens, "S"
);
quantity!(
    /// Electric charge in coulombs (C).
    Coulombs, "C"
);
quantity!(
    /// Capacitance in farads (F).
    Farads, "F"
);
quantity!(
    /// Inductance in henries (H).
    Henries, "H"
);
quantity!(
    /// Dynamic viscosity in pascal seconds (Pa·s).
    PascalSeconds, "Pa·s"
);
quantity!(
    /// Kinematic viscosity in square metres per second (m²/s): dynamic viscosity over density. Oil grades are quoted
    /// in centistokes, 1 cSt = 1 mm²/s = 10⁻⁶ m²/s.
    SquareMetersPerSecond, "m²/s"
);
quantity!(
    /// Specific heat capacity or specific gas constant in joules per kilogram kelvin (J/(kg·K)).
    JoulesPerKilogramKelvin, "J/(kg·K)"
);
quantity!(
    /// A temperature difference in kelvin (K). Absolute temperatures are [`Kelvin`](crate::Kelvin).
    DeltaKelvin, "K"
);
quantity!(
    /// Linear density in kilograms per metre (kg/m): a rope's, a cable's or a chain's mass along its length.
    KilogramsPerMeter, "kg/m"
);
quantity!(
    /// Stiffness in newtons per metre (N/m): a spring's or a tyre's rate.
    NewtonsPerMeter, "N/m"
);
quantity!(
    /// Pressure per unit length in pascals per metre (Pa/m, N/m³): a modulus of subgrade reaction (the pressure a
    /// foundation or a soil gives per metre it is pressed in), or a pressure gradient.
    PascalsPerMeter, "Pa/m"
);
quantity!(
    /// A pneumatic valve's sonic conductance in cubic metres per second per pascal (m³/(s·Pa)): its choked flow, at
    /// the reference density, per pascal of upstream absolute pressure (ISO 6358-1).
    CubicMetersPerSecondPascal, "m³/(s·Pa)"
);
quantity!(
    /// Linear damping in newton seconds per metre (N·s/m): a damper's force per unit of velocity.
    NewtonSecondsPerMeter, "N·s/m"
);
quantity!(
    /// Torsional stiffness in newton metres per radian (N·m/rad): an anti-roll bar's or a torsion bar's rate.
    NewtonMetersPerRadian, "N·m/rad"
);
quantity!(
    /// Rotational damping in newton metre seconds per radian (N·m·s/rad): a torque per unit of angular velocity.
    NewtonMeterSecondsPerRadian, "N·m·s/rad"
);

/// Radians per second in one revolution per minute: 2π / 60.
const RAD_PER_S_PER_RPM: f64 = core::f64::consts::TAU / 60.0;

impl Seconds {
    /// From milliseconds.
    #[must_use]
    pub const fn from_millis(ms: f64) -> Self {
        Self::new(ms * 1e-3)
    }

    /// Hours to seconds.
    #[must_use]
    pub const fn from_hours(hours: f64) -> Self {
        Self::new(hours * 3600.0)
    }

    /// The reciprocal frequency.
    #[must_use]
    pub const fn recip(self) -> Hertz {
        Hertz::new(1.0 / self.value())
    }
}

impl Hertz {
    /// The reciprocal period.
    #[must_use]
    pub const fn recip(self) -> Seconds {
        Seconds::new(1.0 / self.value())
    }
}

impl Meters {
    /// From millimetres.
    #[must_use]
    pub const fn from_millimeters(mm: f64) -> Self {
        Self::new(mm * 1e-3)
    }

    /// From kilometres.
    #[must_use]
    pub const fn from_kilometers(km: f64) -> Self {
        Self::new(km * 1e3)
    }
}

impl SquareMeters {
    /// From square millimetres, the usual unit for wire cross-sections.
    #[must_use]
    pub const fn from_square_millimeters(mm2: f64) -> Self {
        Self::new(mm2 * 1e-6)
    }

    /// In square millimetres.
    #[must_use]
    pub const fn to_square_millimeters(self) -> f64 {
        self.value() * 1e6
    }
}

impl CubicMeters {
    /// From litres.
    #[must_use]
    pub const fn from_liters(liters: f64) -> Self {
        Self::new(liters * 1e-3)
    }

    /// In litres.
    #[must_use]
    pub const fn to_liters(self) -> f64 {
        self.value() * 1e3
    }
}

impl CubicMetersPerSecond {
    /// From litres per minute.
    #[must_use]
    pub const fn from_liters_per_minute(lpm: f64) -> Self {
        Self::new(lpm * 1e-3 / 60.0)
    }
}

impl MetersPerSecond {
    /// From kilometres per hour.
    #[must_use]
    pub const fn from_kmh(kmh: f64) -> Self {
        Self::new(kmh / 3.6)
    }

    /// In kilometres per hour.
    #[must_use]
    pub const fn to_kmh(self) -> f64 {
        self.value() * 3.6
    }
}

impl RadiansPerSecond {
    /// From revolutions per minute.
    #[must_use]
    pub const fn from_rpm(rpm: f64) -> Self {
        Self::new(rpm * RAD_PER_S_PER_RPM)
    }

    /// In revolutions per minute.
    #[must_use]
    pub const fn to_rpm(self) -> f64 {
        self.value() / RAD_PER_S_PER_RPM
    }
}

impl Radians {
    /// From degrees.
    #[must_use]
    pub const fn from_degrees(deg: f64) -> Self {
        Self::new(deg.to_radians())
    }

    /// In degrees.
    #[must_use]
    pub const fn to_degrees(self) -> f64 {
        self.value().to_degrees()
    }
}

impl Newtons {
    /// The torque this force produces at a lever arm perpendicular to it: τ = F · r.
    #[must_use]
    pub const fn torque_at(self, lever_arm: Meters) -> NewtonMeters {
        NewtonMeters::new(self.value() * lever_arm.value())
    }

    /// The work this force does over a distance along it: W = F · d.
    #[must_use]
    pub const fn work_over(self, distance: Meters) -> Joules {
        Joules::new(self.value() * distance.value())
    }
}

impl NewtonMeters {
    /// The force at a lever arm that produces this torque: F = τ / r.
    #[must_use]
    pub const fn force_at(self, lever_arm: Meters) -> Newtons {
        Newtons::new(self.value() / lever_arm.value())
    }
}

impl Pascals {
    /// From kilopascals.
    #[must_use]
    pub const fn from_kilopascals(kpa: f64) -> Self {
        Self::new(kpa * 1e3)
    }

    /// From bar (1 bar = 100 kPa).
    #[must_use]
    pub const fn from_bar(bar: f64) -> Self {
        Self::new(bar * 1e5)
    }

    /// In kilopascals.
    #[must_use]
    pub const fn to_kilopascals(self) -> f64 {
        self.value() * 1e-3
    }
}

impl Joules {
    /// From watt-hours.
    #[must_use]
    pub const fn from_watt_hours(wh: f64) -> Self {
        Self::new(wh * 3600.0)
    }

    /// In watt-hours.
    #[must_use]
    pub const fn to_watt_hours(self) -> f64 {
        self.value() / 3600.0
    }
}

impl Watts {
    /// From kilowatts.
    #[must_use]
    pub const fn from_kilowatts(kw: f64) -> Self {
        Self::new(kw * 1e3)
    }

    /// In kilowatts.
    #[must_use]
    pub const fn to_kilowatts(self) -> f64 {
        self.value() * 1e-3
    }
}

impl Ohms {
    /// The conductance: G = 1 / R.
    #[must_use]
    pub const fn recip(self) -> Siemens {
        Siemens::new(1.0 / self.value())
    }
}

impl Siemens {
    /// The resistance: R = 1 / G.
    #[must_use]
    pub const fn recip(self) -> Ohms {
        Ohms::new(1.0 / self.value())
    }
}

impl Coulombs {
    /// From ampere-hours, the usual unit for battery capacity.
    #[must_use]
    pub const fn from_amp_hours(ah: f64) -> Self {
        Self::new(ah * 3600.0)
    }

    /// In ampere-hours.
    #[must_use]
    pub const fn to_amp_hours(self) -> f64 {
        self.value() / 3600.0
    }
}

quantity!(
    /// Second moment of area in metres to the fourth (m⁴): a section's resistance to bending (Gere & Goodno,
    /// *Mechanics of Materials*, ch. 5) or, as the polar moment, to torsion (ch. 3).
    MetersToFourth, "m⁴"
);
quantity!(
    /// Warping constant in metres to the sixth (m⁶): an open section's resistance to the warping of its cross-section
    /// when it twists (Timoshenko & Gere, *Theory of Elastic Stability*, 2nd ed. 1961, §5.2).
    MetersToSixth, "m⁶"
);

quantity!(
    /// Heat capacity in joules per kelvin (J/K): the heat that warms a body by one kelvin.
    JoulesPerKelvin, "J/K"
);
quantity!(
    /// Thermal conductance in watts per kelvin (W/K): the heat flow per kelvin of difference (UA, hA, kA/L).
    WattsPerKelvin, "W/K"
);
quantity!(
    /// Specific energy in joules per kilogram (J/kg): a fuel's heating value.
    JoulesPerKilogram, "J/kg"
);
quantity!(
    /// A machine's displacement per radian in cubic metres per radian (m³/rad): a pump's or motor's
    /// displacement per revolution divided by 2π (Merritt, *Hydraulic Control Systems*, section 3.10).
    CubicMetersPerRadian, "m³/rad"
);
quantity!(
    /// A motor's or generator's constant in volt seconds per radian (V·s/rad, equal to N·m/A): back-EMF per unit
    /// of speed, and torque per unit of current (Hughes & Drury, *Electric Motors and Drives*, section 3.2).
    VoltSecondsPerRadian, "V·s/rad"
);
quantity!(
    /// A path's curvature in radians per metre (rad/m): how fast its heading turns with distance along it, `1/R` on a
    /// circle.
    RadiansPerMeter, "rad/m"
);
quantity!(
    /// Irradiance or heat flux in watts per square metre (W/m²): sunlight on a surface, sky longwave, a surface's
    /// net radiation.
    WattsPerSquareMeter, "W/m²"
);
quantity!(
    /// Heat or energy put on a surface in joules per square metre (J/m²): what a flash leaves on skin, a day's sun.
    JoulesPerSquareMeter, "J/m²"
);
quantity!(
    /// A heat transfer coefficient in watts per square metre kelvin (W/(m²·K)): the convective flux per kelvin of
    /// difference between a surface and its air.
    WattsPerSquareMeterKelvin, "W/(m²·K)"
);
quantity!(
    /// Mass per area in kilograms per square metre (kg/m²): a cloud's liquid water path, dew or frost on a surface.
    KilogramsPerSquareMeter, "kg/m²"
);
quantity!(
    /// Thermal conductivity in watts per metre kelvin (W/(m·K)).
    WattsPerMeterKelvin, "W/(m·K)"
);
quantity!(
    /// Volumetric heat capacity in joules per cubic metre kelvin (J/(m³·K)).
    JoulesPerCubicMeterKelvin, "J/(m³·K)"
);
quantity!(
    /// Mass flux per area in kilograms per square metre second (kg/(m²·s)): a precipitation rate, 1 kg/(m²·s) being
    /// 1 mm of water a second.
    KilogramsPerSquareMeterSecond, "kg/(m²·s)"
);
quantity!(
    /// An attenuation or extinction coefficient in reciprocal metres (1/m).
    PerMeter, "1/m"
);
quantity!(
    /// Illuminance in lux (lm/m²).
    Lux, "lx"
);
quantity!(
    /// A heat capacity per area in joules per square metre kelvin (J/(m²·K)): the heat a surface layer stores per
    /// kelvin.
    JoulesPerSquareMeterKelvin, "J/(m²·K)"
);
quantity!(
    /// An action integral in ampere-squared seconds (A²·s), the specific energy a current pulse puts into each ohm it
    /// passes through (J/Ω).
    AmpsSquaredSeconds, "A²·s"
);

impl CubicMetersPerRadian {
    /// From a displacement per revolution in cubic centimetres (cc/rev), the catalogue unit.
    #[must_use]
    pub const fn from_cc_per_rev(cc: f64) -> Self {
        Self::new(cc * 1e-6 / core::f64::consts::TAU)
    }
}

impl CubicMetersPerSecond {
    /// In litres per minute.
    #[must_use]
    pub const fn to_liters_per_minute(self) -> f64 {
        self.value() * 60e3
    }
}

impl Pascals {
    /// In bar.
    #[must_use]
    pub const fn to_bar(self) -> f64 {
        self.value() * 1e-5
    }
}
