//! Every valid product and quotient between two different quantities, declared once.
//!
//! `product!(A * B = C)` defines `A * B`, `B * A`, `C / A = B` and `C / B = A`.
//! `square!(A * A = C)` defines `A * A` and `C / A = A`.

use crate::{
    Amps, Coulombs, CubicMeters, CubicMetersPerSecond, Farads, Joules, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, KilogramsPerMeter, Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Newtons,
    NewtonsPerMeter, Ohms, Pascals, PascalsPerMeter, Radians, RadiansPerSecond, RadiansPerSecondSquared, Seconds,
    Siemens, SquareMeters, Volts, Watts,
};
use crate::{
    CubicMetersPerRadian, DeltaKelvin, JoulesPerKelvin, JoulesPerKilogram, KilogramsPerSecond, RadiansPerMeter,
    VoltSecondsPerRadian, WattsPerKelvin,
};

macro_rules! product {
    ($a:ident * $b:ident = $c:ident) => {
        impl core::ops::Mul<$b> for $a {
            type Output = $c;
            fn mul(self, rhs: $b) -> $c {
                $c::new(self.value() * rhs.value())
            }
        }
        impl core::ops::Mul<$a> for $b {
            type Output = $c;
            fn mul(self, rhs: $a) -> $c {
                $c::new(self.value() * rhs.value())
            }
        }
        impl core::ops::Div<$a> for $c {
            type Output = $b;
            fn div(self, rhs: $a) -> $b {
                $b::new(self.value() / rhs.value())
            }
        }
        impl core::ops::Div<$b> for $c {
            type Output = $a;
            fn div(self, rhs: $b) -> $a {
                $a::new(self.value() / rhs.value())
            }
        }
    };
}

macro_rules! square {
    ($a:ident * $a2:ident = $c:ident) => {
        impl core::ops::Mul<$a> for $a {
            type Output = $c;
            fn mul(self, rhs: $a) -> $c {
                $c::new(self.value() * rhs.value())
            }
        }
        impl core::ops::Div<$a> for $c {
            type Output = $a;
            fn div(self, rhs: $a) -> $a {
                $a::new(self.value() / rhs.value())
            }
        }
    };
}

// Electrical
product!(Volts * Amps = Watts);
product!(Amps * Ohms = Volts);
product!(Siemens * Volts = Amps);
product!(Amps * Seconds = Coulombs);
product!(Farads * Volts = Coulombs);

// Energy and power
product!(Watts * Seconds = Joules);
product!(NewtonMeters * RadiansPerSecond = Watts);
product!(Newtons * MetersPerSecond = Watts);
product!(Pascals * CubicMetersPerSecond = Watts);

// Mechanics
product!(Kilograms * MetersPerSecondSquared = Newtons);
product!(Pascals * SquareMeters = Newtons);
product!(KilogramMetersSquared * RadiansPerSecondSquared = NewtonMeters);
product!(Pascals * Meters = NewtonsPerMeter);
product!(PascalsPerMeter * Meters = Pascals);

// Kinematics
product!(MetersPerSecond * Seconds = Meters);
product!(MetersPerSecondSquared * Seconds = MetersPerSecond);
product!(RadiansPerSecond * Seconds = Radians);
product!(RadiansPerSecondSquared * Seconds = RadiansPerSecond);
product!(RadiansPerMeter * Meters = Radians);

// Geometry, flow and mass
square!(Meters * Meters = SquareMeters);
product!(SquareMeters * Meters = CubicMeters);
product!(CubicMetersPerSecond * Seconds = CubicMeters);
product!(KilogramsPerCubicMeter * CubicMeters = Kilograms);
product!(KilogramsPerMeter * Meters = Kilograms);

// Heat
product!(WattsPerKelvin * DeltaKelvin = Watts);
product!(JoulesPerKelvin * DeltaKelvin = Joules);
product!(KilogramsPerSecond * JoulesPerKilogram = Watts);

// Machines
product!(CubicMetersPerRadian * RadiansPerSecond = CubicMetersPerSecond);
product!(CubicMetersPerRadian * Pascals = NewtonMeters);
product!(VoltSecondsPerRadian * RadiansPerSecond = Volts);
product!(VoltSecondsPerRadian * Amps = NewtonMeters);
