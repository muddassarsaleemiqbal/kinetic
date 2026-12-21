//! The four vehicles, each what its axles, springs and tyres are.
//!
//! The tyres are the ones `tyres-tracks-rail.md` §5.1 names and make their own grip; masses, lengths and springs are
//! typical figures of each class (Gillespie, *Fundamentals of Vehicle Dynamics*, SAE, 1992: passenger cars ride at
//! 1–1.5 Hz, ch. 5, and roll 4–7° a g, ch. 6), estimates for vehicles of their kind and not one vehicle's.

/// A vehicle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Kind {
    /// A mid-size saloon.
    #[default]
    Sedan,
    /// A mid-engined sports coupe, its rear tyres wider than its front.
    Coupe,
    /// A pickup on all-terrain tyres.
    Pickup,
    /// A two-axle rigid truck, loaded.
    Truck,
}

/// What a vehicle is built from, SI.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Design {
    pub mass: f64,
    pub wheelbase: f64,
    pub track: f64,
    /// The whole vehicle's centre over the road.
    pub height: f64,
    /// The front axle's share of the weight.
    pub front: f64,
    /// The body's length, height and width.
    pub size: [f64; 3],
    /// Each axle's tyres, front first.
    pub tyres: [&'static str; 2],
    /// A knuckle's mass and a wheel's.
    pub corner: [f64; 2],
    /// Its ride rate, Hz.
    pub ride: f64,
    /// Its anti-roll bars, front and rear: N·m a radian of the body's roll.
    pub bars: [f64; 2],
    /// A steered wheel's steering stiffness about its kingpin, N·m/rad, and the kingpin's trail ahead of the wheel's
    /// centre, m: the rack, column and bushes a tyre's side force and aligning moment wind up (Gillespie, §6).
    pub steering: [f64; 2],
    /// The front brakes' share of the braking.
    pub brakes: f64,
    /// The time constant its brakes come on with, s: air has to fill a truck's chambers, 0.6 s to three quarters of
    /// their pressure at most (UNECE R13, annex 6), `0.6 / ln 4`. A car's hydraulics take under a tenth, left out.
    pub filling: f64,
    /// Whether the front wheels are driven, or else the rear.
    pub front_driven: bool,
    /// The most power at the wheels, W.
    pub power: f64,
}

impl Kind {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Sedan => Self::Coupe,
            Self::Coupe => Self::Pickup,
            Self::Pickup => Self::Truck,
            Self::Truck => Self::Sedan,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Sedan => "sedan",
            Self::Coupe => "sports coupe",
            Self::Pickup => "pickup",
            Self::Truck => "18 t truck",
        }
    }

    /// The speed it starts its lane change at, m/s: about the fastest it goes through without touching a cone.
    #[must_use]
    pub const fn lane_speed(self) -> f64 {
        match self {
            Self::Sedan => 50.0 / 3.6,
            Self::Coupe | Self::Truck => 55.0 / 3.6,
            Self::Pickup => 45.0 / 3.6,
        }
    }

    pub(super) const fn design(self) -> Design {
        match self {
            Self::Sedan => Design {
                mass: 1_500.0,
                wheelbase: 2.7,
                track: 1.55,
                height: 0.55,
                front: 0.6,
                size: [4.6, 0.9, 1.8],
                tyres: ["205/55R16 91V", "205/55R16 91V"],
                corner: [20.0, 20.0],
                ride: 1.2,
                bars: [30e3, 12e3],
                steering: [8e3, 0.025],
                brakes: 0.72,
                filling: 0.0,
                front_driven: true,
                power: 110e3,
            },
            Self::Coupe => Design {
                mass: 1_550.0,
                wheelbase: 2.6,
                track: 1.65,
                height: 0.46,
                front: 0.42,
                size: [4.5, 0.65, 1.95],
                tyres: ["245/35R20 95Y", "305/30R21 104Y"],
                corner: [22.0, 26.0],
                ride: 1.6,
                bars: [50e3, 12e3],
                steering: [16e3, 0.025],
                brakes: 0.62,
                filling: 0.0,
                front_driven: false,
                power: 400e3,
            },
            Self::Pickup => Design {
                mass: 2_500.0,
                wheelbase: 3.7,
                track: 1.72,
                height: 0.72,
                front: 0.57,
                size: [5.9, 1.2, 2.03],
                tyres: ["LT275/65R18 123S", "LT275/65R18 123S"],
                corner: [35.0, 40.0],
                ride: 1.3,
                bars: [40e3, 8e3],
                steering: [14e3, 0.03],
                brakes: 0.68,
                filling: 0.0,
                front_driven: false,
                power: 250e3,
            },
            Self::Truck => Design {
                mass: 18_000.0,
                wheelbase: 5.6,
                track: 2.1,
                height: 1.6,
                front: 0.45,
                size: [9.0, 2.6, 2.5],
                tyres: ["385/65R22.5 160K", "385/65R22.5 160K"],
                corner: [200.0, 110.0],
                ride: 1.7,
                bars: [500e3, 900e3],
                steering: [120e3, 0.05],
                brakes: 0.55,
                filling: 0.433,
                front_driven: false,
                power: 240e3,
            },
        }
    }
}
