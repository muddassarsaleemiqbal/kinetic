//! The vehicles, each what its axles, springs and tyres are.
//!
//! Its springs, dampers, bars and steering are parts with sizes (`kn-suspension`), whose rates follow from their wire, chosen
//! for those figures.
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
    /// The same with a live rear axle under its leaf springs.
    Live,
    /// A two-axle rigid truck, loaded.
    Truck,
    /// The same truck with its drive axle on air, which keeps its height and tells its brakes what it carries.
    Air,
    /// That one, empty.
    Empty,
    /// A 4 × 2 tractor and its semi-trailer, loaded to 40 t (`semi.rs`).
    Artic,
    /// The same with its load milk, in a smooth barrel half full of it.
    Tanker,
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
    /// Each axle's springs, a wheel's own.
    pub springs: [Spring; 2],
    /// Each axle's dampers: bore, m, and the pressures its valves crack at, pulled out and pushed in, Pa.
    pub dampers: [[f64; 3]; 2],
    /// Its anti-roll bars' diameters, front and rear, m, across its track less 0.45 m on arms of 0.25.
    pub bars: [f64; 2],
    /// Its steering.
    pub steering: Steers,
    /// The front brakes' share of the braking.
    pub brakes: f64,
    /// The time constant its brakes come on with, s: air has to fill a truck's chambers, 0.6 s to three quarters of
    /// their pressure at most (UNECE R13, annex 6), `0.6 / ln 4`. A car's hydraulics take under a tenth, left out.
    pub filling: f64,
    /// The front and the rear axle's shares of what drives it.
    pub driven: [f64; 2],
    /// The most power at the wheels, W.
    pub power: f64,
    /// Its drag coefficient times its frontal area, m² (Hucho, *Aerodynamics of Road Vehicles*, 4th ed., SAE, 1998: 0.29
    /// on 2.2 m² for a saloon, 0.34 on 2.0 for a coupe, 0.40 on 3.2 for a pickup, 0.65 on 8.0 for a rigid truck).
    pub drag: f64,
    /// What it weighs loaded as its springs and brakes are made for, kg, and the front axle's share of that; none where it weighs
    /// that now.
    pub made_for: Option<[f64; 2]>,
    /// Whether its rear wheels are on one axle under its springs (`live.rs`), which then have to be leaves.
    pub live: bool,
    /// A cab on its frame: its mass, kg, how far its middle is ahead of the front axle and over the road, m, and its length, height and
    /// width, m. The body is then the frame alone.
    pub cab: Option<([f64; 3], [f64; 3])>,
    /// Whether its tyres run flat.
    pub run_flat: bool,
    /// Whether its front struts' lower arms can fold ([`kn_suspension::arm`]), or never do.
    pub arms: bool,
}

impl Design {
    /// The weight its springs and brakes are made for, kg, and the front axle's share of it.
    pub fn loaded(&self) -> [f64; 2] {
        self.made_for.unwrap_or([self.mass, self.front])
    }
}

/// A wheel's spring.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Spring {
    /// A coil: its wire, its coils' mean diameter, m, and how many are active.
    Coil([f64; 3]),
    /// Leaves: length, width and thickness, m, and how many are full and stepped.
    Leaf([f64; 5]),
    /// Air ([`crate::traction::air::Kit::LORRY`]).
    Air,
}

/// A steering.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Steers {
    /// How far a turn of the wheel moves the rack, m, and how far it goes each way.
    pub rack: [f64; 2],
    /// Its steering arms' length, m.
    pub arm: f64,
    /// The kingpin's trail ahead of the wheel's centre, m.
    pub trail: f64,
    /// What a tie rod gives with its balls, the rack's mounts and the arm it pulls, N/m.
    pub rods: f64,
    /// Its tie rods' shanks' diameter, m.
    pub shank: f64,
    /// Its rack's friction, N.
    pub friction: f64,
    /// Whether oil helps it rather than a motor, and the most it is helped by, N.
    pub oil: bool,
    /// The most it is helped by, N.
    pub most: f64,
}

/// A car's steering: a motor on a rack of 50 mm a turn with 140 mm arms, 17.6 to 1.
const CAR: Steers = Steers {
    rack: [0.05, 0.075],
    arm: 0.14,
    trail: 0.025,
    rods: 410e3,
    shank: 0.014,
    friction: 200.0,
    oil: false,
    most: 9e3,
};

/// The loaded truck.
const TRUCK: Design = Design {
    mass: 18_000.0,
    wheelbase: 5.6,
    track: 2.1,
    height: 1.6,
    front: 0.45,
    size: [9.0, 2.6, 2.5],
    tyres: ["385/65R22.5 160K", "385/65R22.5 160K"],
    corner: [200.0, 110.0],
    springs: [Spring::Leaf([1.6, 0.09, 0.018, 1.0, 5.0]), Spring::Leaf([1.6, 0.09, 0.018, 2.0, 5.0])],
    dampers: [[0.075, 1.2e6, 6e5], [0.075, 1.2e6, 6e5]],
    bars: [0.036, 0.0415],
    steering: Steers {
        rack: [0.078, 0.14],
        arm: 0.25,
        trail: 0.05,
        rods: 1.9e6,
        shank: 0.036,
        friction: 800.0,
        oil: true,
        most: 26e3,
    },
    brakes: 0.55,
    filling: 0.433,
    driven: [0.0, 1.0],
    power: 240e3,
    drag: 5.2,
    made_for: None,
    live: false,
    cab: None,
    run_flat: false,
    arms: false,
};

impl Kind {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Sedan => Self::Coupe,
            Self::Coupe => Self::Pickup,
            Self::Pickup => Self::Live,
            Self::Live => Self::Truck,
            Self::Truck => Self::Air,
            Self::Air => Self::Empty,
            Self::Empty => Self::Artic,
            Self::Artic => Self::Tanker,
            Self::Tanker => Self::Sedan,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Sedan => "sedan",
            Self::Coupe => "sports coupe",
            Self::Pickup => "pickup",
            Self::Live => "pickup on a live axle",
            Self::Truck => "18 t truck",
            Self::Air => "18 t truck on air behind",
            Self::Empty => "same truck, empty, 8 t",
            Self::Artic => "40 t articulated truck",
            Self::Tanker => "40 t milk tanker, half full",
        }
    }

    /// Whether it is a truck: its lanes are a truck's.
    #[must_use]
    pub const fn truck(self) -> bool {
        matches!(self, Self::Truck | Self::Air | Self::Empty) || self.folds()
    }

    /// Whether it is a tractor and its semi-trailer.
    #[must_use]
    pub const fn folds(self) -> bool {
        matches!(self, Self::Artic | Self::Tanker)
    }

    /// The speed it starts its lane change at, m/s: about the fastest it goes through without touching a cone.
    #[must_use]
    pub const fn lane_speed(self) -> f64 {
        match self {
            Self::Sedan => 50.0 / 3.6,
            Self::Coupe | Self::Truck | Self::Air => 55.0 / 3.6,
            Self::Empty => 70.0 / 3.6,
            Self::Pickup | Self::Live | Self::Artic => 45.0 / 3.6,
            Self::Tanker => 40.0 / 3.6,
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
                springs: [Spring::Coil([0.013, 0.12, 6.3]), Spring::Coil([0.012, 0.11, 8.9])],
                dampers: [[0.036, 3.5e5, 1.5e5], [0.032, 3.0e5, 1.3e5]],
                bars: [0.019, 0.015],
                steering: CAR,
                brakes: 0.72,
                filling: 0.0,
                driven: [1.0, 0.0],
                power: 110e3,
                drag: 0.64,
                made_for: None,
                live: false,
                cab: None,
                run_flat: false,
                arms: false,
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
                springs: [Spring::Coil([0.013, 0.10, 8.5]), Spring::Coil([0.014, 0.10, 8.3])],
                dampers: [[0.040, 3.8e5, 1.8e5], [0.046, 3.8e5, 1.8e5]],
                bars: [0.021, 0.0145],
                steering: Steers { rack: [0.055, 0.075], rods: 820e3, ..CAR },
                brakes: 0.62,
                filling: 0.0,
                driven: [0.0, 1.0],
                power: 400e3,
                drag: 0.68,
                made_for: None,
                live: false,
                cab: None,
                run_flat: false,
                arms: false,
            },
            Self::Pickup => pickup(),
            Self::Live => Design { live: true, bars: [0.019, 0.0], ..pickup() },
            Self::Air => {
                let truck = TRUCK;
                let [front, _] = truck.springs;
                Design { springs: [front, Spring::Air], ..truck }
            }
            // An 18 t rigid with a box body, unladen: an estimate of the class.
            Self::Empty => {
                let truck = Self::Air.design();
                let made_for = Some([truck.mass, truck.front]);
                Design { mass: 8_000.0, height: 1.15, front: 0.62, size: [9.0, 1.7, 2.5], made_for, ..truck }
            }
            // Its springs and brakes are made for the kingpin's load, 10 t, 0.6 m ahead of its rear axle.
            Self::Artic | Self::Tanker => Design {
                mass: 7_600.0,
                wheelbase: 3.7,
                height: 1.0,
                front: 0.697,
                size: [5.4, 0.5, 0.9],
                power: 330e3,
                made_for: Some([17_617.0, 0.393]),
                cab: Some(([1_200.0, 0.3, 2.2], [2.2, 2.0, 2.5])),
                ..TRUCK
            },
            Self::Truck => TRUCK,
        }
    }
}

const fn pickup() -> Design {
    Design {
        mass: 2_500.0,
        wheelbase: 3.7,
        track: 1.72,
        height: 0.72,
        front: 0.57,
        size: [5.9, 1.2, 2.03],
        tyres: ["LT275/65R18 123S", "LT275/65R18 123S"],
        corner: [35.0, 40.0],
        springs: [Spring::Coil([0.015, 0.115, 6.9]), Spring::Leaf([1.4, 0.06, 0.0075, 0.0, 7.0])],
        dampers: [[0.046, 4.0e5, 1.8e5], [0.040, 4.0e5, 1.8e5]],
        bars: [0.019, 0.013],
        steering: Steers { trail: 0.03, rods: 710e3, most: 12e3, ..CAR },
        brakes: 0.68,
        filling: 0.0,
        driven: [0.0, 1.0],
        power: 250e3,
        drag: 1.28,
        made_for: None,
        live: false,
        cab: None,
        run_flat: false,
        arms: false,
    }
}
