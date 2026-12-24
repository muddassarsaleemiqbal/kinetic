//! The structural testing machine (`damage-wear.md` §8.2, bench 1): sixteen stations, each a specimen loaded by a ram at a
//! steady rate until it gives, its load and response read as it goes.
//!
//! - **Bend:** a 1 m cantilever of SHS 100 × 100 × 5 mm in S355, its tip pushed down 20 mm a second to 150 mm and let
//!   go. Its root is a plastic hinge ([`Hinge`]) of plastic moment `W_pl f_y` and elastic stiffness `3 E I / L` (the
//!   tip load `P` bends a cantilever `P L³ / 3 E I`, so the chord turns `M L / 3 E I` under the root moment `M = P L`;
//!   Timoshenko and Gere, *Mechanics of Materials*, 1997, app. G), hardening at 1 % of it; let go, it keeps its bend.
//! - **Press:** a 2 m pin-ended column of CHS 60.3 × 4 mm in S355, hot finished, pressed 5 kN a second until it reaches
//!   its EN 1993-1-1 curve-a buckling resistance; then its middle bows 5 mm a second and it carries its central hinge's
//!   plastic moment over the bow ([`Column::after_buckling`]).
//! - **Bolt:** an M12 class 8.8 bolt tightened to EN 1993-1-8's preload `0.7 f_ub A_s` (its torque by VDI 2230), its
//!   lap joint sheared 2 kN a second: friction holds it, it slips into bearing, and it shears off through its threads.
//! - **Weld:** a 4 mm fillet 100 mm long in S355, pulled across 10 kN a second until its throat breaks (EN 1993-1-8's
//!   directional method).
//!
//! - **Jib:** STR-10's twelve-bay lattice jib pulled down at its head until it folds ([`super::jib`]).
//! - **Skin:** a door's skin struck harder and harder by a ball until it tears ([`super::doorskin`]).
//! - **Tip** and **Alloy:** a beam nothing holds sideways, and aluminium tubes welded and not ([`super::beams`]).
//! - **Door:** a car door whose frame is racked until it jams, and is pried open ([`super::jammed`]).
//! - **Sections:** six steel beams of one weight and six shapes and loads ([`super::sections`]).
//! - **Unheld:** seven long steel beams that tip over sideways, or are held, or twist ([`super::unheld`]).
//! - **Giving:** two ladder frames, open rails and closed, with a corner in the air, and a boom with a load ([`super::giving`]).
//! - **Lashed:** three crates on a deck that tips, two of them strapped ([`super::lashed`]).
//! - **Rigged:** shackles, a hook and wire slings pulled until they give ([`super::rigged`]).
//! - **Seizing:** three nuts done up and taken off again, one of dry stainless steel ([`super::seizing`]).
//! - **Snapping:** arms of steel, cast iron and concrete pushed down, and posts of the last two pressed ([`super::iron`]).
//! - **Parting:** wire and nylon ropes drawn until they part and whip back ([`super::parting`]).
//! - **Wound:** two winches, one of whose ropes was put on slack ([`super::wound`]).
//!
//! The first four specimens are no bodies: a lab draws them, and the rams on them, from what the machine reads.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_structure::{Bolt, Bolted, Clamp, Column, Curve, Fillet, Hinge, Profile};
use kn_units::{Meters, NewtonMeters, NewtonMetersPerRadian, Newtons, Pascals, Radians, SquareMeters};

use super::beams::{Alloys, Tip, Tipping, Tubes};
use super::doorskin::{DoorSkin, Skinned};
use super::giving::{Drooped, Giving};
use super::iron::{Snapped, Snapping};
use super::jammed::{CarDoor, Hung};
use super::jib::{JibPull, Standing};
use super::lashed::{Lashed, Tipped};
use super::parting::{Parting, Whipped};
use super::rigged::{Pulled, Rigged};
use super::sections::{Sectioned, Sections};
use super::seizing::{STUDS, Seizing, Studded};
use super::unheld::{LongBeams, Toppled};
use super::wound::{Winches, Wound};

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// Young's modulus, Pa, and S355's yield and ultimate strength, Pa (EN 10025-2, up to 16 mm thick).
const E: f64 = 210e9;
const YIELD: f64 = 355e6;
const ULTIMATE: f64 = 490e6;
/// The cantilever's length, m; its tip's rate, m/s, and how far it is pushed, m.
const ARM: f64 = 1.0;
const BEND: (f64, f64) = (0.02, 0.15);

/// A station of the machine.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Station {
    /// The cantilever bend.
    #[default]
    Bend,
    /// The column press.
    Press,
    /// The bolt's slip and shear.
    Bolt,
    /// The fillet weld's shear.
    Weld,
    /// The lattice jib's collapse.
    Jib,
    /// The door skin's dents.
    Skin,
    /// Two beams, one held sideways.
    Tip,
    /// Aluminium tubes, welded and not.
    Alloy,
    /// The car door in its racked frame.
    Door,
    /// Steel beams of one weight and several sections.
    Sections,
    /// Long steel beams with nothing to hold them sideways.
    Unheld,
    /// Two ladder frames each with a corner in the air, and a boom, drawn as they give.
    Giving,
    /// Crates on a tipping deck, strapped and not.
    Lashed,
    /// Lifting gear pulled until it gives.
    Rigged,
    /// Ropes drawn until they part.
    Parting,
    /// Two winches, one wound slack.
    Wound,
    /// Three nuts, one of dry stainless steel.
    Seizing,
    /// Arms that bend and arms that snap.
    Snapping,
}

impl Station {
    /// The station after this one, back to the first after the last.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Bend => Self::Press,
            Self::Press => Self::Bolt,
            Self::Bolt => Self::Weld,
            Self::Weld => Self::Jib,
            Self::Jib => Self::Skin,
            Self::Skin => Self::Tip,
            Self::Tip => Self::Alloy,
            Self::Alloy => Self::Door,
            Self::Door => Self::Sections,
            Self::Sections => Self::Unheld,
            Self::Unheld => Self::Giving,
            Self::Giving => Self::Lashed,
            Self::Lashed => Self::Rigged,
            Self::Rigged => Self::Parting,
            Self::Parting => Self::Wound,
            Self::Wound => Self::Seizing,
            Self::Seizing => Self::Snapping,
            Self::Snapping => Self::Bend,
        }
    }
}

/// What the machine reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Gauge {
    /// The bend.
    Bend {
        /// The ram's force at the tip, N.
        force: f64,
        /// The tip's travel, m.
        tip: f64,
        /// The root's plastic turn, rad.
        plastic: f64,
        /// Whether the hinge has formed.
        hinged: bool,
        /// Whether it has been let go.
        released: bool,
    },
    /// The press.
    Press {
        /// The ram's force, N.
        force: f64,
        /// The buckling resistance, N.
        resistance: f64,
        /// The bow at its middle, m, once it has buckled.
        bow: Option<f64>,
    },
    /// The bolt.
    Bolt {
        /// Its preload, N.
        preload: f64,
        /// The torque that tightened it, N·m.
        torque: f64,
        /// The shear on the joint, N.
        shear: f64,
        /// The joint's state.
        state: Bolted,
    },
    /// The weld.
    Weld {
        /// The force across it, N.
        force: f64,
        /// Its throat's utilisation.
        utilisation: f64,
        /// The force across it that breaks it, N.
        breaks: f64,
    },
    /// The jib.
    Jib(Standing),
    /// The door skin.
    Skin(Skinned),
    /// The beam that tips.
    Tip(Tipping),
    /// The aluminium tubes.
    Alloy(Tubes),
    /// The car door.
    Door(Hung),
    /// The beams of several sections.
    Sections(Sectioned),
    /// The long beams.
    Unheld(Toppled),
    /// The frames and the boom.
    Giving(Drooped),
    /// The crates on their deck.
    Lashed(Tipped),
    /// The lifting gear.
    Rigged(Pulled),
    /// The ropes.
    Parting(Whipped),
    /// The winches.
    Wound(Wound),
    /// The nuts.
    Seizing([Studded; STUDS]),
    /// The arms.
    Snapping(Snapped),
}

/// One station's specimen and where its test stands.
enum Test {
    Bend { hinge: Hinge, tip: f64, moment: f64, released: bool },
    Press { column: Column, force: f64, bow: Option<f64> },
    Bolt { clamp: Clamp, shear: f64 },
    Weld { fillet: Fillet, force: f64 },
    Jib(Box<JibPull>),
    Skin(Box<DoorSkin>),
    Tip(Box<Tip>),
    Alloy(Box<Alloys>),
    Door(Box<CarDoor>),
    Sections(Box<Sections>),
    Unheld(Box<LongBeams>),
    Giving(Box<Giving>),
    Lashed(Box<Lashed>),
    Rigged(Box<Rigged>),
    Parting(Box<Parting>),
    Wound(Box<Winches>),
    Seizing(Box<Seizing>),
    Snapping(Box<Snapping>),
}

/// The testing machine.
pub struct TestingMachine {
    world: World,
    test: Test,
    /// The station on the machine.
    pub station: Station,
}

/// An SHS 100 × 100 × 5 mm's properties.
fn shs() -> kn_structure::Properties {
    let m = Meters::new;
    Profile::Box { height: m(0.1), width: m(0.1), wall: m(0.005), corner: m(0.0075) }.properties()
}

/// An M12 class 8.8 bolt: pitch 1.75 mm, pitch diameter 10.863 mm and stress area 84.3 mm² (ISO 724, ISO 898-1), the
/// head's mean friction radius 7.75 mm (18 mm across flats over a 13 mm hole), friction 0.12 in thread and head.
const M12: Bolt = Bolt {
    pitch: Meters::new(0.00175),
    pitch_diameter: Meters::new(0.010_863),
    stress_area: SquareMeters::new(84.3e-6),
    head_radius: Meters::new(0.007_75),
    thread_friction: 0.12,
    head_friction: 0.12,
    ultimate: Pascals::new(800e6),
    shear_factor: 0.6,
};

impl Test {
    /// A fresh specimen for `station`.
    fn new(station: Station) -> Self {
        let weld = Self::Weld {
            fillet: Fillet {
                throat: Meters::new(0.004),
                length: Meters::new(0.1),
                ultimate: Pascals::new(ULTIMATE),
                correlation: 0.9,
            },
            force: 0.0,
        };
        match station {
            Station::Bend => {
                let p = shs();
                let stiffness = NewtonMetersPerRadian::new(3.0 * E * p.major.second_moment.value() / ARM);
                let plastic = NewtonMeters::new(p.major.plastic.value() * YIELD);
                Self::Bend { hinge: Hinge::new(stiffness, plastic, 0.01), tip: 0.0, moment: 0.0, released: false }
            }
            Station::Press => {
                let section = Profile::Tube { diameter: Meters::new(0.0603), wall: Meters::new(0.004) }.properties();
                let column = Column {
                    section,
                    modulus: Pascals::new(E),
                    yield_strength: Pascals::new(YIELD),
                    length: Meters::new(2.0),
                };
                Self::Press { column, force: 0.0, bow: None }
            }
            Station::Bolt => {
                let preload = Newtons::new(0.7 * M12.ultimate.value() * M12.stress_area.value());
                let clamp = Clamp { bolt: M12, preload, faying_friction: 0.3, surfaces: 1 };
                Self::Bolt { clamp, shear: 0.0 }
            }
            Station::Weld => weld,
            Station::Jib => JibPull::new().map_or(weld, |jib| Self::Jib(Box::new(jib))),
            Station::Tip => Self::Tip(Box::new(Tip::new())),
            Station::Alloy => Alloys::new().map_or(weld, |tubes| Self::Alloy(Box::new(tubes))),
            Station::Sections => Sections::new().map_or(weld, |beams| Self::Sections(Box::new(beams))),
            Station::Unheld => LongBeams::new().map_or(weld, |beams| Self::Unheld(Box::new(beams))),
            Station::Giving => Giving::new().map_or(weld, |all| Self::Giving(Box::new(all))),
            Station::Lashed => Lashed::new().map_or(weld, |deck| Self::Lashed(Box::new(deck))),
            Station::Rigged => Rigged::new().map_or(weld, |gear| Self::Rigged(Box::new(gear))),
            Station::Wound => Winches::new().map_or(weld, |two| Self::Wound(Box::new(two))),
            Station::Seizing => Self::Seizing(Box::default()),
            Station::Snapping => Snapping::new().map_or(weld, |arms| Self::Snapping(Box::new(arms))),
            Station::Parting => Parting::new().map_or(weld, |ropes| Self::Parting(Box::new(ropes))),
            Station::Skin => DoorSkin::new().map_or(weld, |skin| Self::Skin(Box::new(skin))),
            Station::Door => CarDoor::new().map_or(weld, |door| Self::Door(Box::new(door))),
        }
    }

    /// One frame of the ram.
    fn frame(&mut self) {
        match self {
            Self::Bend { hinge, tip, moment, released } => {
                if *released {
                    return;
                }
                *tip += BEND.0 * FRAME;
                *moment = hinge.turn(Radians::new(*tip / ARM)).value();
                if *tip >= BEND.1 {
                    // Let go: the moment falls to nothing elastically and the tip springs back to its plastic set.
                    *moment = 0.0;
                    *tip = hinge.load(NewtonMeters::new(0.0)).value() * ARM;
                    *released = true;
                }
            }
            Self::Press { column, force, bow } => match bow {
                None => {
                    *force += 5e3 * FRAME;
                    let resistance = column.resistance(Curve::A).value();
                    if *force >= resistance {
                        *force = resistance;
                        *bow = Some(0.0);
                    }
                }
                Some(b) if *b < 0.2 => {
                    *b += 0.005 * FRAME;
                    let buckled = Newtons::new(column.resistance(Curve::A).value());
                    *force = column.after_buckling(Meters::new(*b), buckled).value();
                }
                Some(_) => {}
            },
            Self::Bolt { clamp, shear } => {
                if clamp.state(Newtons::new(*shear)) != Bolted::Broken {
                    *shear += 2e3 * FRAME;
                }
            }
            Self::Weld { fillet, force } => {
                if fillet.throat(Newtons::new(*force), Newtons::new(0.0)).utilisation < 1.0 {
                    *force += 10e3 * FRAME;
                }
            }
            Self::Jib(jib) => jib.frame(),
            Self::Skin(skin) => skin.frame(),
            Self::Tip(tip) => tip.frame(),
            Self::Alloy(tubes) => tubes.frame(),
            Self::Door(door) => door.frame(),
            Self::Sections(beams) => beams.frame(),
            Self::Unheld(beams) => beams.frame(),
            Self::Giving(all) => all.frame(),
            Self::Lashed(deck) => deck.frame(),
            Self::Rigged(gear) => gear.frame(),
            Self::Parting(ropes) => ropes.frame(),
            Self::Wound(two) => two.frame(),
            Self::Seizing(nuts) => nuts.frame(),
            Self::Snapping(arms) => arms.frame(),
        }
    }

    /// What it reads.
    fn gauge(&self) -> Gauge {
        match self {
            Self::Bend { hinge, tip, moment, released } => Gauge::Bend {
                force: moment / ARM,
                tip: *tip,
                plastic: hinge.plastic.value(),
                hinged: hinge.plastic.value().abs() > 0.0,
                released: *released,
            },
            Self::Press { column, force, bow } => {
                Gauge::Press { force: *force, resistance: column.resistance(Curve::A).value(), bow: *bow }
            }
            Self::Bolt { clamp, shear } => Gauge::Bolt {
                preload: clamp.preload.value(),
                torque: clamp.bolt.torque(clamp.preload).value(),
                shear: *shear,
                state: clamp.state(Newtons::new(*shear)),
            },
            Self::Weld { fillet, force } => Gauge::Weld {
                force: *force,
                utilisation: fillet.throat(Newtons::new(*force), Newtons::new(0.0)).utilisation,
                breaks: fillet.breaking_force().value(),
            },
            Self::Jib(jib) => Gauge::Jib(jib.standing()),
            Self::Skin(skin) => Gauge::Skin(skin.standing()),
            Self::Tip(tip) => Gauge::Tip(tip.standing()),
            Self::Alloy(tubes) => Gauge::Alloy(tubes.standing()),
            Self::Door(door) => Gauge::Door(door.standing()),
            Self::Sections(beams) => Gauge::Sections(beams.standing()),
            Self::Unheld(beams) => Gauge::Unheld(beams.standing()),
            Self::Giving(all) => Gauge::Giving(all.standing()),
            Self::Lashed(deck) => Gauge::Lashed(deck.standing()),
            Self::Rigged(gear) => Gauge::Rigged(gear.standing()),
            Self::Parting(ropes) => Gauge::Parting(ropes.standing()),
            Self::Wound(two) => Gauge::Wound(two.standing()),
            Self::Seizing(nuts) => Gauge::Seizing(nuts.standing()),
            Self::Snapping(arms) => Gauge::Snapping(arms.standing()),
        }
    }
}

impl TestingMachine {
    /// The machine with a fresh specimen at `station`.
    #[must_use]
    pub fn new(station: Station) -> Self {
        let mut world = World::new(Settings::default());
        let test = Test::new(station);
        if station == Station::Tip {
            // Its beams, six metres long, lie on two sleepers of their own.
            for x in [-3.0, 3.0] {
                let sleeper = Shape::cuboid(DVec3::new(0.2, 1.38, 2.4));
                let _ =
                    world.add_body(&BodyDesc::fixed(sleeper, Material::CONCRETE, Pose::at(DVec3::new(x, 0.69, 0.0))));
            }
            return Self { world, test, station };
        }
        let fixed = |size: DVec3, at: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        // The machine's bed and its frame's two posts and crosshead, and the specimen between them.
        let _ = world.add_body(&fixed(DVec3::new(3.0, 0.3, 1.0), DVec3::Y * 0.15));
        for x in [-1.2, 1.2] {
            let _ = world.add_body(&fixed(DVec3::new(0.2, 2.6, 0.2), DVec3::new(x, 1.6, 0.0)));
        }
        let _ = world.add_body(&fixed(DVec3::new(2.6, 0.3, 0.4), DVec3::Y * 3.05));
        Self { world, test, station }
    }

    /// The world, to draw.
    #[must_use]
    pub fn world(&self) -> &World {
        match &self.test {
            Test::Jib(jib) => jib.world(),
            Test::Skin(skin) => skin.world(),
            Test::Alloy(tubes) => tubes.world(),
            Test::Door(door) => door.world(),
            Test::Sections(beams) => beams.world(),
            Test::Unheld(beams) => beams.world(),
            Test::Giving(all) => all.world(),
            Test::Lashed(deck) => deck.world(),
            Test::Rigged(gear) => gear.world(),
            Test::Parting(ropes) => ropes.world(),
            Test::Wound(two) => two.world(),
            Test::Snapping(arms) => arms.world(),
            _ => &self.world,
        }
    }

    /// What stands on it that no body shows, as boxes: the jib's members, the beam that tips, the I-beams' flanges.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        match &self.test {
            Test::Jib(jib) => jib.parts(),
            Test::Tip(tip) => tip.parts(),
            Test::Sections(beams) => beams.parts(),
            Test::Unheld(beams) => beams.parts(),
            Test::Giving(all) => all.parts(),
            Test::Lashed(deck) => deck.parts(),
            Test::Rigged(gear) => gear.parts(),
            Test::Parting(ropes) => ropes.parts(),
            Test::Wound(two) => two.parts(),
            Test::Seizing(nuts) => nuts.parts(),
            Test::Snapping(arms) => arms.parts(),
            _ => Vec::new(),
        }
    }

    /// The beams that their [`Self::parts`] show whole: the thin plate that the solver has for one stands within them, and drawn too it would show
    /// at their faces.
    #[must_use]
    pub fn clad(&self) -> Vec<BodyId> {
        match &self.test {
            Test::Unheld(beams) => beams.clad(),
            Test::Giving(all) => all.clad(),
            _ => Vec::new(),
        }
    }

    /// Where a body is drawn, where it gives under its load; `None` for one drawn where it is.
    #[must_use]
    pub fn drawn(&self, body: BodyId) -> Option<Pose> {
        if let Test::Giving(all) = &self.test { all.drawn(body) } else { None }
    }

    /// The rams on its specimens, but for the first four stations': the foot and the eye of each, [`super::SHUT`] apart where it holds nothing.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        match &self.test {
            Test::Tip(tip) => tip.rams(),
            Test::Alloy(tubes) => tubes.rams(),
            Test::Door(door) => door.rams(),
            Test::Sections(beams) => beams.rams(),
            Test::Unheld(beams) => beams.rams(),
            Test::Lashed(deck) => deck.rams(),
            Test::Rigged(gear) => gear.rams(),
            Test::Parting(ropes) => ropes.rams(),
            Test::Snapping(arms) => arms.rams(),
            _ => Vec::new(),
        }
    }

    /// Where the drums of its winches stand, and how far each has turned about x, rad, and how fast, rad/s; none at another station.
    #[must_use]
    pub fn drums(&self) -> Vec<(DVec3, [f64; 2])> {
        if let Test::Wound(two) = &self.test { two.drums() } else { Vec::new() }
    }

    /// One 60 fps frame of the ram.
    pub fn frame(&mut self) {
        self.test.frame();
    }

    /// What the machine reads.
    #[must_use]
    pub fn gauge(&self) -> Gauge {
        self.test.gauge()
    }
}
