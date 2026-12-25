//! The bench on show: which of `kn-stress`'s benches stands, its station, its one act, its frame, and what the lab
//! draws of it beside its world's bodies: loose parts as boxes, a hull's own shell, the water around it and the camera's
//! place.

use kn_dust::Cloud;
use kn_math::DVec3;
use kn_physics::{BodyId, Pose, Shape, World};
use kn_stress::air_water::{
    Adrift, Aground, AirWaterKind, Airstrip, Alongside, Anchorage, Beach, BlindFlight, Climb, Dive, FORD, Fireboat,
    Firth, FloatPlane, Ford, Frozen, Heaving, Helipad, Inclining, JetBoat, Lane, Logjam, Model, Roadstead, RunUp,
    Runabout, Scene, ScrewStand, SeaWater, Seen, Slipway, Snatch, SternDrive, Tow, Tunnel, Twins, Wakes, Washout,
    riverbed,
};

/// How many stations each bench has; the sixth's are the monster scenes.
pub(crate) const STATIONS: [u8; 6] = [6, 17, 10, 11, 4, 6];

/// The bench on show.
pub(crate) enum Rig {
    /// Bench 1, the wind tunnel.
    Tunnel(Box<Tunnel>),
    /// Bench 2, the helicopter.
    Helipad(Box<Helipad>),
    /// Bench 2, the aeroplane that lands.
    Airstrip(Box<Airstrip>),
    /// Bench 3, the boat on its stern drive.
    Drive(Box<SternDrive>),
    /// Bench 3, the chart of a coast and its tides.
    Firth(Box<Firth>),
    /// Bench 4, the boat at a quay.
    Alongside(Box<Alongside>),
    /// Bench 4, the boat cooled by the sea.
    SeaWater(Box<SeaWater>),
    /// Bench 2, the aeroplane on floats.
    Floats(Box<FloatPlane>),
    /// Bench 2, the aeroplane in a dive.
    Dive(Box<Dive>),
    /// Bench 2, the helicopter run up on its legs.
    RunUp(Box<RunUp>),
    /// Bench 2, a light aeroplane in cloud.
    Blind(Box<BlindFlight>),
    /// Bench 2, the aeroplane whose speed tube has iced over.
    Climb(Box<Climb>),
    /// Bench 3, the tilt test.
    Tilt(Box<Inclining>),
    /// Bench 3, the towing tank.
    Tow(Box<Tow>),
    /// Bench 3, the planing boat.
    Plane(Box<Runabout>),
    /// Bench 3, a beach in a blow.
    Beach(Box<Beach>),
    /// Bench 3, the boat that takes the ground as the tide leaves her.
    Aground(Box<Aground>),
    /// Bench 3, the slipway.
    Slipway(Box<Slipway>),
    /// Bench 3, the passing boat's wake.
    Wakes(Box<Wakes>),
    /// Bench 4, the screw and the rudder in its wash.
    Screw(Box<ScrewStand>),
    /// Bench 4, the waterjet and its bucket.
    Jet(Box<JetBoat>),
    /// Bench 4, the holed barges.
    Barges(Box<Twins>),
    /// Bench 4, boats at anchor in a gale.
    Anchorage(Box<Anchorage>),
    /// Bench 4, a boat weighing her anchor.
    Heaving(Box<Heaving>),
    /// Bench 4, two boats at anchor in a short sea.
    Snatch(Box<Snatch>),
    /// Bench 4, two boats adrift in a gale.
    Adrift(Box<Adrift>),
    /// Bench 4, two boats at anchor in a swell.
    Roadstead(Box<Roadstead>),
    /// Bench 4, a fire boat and a launch.
    Fireboat(Box<Fireboat>),
    /// Bench 5, the ford.
    Ford(Box<Ford>),
    /// Bench 5, the frozen lake.
    Frozen(Box<Frozen>),
    /// Bench 5, two bridges in a flood.
    Washout(Box<Washout>),
    /// Bench 5, logs at a low bridge.
    Logjam(Box<Logjam>),
    /// Bench 6, a monster scene.
    Scene(Box<Scene>),
}

/// Bench 1's model at `station`.
const fn model(station: u8) -> Model {
    match station {
        0 => Model::Cube,
        1 => Model::Pole,
        2 => Model::Pickup,
        3 => Model::Wing,
        4 => Model::Radiator,
        _ => Model::Sprung,
    }
}

impl Rig {
    /// Bench `bench` (1 to 6) at `station`, the wind tunnel in `wind` m/s, the sixth's scene `kind` at `scale`.
    pub(crate) fn build((bench, station): (u8, u8), wind: f64, (kind, scale): (AirWaterKind, u32)) -> Self {
        match (bench, station) {
            (1, _) => Self::Tunnel(Box::new(Tunnel::new(model(station), wind))),
            (2, 0) => Self::Helipad(Box::new(Helipad::new(Lane::Hover))),
            (2, 1) => Self::Helipad(Box::new(Helipad::new(Lane::Descent))),
            (2, 2) => Self::Helipad(Box::new(Helipad::new(Lane::EngineOut))),
            (2, 3) => Self::Helipad(Box::new(Helipad::new(Lane::PushOver))),
            (2, 4) => Self::Helipad(Box::new(Helipad::new(Lane::Post))),
            (2, 5) => Self::Helipad(Box::new(Helipad::new(Lane::Icing))),
            (2, 6) => Self::Helipad(Box::new(Helipad::new(Lane::Deck))),
            (2, 7) => Self::Helipad(Box::new(Helipad::new(Lane::Dusty))),
            (2, 8) => Self::Airstrip(Box::default()),
            (2, 9) => Self::RunUp(Box::default()),
            (2, 10) => Self::Helipad(Box::new(Helipad::new(Lane::Uneven))),
            (2, 11) => Self::Floats(Box::default()),
            (2, 12) => Self::Dive(Box::default()),
            (2, 13) => Self::Blind(Box::default()),
            (2, 14) => Self::Climb(Box::default()),
            (2, 15) => Self::Helipad(Box::new(Helipad::new(Lane::Snow))),
            (2, _) => Self::Helipad(Box::new(Helipad::new(Lane::Spray))),
            (3, 0) => Self::Tilt(Box::default()),
            (3, 1) => Self::Tow(Box::default()),
            (3, 2) => Self::Plane(Box::default()),
            (3, 3) => Self::Wakes(Box::default()),
            (3, 4) => Self::Beach(Box::default()),
            (3, 5) => Self::Aground(Box::default()),
            (3, 6) => Self::Slipway(Box::default()),
            (3, 7) => Self::Plane(Box::new(Runabout::on_foils())),
            (3, 8) => Self::Drive(Box::default()),
            (3, _) => Self::Firth(Box::default()),
            (4, 0) => Self::Screw(Box::default()),
            (4, 1) => Self::Jet(Box::default()),
            (4, 2) => Self::Barges(Box::default()),
            (4, 3) => Self::Anchorage(Box::default()),
            (4, 4) => Self::SeaWater(Box::default()),
            (4, 5) => Self::Alongside(Box::default()),
            (4, 6) => Self::Heaving(Box::default()),
            (4, 7) => Self::Snatch(Box::default()),
            (4, 8) => Self::Adrift(Box::default()),
            (4, 9) => Self::Roadstead(Box::default()),
            (4, _) => Self::Fireboat(Box::default()),
            (5, 0) => Self::Ford(Box::default()),
            (5, 1) => Self::Frozen(Box::default()),
            (5, 2) => Self::Washout(Box::default()),
            (5, _) => Self::Logjam(Box::default()),
            _ => Self::Scene(Box::new(kind.scene(scale))),
        }
    }

    /// The bench's one act.
    pub(crate) fn act(&mut self) {
        match self {
            Self::Tunnel(rig) => rig.act(),
            Self::Helipad(rig) => rig.act(),
            Self::Airstrip(rig) => rig.act(),
            Self::RunUp(rig) => rig.act(),
            Self::Blind(rig) => rig.act(),
            Self::Climb(rig) => rig.act(),
            Self::Drive(rig) => rig.act(),
            Self::Firth(rig) => rig.act(),
            Self::SeaWater(rig) => rig.act(),
            Self::Alongside(rig) => rig.act(),
            Self::Floats(rig) => rig.act(),
            Self::Dive(rig) => rig.act(),
            Self::Tilt(rig) => rig.act(),
            Self::Tow(rig) => rig.act(),
            Self::Plane(rig) => rig.act(),
            Self::Wakes(rig) => rig.act(),
            Self::Beach(rig) => rig.act(),
            Self::Aground(rig) => rig.act(),
            Self::Slipway(rig) => rig.act(),
            Self::Screw(rig) => rig.act(),
            Self::Jet(rig) => rig.act(),
            Self::Barges(rig) => rig.vent(),
            Self::Anchorage(rig) => rig.act(),
            Self::Heaving(rig) => rig.act(),
            Self::Snatch(rig) => rig.act(),
            Self::Logjam(rig) => rig.act(),
            Self::Adrift(rig) => rig.act(),
            Self::Roadstead(rig) => rig.act(),
            Self::Fireboat(rig) => rig.act(),
            Self::Ford(_) | Self::Frozen(_) | Self::Washout(_) | Self::Scene(_) => {}
        }
    }

    /// Whether its act changes what stands in its world, so that it is drawn again. A craft that is put back to its start
    /// after its last act is seen by its place ([`act`](crate::sim::act)) and need not be here.
    pub(crate) const fn restands(&self) -> bool {
        matches!(
            self,
            Self::Tunnel(_)
                | Self::Alongside(_)
                | Self::Firth(_)
                | Self::Wakes(_)
                | Self::Anchorage(_)
                | Self::Heaving(_)
                | Self::Snatch(_)
                | Self::Adrift(_)
                | Self::Roadstead(_)
                | Self::Fireboat(_)
                | Self::Logjam(_)
                | Self::Airstrip(_)
                | Self::RunUp(_)
                | Self::Dive(_)
                | Self::Blind(_)
                | Self::Climb(_)
        )
    }

    /// One 60 fps frame of a bench; the monster scenes are stepped by the lab, which keeps their times.
    pub(crate) fn frame(&mut self) {
        match self {
            Self::Tunnel(rig) => rig.frame(),
            Self::Helipad(rig) => rig.frame(),
            Self::Airstrip(rig) => rig.frame(),
            Self::RunUp(rig) => rig.frame(),
            Self::Blind(rig) => rig.frame(),
            Self::Climb(rig) => rig.frame(),
            Self::Drive(rig) => rig.frame(),
            Self::Firth(rig) => rig.frame(),
            Self::SeaWater(rig) => rig.frame(),
            Self::Alongside(rig) => rig.frame(),
            Self::Floats(rig) => rig.frame(),
            Self::Dive(rig) => rig.frame(),
            Self::Tilt(rig) => rig.frame(),
            Self::Tow(rig) => rig.frame(),
            Self::Plane(rig) => rig.frame(),
            Self::Wakes(rig) => rig.frame(),
            Self::Beach(rig) => rig.frame(),
            Self::Aground(rig) => rig.frame(),
            Self::Slipway(rig) => rig.frame(),
            Self::Screw(rig) => rig.frame(),
            Self::Jet(rig) => rig.frame(),
            Self::Barges(rig) => rig.frame(),
            Self::Anchorage(rig) => rig.frame(),
            Self::Heaving(rig) => rig.frame(),
            Self::Snatch(rig) => rig.frame(),
            Self::Adrift(rig) => rig.frame(),
            Self::Roadstead(rig) => rig.frame(),
            Self::Fireboat(rig) => rig.frame(),
            Self::Ford(rig) => rig.frame(),
            Self::Frozen(rig) => rig.frame(),
            Self::Washout(rig) => rig.frame(),
            Self::Logjam(rig) => rig.frame(),
            Self::Scene(_) => {}
        }
    }

    /// Its world, whose bodies are drawn; none where its hull is drawn from its own shell or parts, the collider
    /// being a smaller box, or where it has no world.
    pub(crate) fn world(&self) -> Option<&World> {
        match self {
            Self::Tunnel(rig) => Some(rig.world()),
            Self::Helipad(rig) => rig.world(),
            Self::Airstrip(rig) => Some(rig.world()),
            Self::RunUp(rig) => Some(rig.world()),
            Self::Blind(rig) => Some(rig.world()),
            Self::Climb(rig) => Some(rig.world()),
            Self::Drive(rig) => Some(rig.world()),
            Self::SeaWater(rig) => Some(rig.world()),
            Self::Alongside(rig) => Some(rig.world()),
            Self::Floats(rig) => Some(rig.world()),
            Self::Dive(rig) => Some(rig.world()),
            Self::Wakes(rig) => Some(rig.world()),
            Self::Beach(rig) => Some(rig.world()),
            Self::Slipway(rig) => Some(rig.world()),
            Self::Jet(rig) => Some(rig.world()),
            Self::Anchorage(rig) => Some(rig.world()),
            Self::Heaving(rig) => Some(rig.world()),
            Self::Snatch(rig) => Some(rig.world()),
            Self::Adrift(rig) => Some(rig.world()),
            Self::Roadstead(rig) => Some(rig.world()),
            Self::Fireboat(rig) => Some(rig.world()),
            Self::Ford(rig) => Some(rig.world()),
            Self::Frozen(rig) => Some(rig.world()),
            Self::Washout(rig) => Some(rig.world()),
            Self::Logjam(rig) => Some(rig.world()),
            Self::Scene(rig) => Some(rig.world()),
            Self::Tilt(_)
            | Self::Tow(_)
            | Self::Plane(_)
            | Self::Screw(_)
            | Self::Barges(_)
            | Self::Aground(_)
            | Self::Firth(_) => None,
        }
    }

    /// What its world does not show, as boxes: size, m, and place.
    pub(crate) fn parts(&self) -> Vec<(DVec3, Pose)> {
        match self {
            Self::Helipad(rig) => rig.parts(),
            Self::Tilt(rig) => rig.parts(),
            Self::Screw(rig) => rig.parts(),
            Self::Jet(rig) => rig.parts(),
            Self::Barges(rig) => rig.parts(),
            Self::Anchorage(rig) => rig.parts(),
            Self::Heaving(rig) => rig.parts(),
            Self::Snatch(rig) => rig.parts(),
            Self::Adrift(rig) => rig.parts(),
            Self::Roadstead(rig) => rig.parts(),
            Self::Fireboat(rig) => rig.parts(),
            Self::Slipway(rig) => rig.painter().into_iter().collect(),
            Self::Plane(rig) => rig.parts(),
            Self::Washout(rig) => rig.columns(),
            _ => Vec::new(),
        }
    }

    /// The logs that a river has brought.
    pub(crate) fn drift(&self) -> Vec<(Shape, Pose)> {
        if let Self::Washout(rig) = self { rig.drift() } else { Vec::new() }
    }

    /// What its craft move that is no body of its world's: rotors, propellers and screws, rudders and wheels.
    pub(crate) fn seen(&self) -> Seen {
        match self {
            Self::Tunnel(rig) => Seen { sweeps: rig.fan().into_iter().collect(), ..Seen::default() },
            Self::Helipad(rig) => Seen { sweeps: rig.sweeps(), ..Seen::default() },
            Self::Jet(rig) => Seen { sweeps: rig.sweep().into_iter().collect(), ..Seen::default() },
            Self::Ford(rig) => Seen { wheels: rig.wheels(), ..Seen::default() },
            Self::Frozen(rig) => Seen { wheels: rig.wheels(), ..Seen::default() },
            Self::Airstrip(rig) => rig.seen(),
            Self::RunUp(rig) => rig.seen(),
            Self::Blind(rig) => rig.seen(),
            Self::Climb(rig) => rig.seen(),
            Self::Drive(rig) => rig.seen(),
            Self::SeaWater(rig) => rig.seen(),
            Self::Alongside(rig) => rig.seen(),
            Self::Floats(rig) => rig.seen(),
            Self::Dive(rig) => rig.seen(),
            Self::Scene(rig) => rig.seen(),
            _ => Seen::default(),
        }
    }

    /// The ice on its blades or on its lake, as boxes: size, m, and place.
    pub(crate) fn ice(&self) -> Vec<(DVec3, Pose)> {
        match self {
            Self::Helipad(rig) => rig.ice(),
            Self::Frozen(rig) => rig.ice(),
            _ => Vec::new(),
        }
    }

    /// The dust in its air.
    pub(crate) fn dust(&self) -> Option<&Cloud> {
        if let Self::Helipad(rig) = self { rig.dust() } else { None }
    }

    /// Its hull's own shell where it is, as triangles.
    pub(crate) fn hull(&self) -> Vec<[DVec3; 3]> {
        match self {
            Self::Tow(rig) => rig.hull(),
            Self::Plane(rig) => rig.hull(),
            Self::Aground(rig) => rig.hull(),
            Self::Slipway(rig) => rig.hull(),
            Self::Floats(rig) => rig.floats(),
            Self::Drive(rig) => rig.hull(),
            Self::SeaWater(rig) => rig.hull(),
            Self::Alongside(rig) => rig.hull(),
            Self::Jet(rig) => rig.hull(),
            Self::Anchorage(rig) => rig.hull(),
            Self::Heaving(rig) => rig.hull(),
            Self::Snatch(rig) => rig.hull(),
            Self::Adrift(rig) => rig.hull(),
            Self::Roadstead(rig) => rig.hull(),
            Self::Fireboat(rig) => rig.hull(),
            _ => Vec::new(),
        }
    }

    /// The water's height at `(x, z)`, m, on a bench with water.
    pub(crate) fn water(&self, x: f64, z: f64) -> Option<f64> {
        match self {
            Self::Plane(rig) => Some(rig.surface(x)),
            Self::Snatch(rig) => Some(rig.surface(x)),
            Self::Adrift(rig) => Some(rig.surface(x)),
            Self::Roadstead(rig) => Some(rig.surface(x, z)),
            Self::Wakes(rig) => Some(rig.rise(x, z)),
            Self::Firth(rig) => Some(rig.level()),
            Self::Beach(rig) => Some(rig.water(x, z)),
            Self::Aground(rig) => Some(rig.surface(x, z)),
            Self::Slipway(_) | Self::Floats(_) | Self::Drive(_) | Self::SeaWater(_) | Self::Alongside(_) => Some(0.0),
            Self::Tilt(_)
            | Self::Tow(_)
            | Self::Screw(_)
            | Self::Jet(_)
            | Self::Barges(_)
            | Self::Anchorage(_)
            | Self::Fireboat(_)
            | Self::Heaving(_) => Some(0.0),
            Self::Ford(_) => {
                let under = riverbed(DVec3::new(x, 0.0, z));
                // Under the road where the river is not, so that only the river shows.
                Some(if under.level > under.bed { under.level } else { -0.05 })
            }
            // The lake, and under the shores where it is not.
            Self::Frozen(rig) => Some(if Frozen::ground(x) < 0.0 { rig.level() } else { -0.1 }),
            Self::Washout(rig) => Some(rig.water(x)),
            Self::Logjam(rig) => Some(rig.surface(x)),
            Self::Helipad(rig) => rig.sea(x, z),
            Self::Tunnel(_)
            | Self::Airstrip(_)
            | Self::RunUp(_)
            | Self::Dive(_)
            | Self::Blind(_)
            | Self::Climb(_)
            | Self::Scene(_) => None,
        }
    }

    /// The ground's height at `(x, z)`, m, where the lab draws it: the ford's road and riverbed, the lake's shores
    /// and its bed.
    pub(crate) fn ground(&self, x: f64, z: f64) -> Option<f64> {
        match self {
            Self::Ford(_) => Some(riverbed(DVec3::new(x, 0.0, z)).bed),
            Self::Frozen(_) => Some(Frozen::ground(x)),
            _ => None,
        }
    }

    /// Whether its hull's own shell is drawn for `body`, whose collider is not all of it.
    pub(crate) fn shelled(&self, body: BodyId) -> bool {
        match self {
            Self::Slipway(rig) => rig.boat() == Some(body),
            Self::Floats(rig) => rig.is_float(body),
            Self::Dive(rig) => rig.on_wing(body),
            Self::Drive(rig) => rig.boat() == Some(body),
            Self::SeaWater(rig) => rig.body() == Some(body),
            Self::Alongside(rig) => rig.body() == Some(body),
            Self::Jet(rig) => rig.body() == Some(body),
            Self::Anchorage(rig) => rig.is_boat(body),
            Self::Snatch(rig) => rig.is_boat(body),
            Self::Adrift(rig) => rig.is_boat(body),
            Self::Roadstead(rig) => rig.is_boat(body),
            Self::Fireboat(rig) => rig.is_boat(body),
            Self::Heaving(rig) => rig.body() == Some(body),
            _ => false,
        }
    }

    /// The sand's height at `(x, z)`, m, as what lies on it leaves it.
    pub(crate) fn sand(&self, x: f64, z: f64) -> Option<f64> {
        if let Self::Aground(rig) = self { Some(rig.sand(x, z)) } else { None }
    }

    /// Where the craft the camera goes along with is.
    pub(crate) fn followed(&self) -> Option<DVec3> {
        match self {
            Self::Helipad(rig) => rig.place(),
            Self::Airstrip(rig) => rig.place(),
            Self::Blind(rig) => rig.pose().map(|p| p.position),
            Self::Climb(rig) => rig.pose().map(|p| p.position),
            Self::Floats(rig) => rig.place(),
            Self::Dive(rig) => rig.place(),
            Self::Drive(rig) => rig.place(),
            Self::SeaWater(rig) => rig.place(),
            Self::Tow(rig) => rig.place(),
            Self::Plane(rig) => rig.place(),
            Self::Jet(rig) => rig.place(),
            Self::Slipway(rig) => rig.place(),
            _ => None,
        }
    }

    /// Where the camera looks and how far back it stands, m; none on the monster scenes, framed by their bodies.
    pub(crate) fn view(&self) -> Option<(DVec3, f64)> {
        let at = self.followed().unwrap_or(DVec3::ZERO);
        let ([_, far], ..) = FORD;
        Some(match self {
            Self::Tunnel(_) => (DVec3::new(1.0, 1.5, 0.0), 9.0),
            Self::Helipad(_) | Self::Airstrip(_) | Self::Floats(_) | Self::Dive(_) => (at, 16.0),
            Self::RunUp(_) => (DVec3::Y * 1.5, 15.0),
            Self::Blind(_) | Self::Climb(_) => (at + DVec3::Y * 1.5, 14.0),
            Self::Tilt(_) => (DVec3::new(0.0, 0.5, 0.0), 11.0),
            Self::Tow(_) => (at, 30.0),
            Self::Firth(_) => (DVec3::new(0.0, 1.0, 0.0), 26.0),
            Self::Plane(_) | Self::Drive(_) => (at, 13.0),
            Self::SeaWater(_) => (at, 18.0),
            Self::Alongside(_) => (DVec3::Z * 4.0, 17.0),
            Self::Wakes(_) => (DVec3::new(0.0, 0.0, 6.0), 34.0),
            Self::Beach(_) => (DVec3::new(-16.0, 0.0, 0.0), 40.0),
            Self::Aground(_) => (DVec3::new(-13.0, -0.4, 0.0), 13.0),
            Self::Slipway(_) => (at, 20.0),
            Self::Screw(_) => (DVec3::new(-0.2, -0.8, 0.0), 4.0),
            Self::Jet(_) => (at, 18.0),
            Self::Barges(_) => (DVec3::ZERO, 22.0),
            Self::Anchorage(_) | Self::Snatch(_) => (DVec3::new(16.0, -2.0, 0.0), 52.0),
            Self::Adrift(rig) => (rig.place() + DVec3::X * 20.0, 62.0),
            Self::Fireboat(_) => (DVec3::new(10.0, 1.0, 8.0), 46.0),
            Self::Roadstead(_) => (DVec3::new(6.0, 0.0, 0.0), 58.0),
            Self::Heaving(_) => (DVec3::new(14.0, -2.0, 0.0), 30.0),
            Self::Ford(_) => (DVec3::new(0.5 * far, 0.0, 0.0), 46.0),
            Self::Frozen(_) => (DVec3::new(34.0, 0.0, 0.0), 58.0),
            Self::Washout(_) => (DVec3::new(0.0, -3.0, 0.0), 46.0),
            Self::Logjam(_) => (DVec3::new(-5.0, 0.0, 0.0), 26.0),
            Self::Scene(_) => return None,
        })
    }
}
