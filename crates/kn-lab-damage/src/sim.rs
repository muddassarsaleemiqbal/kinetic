//! The lab's bench: picked and set by keys, built, and stepped for one frame's four steps every frame, each frame's
//! time kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Pose, World};
use kn_shell::Cast;
use kn_stress::damage::{
    Against, Barrel, CrashRig, DRIVEN, DamageKind, DamageSplit, FatigueRig, Fighting, FireBay, FireYard, Made, Meadow,
    PoleCrash, Scene, Shutter, Sled, Stand, Station, TestingMachine, Workshop, WornYard, Wreck, Wreckers, YEAR,
    YardPart, bench,
};
use kn_stress::machines::forklift::Forklift;
use kn_stress::machines::lifter::{Lifter, Load};
use kn_stress::machines::telehandler::Telehandler;
use kn_stress::machines::whip::Whip;
use kn_units::Seconds;

use crate::barrel;
use crate::crane;
use crate::forklift;
use crate::lens::Lens;
use crate::look::Thing;
use crate::meadow;
use crate::pole;
use crate::shutter;
use crate::telehandler;
use crate::whip;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;
/// The largest scale a scene is built at.
const LARGEST: u32 = 8;
/// Frames the determinism check runs: two seconds.
const CHECKED: u32 = 120;

/// The crash rig's speeds, km/h: from 15 to 90 in steps of 15.
const SPEEDS: (f64, f64, f64) = (15.0, 90.0, 15.0);

/// How many times faster the wreck's time runs when hurried: an engine takes ten minutes to boil dry.
const HURRY: u32 = 8;

/// The scene the lab opens on, DW5, the fires: the lightest.
pub(crate) const FIRST: DamageKind = DamageKind::Fire;

/// The bench on the stand.
pub(crate) enum Rig {
    /// Bench 1, the testing machine.
    Machine(Box<TestingMachine>),
    /// Bench 2, the crash rig.
    Crash(Box<CrashRig>),
    /// Bench 2's second station, what comes after a crash.
    Wreck(Box<Wreck>),
    /// Bench 2's third station, a crash sled with somebody in it.
    Sled(Box<Sled>),
    /// Bench 3, the fatigue and corrosion rig.
    Fatigue(Box<FatigueRig>),
    /// Bench 4, the workshop bay.
    Workshop(Box<Workshop>),
    /// Bench 5, the fire bay.
    Fire(Box<FireBay>),
    /// Bench 5's second station, the fire yard.
    Yard(Box<FireYard>),
    /// Bench 5's third station, the meadow.
    Meadow(Box<Meadow>),
    /// Bench 6, a monster scene.
    Scene(Box<Scene>),
    /// Bench 7, the worn yard.
    Worn(Box<WornYard>),
    /// Bench 7's second stand, a mobile crane.
    Crane(Box<Lifter>),
    /// Bench 7's third stand, a forklift.
    Truck(Box<Forklift>),
    /// Bench 7's fourth stand, a telehandler.
    Reach(Box<Telehandler>),
    /// Bench 7's fifth stand, a tanker's barrel.
    Barrel(Box<Barrel>),
    /// Bench 7's sixth stand, a roller shutter.
    Shutter(Box<Shutter>),
    /// Bench 7's seventh stand, an air hose that comes apart.
    Hose(Box<Whip>),
    /// Bench 7's eighth stand, a truck into a power pole.
    Pole(Box<PoleCrash>),
}

/// Bench 5's stations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Fifth {
    /// The fire bay, under a frame of steel or aluminium.
    Bay(Made),
    /// The fire yard.
    Yard,
    /// The meadow.
    Meadow {
        /// Whether its day is damp.
        damp: bool,
        /// Whether spruces stand along its road.
        wooded: bool,
    },
}

/// Bench 7's stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Seventh {
    /// Worn parts beside sound ones.
    #[default]
    Worn,
    /// A mobile crane.
    Crane,
    /// A forklift.
    Truck,
    /// A telehandler.
    Reach,
    /// A tanker's barrel.
    Barrel,
    /// A roller shutter.
    Shutter,
    /// An air hose that comes apart.
    Hose,
    /// A truck into a power pole.
    Pole,
}

impl Rig {
    /// Where a body of its world is drawn: where it gives under its load, if it is one that does.
    pub(crate) fn drawn(&self, body: BodyId) -> Option<Pose> {
        let given = if let Self::Machine(machine) = self { machine.drawn(body) } else { None };
        given.or_else(|| self.world().pose(body))
    }

    /// Its world, to draw.
    pub(crate) fn world(&self) -> &World {
        match self {
            Self::Machine(machine) => machine.world(),
            Self::Crash(rig) => rig.world(),
            Self::Wreck(wreck) => wreck.world(),
            Self::Sled(sled) => sled.world(),
            Self::Fatigue(rig) => rig.world(),
            Self::Workshop(bay) => bay.world(),
            Self::Fire(bay) => bay.world(),
            Self::Yard(yard) => yard.world(),
            Self::Meadow(meadow) => meadow.world(),
            Self::Scene(scene) => scene.world(),
            Self::Worn(yard) => yard.world(),
            Self::Crane(crane) => crane.world(),
            Self::Truck(truck) => truck.world(),
            Self::Reach(machine) => machine.world(),
            Self::Barrel(barrel) => barrel.world(),
            Self::Shutter(door) => door.world(),
            Self::Hose(hose) => hose.world(),
            Self::Pole(crash) => crash.world(),
        }
    }

    /// The fire yard's, the wreck's or the crash's parts that its world does not hold.
    pub(crate) fn burning(&self) -> Vec<YardPart> {
        match self {
            Self::Yard(yard) => yard.parts(),
            Self::Meadow(meadow) => meadow.parts(),
            Self::Wreck(wreck) => wreck.parts(),
            Self::Crash(rig) => rig.parts(),
            _ => Vec::new(),
        }
    }

    /// The bodies that [`Self::parts`] show whole.
    pub(crate) fn clad(&self) -> Vec<BodyId> {
        if let Self::Machine(machine) = self { machine.clad() } else { Vec::new() }
    }

    /// What its world does not show, as boxes: size, m, and place.
    pub(crate) fn parts(&self) -> Vec<(DVec3, Pose)> {
        match self {
            Self::Machine(machine) => machine.parts(),
            Self::Worn(yard) => yard.parts(),
            Self::Crane(crane) => crane.ropes(),
            Self::Reach(machine) => machine.parts(),
            Self::Barrel(barrel) => barrel.parts(),
            Self::Shutter(door) => door.parts(),
            Self::Pole(crash) => crash.parts(),
            Self::Sled(sled) => sled.bags(),
            _ => Vec::new(),
        }
    }
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The bench's number, 1 to 7.
    pub(crate) bench: u8,
    pub(crate) rig: Rig,
    /// Bench 1's station.
    pub(crate) station: Station,
    /// Bench 5's station.
    fifth: Fifth,
    /// Bench 2's speed, km/h, its station: what comes after, or the crash; and how hard the car was driven, by its
    /// place in [`DRIVEN`].
    pub(crate) speed: f64,
    pub(crate) wreck: bool,
    /// What bench 2's crash rig drives its car into.
    pub(crate) against: Against,
    /// Its third station, the sled; and whether its first occupant has a belt, and a bag.
    pub(crate) sled: bool,
    pub(crate) has: (bool, bool),
    /// The steering wheel before both.
    pub(crate) wheel: kn_stress::damage::Wheel,
    pub(crate) driven: usize,
    /// Its time runs eight times as fast.
    pub(crate) hurry: bool,
    /// Bench 6's scene and scale.
    pub(crate) kind: DamageKind,
    pub(crate) scale: u32,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<DamageSplit>,
    /// The last calendar skip's time, ms, and how long it skipped, days.
    pub(crate) skipped: Option<(f64, f64)>,
    /// The last determinism check: its scene and scale, and its hashes on one thread and ten.
    pub(crate) checked: Option<(DamageKind, u32, [Option<u64>; 2])>,
    /// Asked to build the bench again.
    rebuild: bool,
    /// With new parts, on bench 7.
    serviced: bool,
    /// Bench 7's stand; what hangs on the crane's hook, and which load lies on the forklift.
    seventh: Seventh,
    hung: Load,
    pub(crate) freight: usize,
    /// Which load and slope the telehandler has.
    pub(crate) site: usize,
    /// What the shutter's last key did.
    pub(crate) note: Option<&'static str>,
    /// Whether the air hose has its sling.
    pub(crate) slung: bool,
    /// How the power pole's crash is set up.
    pub(crate) pole: Wreckers,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
    /// What they are painted by.
    pub(crate) lens: Lens,
}

impl Lab {
    /// The lab on bench 6 with its first scene at ×1.
    pub(crate) fn new() -> Self {
        let kind = FIRST;
        Self {
            bench: 6,
            rig: Rig::Scene(Box::new(scene(kind, 1))),
            station: Station::Bend,
            fifth: Fifth::Bay(Made::Steel),
            speed: 60.0,
            wreck: false,
            against: Against::Wall,
            sled: false,
            wheel: kn_stress::damage::Wheel::Folds,
            has: (true, true),
            driven: DRIVEN.len() - 1,
            hurry: false,
            kind,
            scale: 1,
            frames: Vec::new(),
            skipped: None,
            checked: None,
            rebuild: false,
            serviced: false,
            seventh: Seventh::default(),
            hung: Load::default(),
            freight: 0,
            site: 0,
            note: None,
            slung: false,
            pole: Wreckers::default(),
            drawn: false,
            lens: Lens::Off,
        }
    }
}

/// `kind` at `scale`; an empty scene for one not built.
fn scene(kind: DamageKind, scale: u32) -> Scene {
    kind.scene(scale).unwrap_or_default()
}

/// The worn yard, with new parts where `serviced`.
fn worn(serviced: bool) -> Rig {
    WornYard::new(serviced).map_or_else(|| Rig::Scene(Box::default()), |yard| Rig::Worn(Box::new(yard)))
}

/// The scene after `kind` in the design's order, back to the first after the last.
pub(crate) fn next(kind: DamageKind) -> DamageKind {
    let all = DamageKind::ALL;
    let at = all.iter().position(|&k| k == kind).map_or(0, |i| i + 1);
    all.get(at).or_else(|| all.first()).copied().unwrap_or(kind)
}

/// The keys that pick a bench or build it again.
fn picks(keys: &ButtonInput<KeyCode>, lab: &mut Lab) {
    for (key, bench) in [
        (KeyCode::Digit1, 1),
        (KeyCode::Digit2, 2),
        (KeyCode::Digit3, 3),
        (KeyCode::Digit4, 4),
        (KeyCode::Digit5, 5),
        (KeyCode::Digit6, 6),
        (KeyCode::Digit7, 7),
    ] {
        if keys.just_pressed(key) && lab.bench != bench {
            lab.bench = bench;
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::KeyX) {
        lab.lens = lab.lens.next();
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
}

/// The keys of the bench on show.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, time: Res<Time>, mut lab: ResMut<Lab>) {
    picks(&keys, &mut lab);
    match &mut lab.rig {
        Rig::Machine(_) => {
            if keys.just_pressed(KeyCode::Tab) {
                lab.station = lab.station.next();
                lab.rebuild = true;
            }
        }
        Rig::Crash(_) | Rig::Wreck(_) | Rig::Sled(_) => crash_keys(&keys, &mut lab),
        Rig::Fatigue(rig) => {
            if keys.just_pressed(KeyCode::KeyT) {
                rig.skip(12);
            }
            if keys.just_pressed(KeyCode::KeyN) {
                rig.skip(1);
            }
            if keys.just_pressed(KeyCode::KeyO) {
                rig.lift();
            }
        }
        Rig::Workshop(bay) => workshop_keys(&keys, bay),
        Rig::Fire(bay) => {
            fire_keys(&keys, bay);
            if keys.just_pressed(KeyCode::KeyG) {
                let made = if bay.made == Made::Steel { Made::Aluminium } else { Made::Steel };
                (lab.fifth, lab.rebuild) = (Fifth::Bay(made), true);
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.fifth, lab.rebuild) = (Fifth::Yard, true);
            }
        }
        Rig::Yard(yard) => {
            yard_keys(&keys, yard);
            if keys.just_pressed(KeyCode::Tab) {
                (lab.fifth, lab.rebuild) = (Fifth::Meadow { damp: false, wooded: false }, true);
            }
        }
        Rig::Meadow(meadow) => {
            if let Some((damp, wooded)) = meadow::keys(&keys, meadow) {
                (lab.fifth, lab.rebuild) = (Fifth::Meadow { damp, wooded }, true);
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.fifth, lab.rebuild) = (Fifth::Bay(Made::Steel), true);
            }
        }
        Rig::Scene(_) => scene_keys(&keys, &mut lab),
        Rig::Worn(yard) => {
            if keys.just_pressed(KeyCode::KeyT) {
                yard.skip_year();
            }
            if keys.just_pressed(KeyCode::KeyQ) {
                lab.serviced = true;
                lab.rebuild = true;
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Crane, true);
            }
        }
        Rig::Crane(lifter) => {
            if let Some(hung) = crane::keys(&keys, lifter) {
                (lab.hung, lab.rebuild) = (hung, true);
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Truck, true);
            }
        }
        Rig::Truck(truck) => {
            if forklift::keys(&keys, truck) {
                lab.freight = (lab.freight + 1) % forklift::FREIGHTS.len();
                lab.rebuild = true;
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Reach, true);
            }
        }
        Rig::Reach(machine) => {
            if telehandler::keys(&keys, machine) {
                lab.site = (lab.site + 1) % telehandler::SITES.len();
                lab.rebuild = true;
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Barrel, true);
            }
        }
        Rig::Barrel(barrel) => {
            barrel::keys(&keys, barrel);
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Shutter, true);
            }
        }
        Rig::Shutter(_) | Rig::Hose(_) | Rig::Pole(_) => seventh_keys(&keys, time.delta_secs_f64(), &mut lab),
    }
}

/// The keys of bench 7's roller door, air hose and power pole, `dt` seconds after the last picture.
fn seventh_keys(keys: &ButtonInput<KeyCode>, dt: f64, lab: &mut Lab) {
    match &mut lab.rig {
        Rig::Shutter(door) => {
            let did = shutter::keys(keys, door);
            if did.is_some() {
                lab.note = did;
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Hose, true);
            }
        }
        Rig::Hose(hose) => {
            if let Some(slung) = whip::keys(keys, hose) {
                (lab.slung, lab.rebuild) = (slung, true);
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Pole, true);
            }
        }
        Rig::Pole(crash) => {
            if let Some(set) = pole::keys(keys, dt, crash) {
                (lab.pole, lab.rebuild) = (set, true);
            }
            if keys.just_pressed(KeyCode::Tab) {
                (lab.seventh, lab.rebuild) = (Seventh::Worn, true);
            }
        }
        _ => {}
    }
}

/// Bench 2's keys: the speed a step slower or faster, the car driven in again at it, its other station; there the engine's
/// key, foam, time run faster, and how hard it was driven before.
fn crash_keys(keys: &ButtonInput<KeyCode>, lab: &mut Lab) {
    let (slowest, fastest, step) = SPEEDS;
    if keys.just_pressed(KeyCode::BracketLeft) && lab.speed > slowest {
        lab.speed -= step;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::BracketRight) && lab.speed < fastest {
        lab.speed += step;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::Tab) {
        // The crash, the sled, what comes after a crash, and round.
        (lab.wreck, lab.sled) = match (lab.wreck, lab.sled) {
            (_, true) => (true, false),
            (true, _) => (false, false),
            _ => (false, true),
        };
        lab.rebuild = true;
    }
    if lab.sled {
        let (belt, bag) = lab.has;
        if keys.just_pressed(KeyCode::KeyB) {
            (lab.has, lab.rebuild) = ((!belt, bag), true);
        }
        if keys.just_pressed(KeyCode::KeyG) {
            (lab.has, lab.rebuild) = ((belt, !bag), true);
        }
        if keys.just_pressed(KeyCode::KeyC) {
            (lab.wheel, lab.rebuild) = (lab.wheel.next(), true);
        }
    }
    if matches!(lab.rig, Rig::Crash(_)) && keys.just_pressed(KeyCode::KeyP) {
        (lab.against, lab.rebuild) = (lab.against.next(), true);
    }
    let Rig::Wreck(wreck) = &mut lab.rig else { return };
    if keys.just_pressed(KeyCode::KeyQ) {
        wreck.turn_key();
    }
    if keys.just_pressed(KeyCode::KeyF) {
        wreck.foamed = !wreck.foamed;
    }
    if keys.just_pressed(KeyCode::KeyO) {
        wreck.loose = !wreck.loose;
    }
    if keys.just_pressed(KeyCode::KeyT) {
        lab.hurry = !lab.hurry;
    }
    if keys.just_pressed(KeyCode::KeyL) {
        lab.driven = (lab.driven + 1) % DRIVEN.len();
        lab.rebuild = true;
    }
}

/// Bench 4's keys: the next stand, the quick service, the brake in water, its next pads, a night out in the rain.
fn workshop_keys(keys: &ButtonInput<KeyCode>, bay: &mut Workshop) {
    if keys.just_pressed(KeyCode::Tab) {
        bay.stand = bay.stand.next();
        bay.run = 0.0;
    }
    if keys.just_pressed(KeyCode::KeyQ) {
        bay.service();
    }
    if bay.stand == Stand::Drums && keys.just_pressed(KeyCode::KeyB) {
        bay.dunk();
    }
    if bay.stand == Stand::Loom {
        if keys.just_pressed(KeyCode::KeyB) {
            bay.jam();
        }
        if keys.just_pressed(KeyCode::KeyP) {
            bay.next_fuse();
        }
    }
    if bay.stand == Stand::Brakes {
        if keys.just_pressed(KeyCode::KeyB) {
            bay.dunk();
        }
        if keys.just_pressed(KeyCode::KeyP) {
            bay.next_pads();
        }
        if keys.just_pressed(KeyCode::KeyN) {
            bay.night_out();
        }
    }
}

/// Bench 5's keys: light the pool, fight it with powder (held), CO₂ or foam, or stop.
fn fire_keys(keys: &ButtonInput<KeyCode>, bay: &mut FireBay) {
    if keys.just_pressed(KeyCode::KeyL) {
        bay.light();
    }
    if keys.just_pressed(KeyCode::KeyH) {
        bay.hold();
    }
    if keys.just_pressed(KeyCode::KeyJ) {
        bay.dust();
    }
    for (key, fighting) in [(KeyCode::KeyC, Fighting::Carbon), (KeyCode::KeyF, Fighting::Foam)] {
        if keys.just_pressed(key) {
            bay.fighting = if bay.fighting == fighting { Fighting::None } else { fighting };
        }
    }
    if keys.pressed(KeyCode::KeyP) {
        bay.fighting = Fighting::Powder;
    } else if bay.fighting == Fighting::Powder {
        bay.fighting = Fighting::None;
    }
}

/// The fire yard's keys: light the leak, the wind, the leak stopped or not, foam on or off.
fn yard_keys(keys: &ButtonInput<KeyCode>, yard: &mut FireYard) {
    if keys.just_pressed(KeyCode::KeyL) {
        yard.light();
    }
    if keys.just_pressed(KeyCode::KeyQ) {
        yard.leaking = !yard.leaking;
    }
    if keys.just_pressed(KeyCode::KeyF) {
        yard.foamed = !yard.foamed;
    }
    if keys.just_pressed(KeyCode::KeyW) {
        yard.play();
    }
    if keys.just_pressed(KeyCode::KeyP) {
        yard.change_fuel();
    }
    if keys.just_pressed(KeyCode::KeyC) {
        yard.chafed = !yard.chafed;
    }
    for (key, stronger) in [(KeyCode::BracketLeft, false), (KeyCode::BracketRight, true)] {
        if keys.just_pressed(key) {
            yard.blow(stronger);
        }
    }
}

/// Bench 6's keys: the next scene, the scale halved or doubled, a calendar skip, the determinism check.
fn scene_keys(keys: &ButtonInput<KeyCode>, lab: &mut Lab) {
    if keys.just_pressed(KeyCode::Tab) {
        lab.kind = next(lab.kind);
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::BracketLeft) && lab.scale > 1 {
        lab.scale /= 2;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::BracketRight) && lab.scale < LARGEST {
        lab.scale *= 2;
        lab.rebuild = true;
    }
    for (key, span) in [(KeyCode::KeyT, YEAR * 30.0 / 365.0), (KeyCode::KeyY, YEAR)] {
        if keys.just_pressed(key)
            && let Rig::Scene(scene) = &mut lab.rig
        {
            let took = scene.skip(Seconds::new(span));
            lab.skipped = Some((took, span / 86_400.0));
        }
    }
    if keys.just_pressed(KeyCode::KeyH) {
        let (kind, scale) = (lab.kind, lab.scale);
        lab.checked = Some((kind, scale, bench::determinism(kind, scale, CHECKED)));
    }
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut lab: ResMut<Lab>, mut cast: Cast<Thing>) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    lab.rig = match lab.bench {
        1 => Rig::Machine(Box::new(TestingMachine::new(lab.station))),
        2 if lab.sled => Sled::behind(lab.speed, lab.has, lab.wheel)
            .map_or_else(|| Rig::Scene(Box::default()), |s| Rig::Sled(Box::new(s))),
        2 if lab.wreck => {
            let driven = DRIVEN.get(lab.driven).copied().unwrap_or(0.0);
            Wreck::new(lab.speed, driven).map_or_else(|| Rig::Scene(Box::default()), |w| Rig::Wreck(Box::new(w)))
        }
        2 => Rig::Crash(Box::new(CrashRig::into(lab.speed, lab.against))),
        3 => FatigueRig::new().map_or_else(|| Rig::Scene(Box::default()), |rig| Rig::Fatigue(Box::new(rig))),
        // New parts for the stand that is watched, and the first stand for one who comes from another bench.
        4 => {
            let stand = if let Rig::Workshop(bay) = &lab.rig { bay.stand } else { Stand::Brakes };
            Rig::Workshop(Box::new(Workshop::new(stand)))
        }
        5 => match lab.fifth {
            Fifth::Bay(made) => Rig::Fire(Box::new(FireBay::new(made))),
            Fifth::Yard => Rig::Yard(Box::new(FireYard::new())),
            Fifth::Meadow { damp, wooded } => Rig::Meadow(Box::new(Meadow::new(damp, wooded))),
        },
        7 => match lab.seventh {
            Seventh::Worn => worn(lab.serviced),
            Seventh::Crane => {
                Lifter::new(lab.hung).map_or_else(|| Rig::Scene(Box::default()), |crane| Rig::Crane(Box::new(crane)))
            }
            Seventh::Truck => {
                let freight = forklift::FREIGHTS.get(lab.freight).map(|f| f.1).unwrap_or_default();
                Forklift::new(freight).map_or_else(|| Rig::Scene(Box::default()), |t| Rig::Truck(Box::new(t)))
            }
            Seventh::Reach => {
                let site = telehandler::SITES.get(lab.site).map(|f| f.1).unwrap_or_default();
                Telehandler::new(site).map_or_else(|| Rig::Scene(Box::default()), |t| Rig::Reach(Box::new(t)))
            }
            // Nine tenths full.
            Seventh::Barrel => {
                Barrel::new(27.0).map_or_else(|| Rig::Scene(Box::default()), |t| Rig::Barrel(Box::new(t)))
            }
            Seventh::Shutter => {
                Shutter::new().map_or_else(|| Rig::Scene(Box::default()), |t| Rig::Shutter(Box::new(t)))
            }
            Seventh::Hose => {
                Whip::new(lab.slung).map_or_else(|| Rig::Scene(Box::default()), |t| Rig::Hose(Box::new(t)))
            }
            Seventh::Pole => {
                PoleCrash::new(lab.pole).map_or_else(|| Rig::Scene(Box::default()), |t| Rig::Pole(Box::new(t)))
            }
        },
        _ => Rig::Scene(Box::new(scene(lab.kind, lab.scale))),
    };
    lab.frames.clear();
    lab.note = None;
    lab.skipped = None;
    lab.serviced = false;
    lab.rebuild = false;
    lab.drawn = false;
}

/// Whether a bench was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat's four steps, in full, and their times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let hurry = lab.hurry;
    let frame = match &mut lab.rig {
        Rig::Scene(scene) => scene.frame(),
        Rig::Wreck(wreck) => {
            let started = Instant::now();
            for _ in 0..if hurry { HURRY } else { 1 } {
                wreck.frame();
            }
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Machine(machine) => {
            let started = Instant::now();
            machine.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Sled(sled) => {
            let started = Instant::now();
            sled.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Crash(rig) => {
            let started = Instant::now();
            rig.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Fatigue(rig) => {
            let started = Instant::now();
            rig.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Workshop(bay) => {
            let started = Instant::now();
            bay.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Yard(yard) => {
            let started = Instant::now();
            yard.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Meadow(meadow) => {
            let started = Instant::now();
            meadow.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Fire(bay) => {
            let started = Instant::now();
            bay.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Worn(yard) => {
            let started = Instant::now();
            yard.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Crane(crane) => {
            let started = Instant::now();
            crane.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Truck(truck) => {
            let started = Instant::now();
            truck.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Reach(machine) => {
            let started = Instant::now();
            machine.frame();
            DamageSplit { damage: 0.0, physics: started.elapsed().as_secs_f64() * 1e3, networks: 0.0 }
        }
        Rig::Barrel(barrel) => {
            let started = Instant::now();
            barrel.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Pole(crash) => {
            let started = Instant::now();
            crash.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Hose(hose) => {
            let started = Instant::now();
            hose.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
        Rig::Shutter(door) => {
            let started = Instant::now();
            door.frame();
            DamageSplit { damage: started.elapsed().as_secs_f64() * 1e3, physics: 0.0, networks: 0.0 }
        }
    };
    lab.frames.push(frame);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}
