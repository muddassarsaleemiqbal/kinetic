//! What is drawn, a town's marks (`town`), a train's bodies (`train`), two cars' (`cars`), a town's cars (`living`) or a site's machines
//! and ground (`site`), each repainted when what it shows changes ([`Cast`]); and the camera over the one or with the other's visitor.

mod cars;
mod living;
mod site;
mod town;
mod train;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, Shape};
use kn_shell::camera::Flyer;
use kn_shell::{Cast, Paint, Placed};
use kn_stress::lod::GridTown;
use kn_stress::lod::monster::PartKind;

pub(crate) use site::ground;
pub(crate) use town::arcs;

use crate::benches::Shown;
use crate::sim::{Lab, SCALE};

/// The visitor's eye over the ground, m.
const EYE: f64 = 3.0;

/// What the marks' colours say.
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Tint {
    /// What is whole and what reduced, by its tier.
    #[default]
    Tier,
    /// How it stands: which streets are live, how loaded each body's welds are, which machines work.
    State,
    /// How often it is stepped.
    Cadence,
}

impl Tint {
    /// Its name on the panel, for a site.
    pub(crate) const fn on_site(self) -> &'static str {
        match self {
            Self::Tier => "the tier its manager holds each machine at (LOD0 green, LOD1 cyan, LOD2 amber, LOD3 blue)",
            Self::State => "what each machine does (works white, parked and locked grey, under the gauge red)",
            Self::Cadence => "rate (all at 240 Hz, green)",
        }
    }

    /// Its name on the panel, for a train or a town.
    pub(crate) const fn name(self, train: bool) -> &'static str {
        match (self, train) {
            (Self::Tier, false) => "what is reduced (whole green, reduced blue)",
            (Self::State, false) => "what is live (live white, dead red)",
            (Self::Cadence, false) => "vehicles by rate (240 Hz green, 60 Hz cyan, 10 Hz amber)",
            (Self::Tier, true) => "tier (LOD0 green, LOD1 cyan, LOD2 amber, LOD3 blue)",
            (Self::State, true) => {
                "worst weld (0 white, 0.1 green, 0.25 amber, 0.5 of its strength red, unchecked grey)"
            }
            (Self::Cadence, true) => "rate (240 Hz green, 60 Hz cyan, 30 Hz amber, on its road grey)",
        }
    }
}

/// The design's tiers' colours (`lod.md` §7.2), and the supply's.
const GREEN: Paint = dull([77, 217, 89]);
const CYAN: Paint = dull([64, 217, 230]);
const AMBER: Paint = dull([242, 166, 38]);
const BLUE: Paint = dull([64, 115, 242]);
const WHITE: Paint = dull([230, 235, 217]);
const RED: Paint = dull([217, 38, 31]);
const GREY: Paint = dull([97, 102, 107]);
const LOAM: Paint = dull([41, 48, 41]);

const fn dull(rgb: [u8; 3]) -> Paint {
    Paint { rgb, metal: false }
}

/// A mark of the bench, by what it shows and its place in its scene's own lists.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Mark {
    Street(usize),
    Breaker(usize),
    Post(usize),
    /// A body of a train ([`kn_stress::lod::monster::TrainPart::key`]).
    Part((usize, PartKind, usize, usize)),
    /// A body of a site ([`kn_stress::lod::YardPart::key`]).
    Body((u32, Option<BodyId>)),
    /// A part of a site's crawlers' tracks, by its place in their list.
    Track(usize),
    /// A piece of a crane's rope, by the rope and its own place along it.
    Rope(usize, usize),
    /// A stake along the train's road, by where it stands.
    Stake(u64),
    /// A body of the first or second of bench 1's cars, or the box a statistical one is.
    Car(usize, Option<BodyId>),
    Player,
    Ground,
}

/// The light.
pub(crate) fn spawn(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.07, 0.08, 0.1)));
    commands.insert_resource(GlobalAmbientLight { brightness: 3_000.0, ..default() });
    let sun = DVec3::new(0.4, 1.0, 0.3);
    commands.spawn((
        DirectionalLight { illuminance: 48_000.0, shadow_maps_enabled: false, ..default() },
        Placed::from(Transform::from_translation(sun.as_vec3()).looking_at(Vec3::ZERO, Vec3::Y)),
    ));
}

/// `V`: the next tint.
pub(crate) fn tint(keys: Res<ButtonInput<KeyCode>>, mut tint: ResMut<Tint>) {
    if keys.just_pressed(KeyCode::KeyV) {
        *tint = match *tint {
            Tint::Tier => Tint::State,
            Tint::State => Tint::Cadence,
            Tint::Cadence => Tint::Tier,
        };
    }
}

/// A mark drawn: where, and its shape and paint.
type Drawn = (Mark, Placed, (Shape, Paint));

/// A cube a lab unit wide, stretched to what it stands for.
const CUBE: Shape = Shape::Box { half_extents: DVec3::splat(0.5) };

/// The ground's half width, lab units: the train's road is 64 km round and laid out straight.
const LAND: f32 = 80_000.0;

/// Lays the ground under the bench just built and puts the camera where it is seen from: over the town's south edge, or
/// with the train's visitor, looking at its cab.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut camera: Query<&mut Flyer>, mut cast: Cast<Mark>) {
    // A town's marks stand half a lab unit over it, and a train's wheels a centimetre.
    let (low, eye, target) = match (lab.train(), lab.cars(), lab.site()) {
        (Some(train), ..) => (0.01, train.watcher() + DVec3::Y * EYE, train.cab()),
        (_, Some(_), _) => (0.01, DVec3::new(-6.0, 4.0, 11.0), DVec3::Y * 0.5),
        // A site has ground of its own; what lies under and about it is out of sight.
        (.., Some(_)) => (site::UNDER, site::EYE, site::MIDDLE),
        _ => {
            let half = lab.town().map_or(2_000.0, GridTown::half) * SCALE;
            (0.5, DVec3::new(0.0, 0.6 * half, 0.9 * half), DVec3::ZERO)
        }
    };
    let land = Plane3d::default().mesh().size(2.0 * LAND, 2.0 * LAND).build();
    cast.lay(Mark::Ground, Placed::at(DVec3::NEG_Y * low), land, |w| w.paint(LOAM));
    for mut flyer in &mut camera {
        flyer.aim(eye, target);
    }
    lab.drawn = true;
}

/// Carries the camera with the train's visitor or the site's foreman, while it goes with them.
pub(crate) fn follow(mut lab: ResMut<Lab>, mut last: Local<Option<(u32, DVec3)>>, mut camera: Query<&mut Flyer>) {
    // On a site the camera is first brought to him, looking at what his gauge is on or down the haul road.
    if core::mem::take(&mut lab.joins)
        && let Some(yard) = lab.site()
    {
        let at = yard.gauged().unwrap_or(site::MIDDLE);
        for mut flyer in &mut camera {
            flyer.aim(yard.foreman() + DVec3::Y * 0.7, at + DVec3::Y * 2.0);
        }
    }
    let now = lab.walker().map(|at| (lab.build, at));
    if let (Some((build, at)), Some((was, from))) = (now, *last)
        && build == was
        && lab.rides
    {
        for mut flyer in &mut camera {
            flyer.carry(at - from);
        }
    }
    *last = now;
}

/// Whether what the marks say changed between two beats: another bench, tint or player, also while the lab is held.
pub(crate) fn stale(lab: Res<Lab>, tint: Res<Tint>, mut last: Local<Option<(u32, Tint, bool)>>) -> bool {
    let now = Some((lab.build, *tint, lab.rides));
    core::mem::replace(&mut *last, now) != now
}

/// Draws the bench's marks as they are now.
pub(crate) fn show(lab: Res<Lab>, tint: Res<Tint>, mut cast: Cast<Mark>) {
    let marks = match &lab.shown {
        Some(Shown::Town(town)) => town::marks(town, *tint, lab.rides),
        Some(Shown::Train(train)) => train::marks(train, *tint, lab.rides),
        Some(Shown::Site(yard)) => site::marks(yard, *tint, lab.rides),
        Some(Shown::Living(town)) => living::marks(town, *tint, lab.rides),
        Some(Shown::Everything(all)) => living::all(all, *tint),
        Some(Shown::Cars(two)) => cars::marks(two, *tint, lab.rides),
        None => Vec::new(),
    };
    cast.show(marks.iter().copied(), |(shape, paint), wardrobe| Some(wardrobe.plain(shape, paint)));
    for (mark, _, (_, paint)) in marks {
        cast.paint(mark, paint);
    }
}
