//! A soft lane's own ground under a walker's boots (`person.md` §5.1's P1, `person-body-balance.md` §2.4): mud, or snow over a firm yard, as `kn-terrain` holds it. Each boot stands on a level of its own, which gives way under the load on
//! it as Bekker's law has it, holds the boot by the soil's own strength, and stays pressed: the print goes into the terrain as the boot leaves it, and one that comes down there again finds it.

use kn_couple_person::Person;
use kn_couple_person::ground::{footprint, sinkage_in};
use kn_math::{DQuat, DVec3, det};
use kn_person::balance::lipm::G;
use kn_person::balance::sole::{BootSole, SolePoint};
use kn_person::body::skeleton::Side;
use kn_person::body::{Joint, Segment};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_terrain::soil::{Bekker, SoilKind, wet_strength};
use kn_terrain::world::{CellPos, MacroMap, Strata, UNIT};
use kn_terrain::{Commit, Terrain, Weather, rut_edits};
use kn_terrain_contact::ContactOwner;
use kn_units::Meters;

use super::SiteError;
use super::lane::{Lane, LaneKind};

/// How deep the snow lies on its yard, m, and the mud over what is firm under it.
pub const SNOW: f64 = 0.08;
const MUD: f64 = 0.4;
/// The mud's saturation, PER-04 (c)'s: 40 % moisture.
pub const WET: f64 = 0.88;
/// A boot's level: how long, thick and wide, m, far wider than the sole, and how far the boot may be from its middle before it is laid anew.
const LEVEL: DVec3 = DVec3::new(0.8, 0.2, 0.6);
const STRAYS: f64 = 0.15;
/// The fastest it gives way, m/s: faster than a boot comes down, as what it goes through does not hold it.
const GIVES: f64 = 3.0;
/// The least load that counts as standing on it, N, and the one it gives way under at once: a heel comes down on a third of its sole, so 200 N there press as 600 N on the whole do (estimates).
const LEAST: f64 = 1.0;
const HEEL: f64 = 200.0;
/// The time over which the load that presses it is taken, s: a contact's own blows, a step or two long, the soil has no time to flow under (an estimate).
const FELT: f64 = 0.05;
/// How far a boot is lifted off the bottom of its print when it has left it, m.
const LEAVES: f64 = 0.02;
/// The prints kept to be drawn.
const KEPT: usize = 80;

/// A print: where its middle is on the ground before it was made, the way it points, and how deep it is, m.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Print {
    /// Its middle, world.
    pub at: DVec3,
    /// From its heel to its toe.
    pub way: DVec3,
    /// How deep.
    pub deep: f64,
}

/// A boot on its level.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Boot {
    foot: BodyId,
    level: BodyId,
    /// Its level's middle on the ground plane and its height, m.
    at: DVec3,
    /// The load on it, low-passed over [`FELT`], and the most of that since it came down, N; none while it is off the ground.
    load: f64,
    most: f64,
    /// Whether it has been lifted clear of the ground since it last stood.
    clear: bool,
}

/// A soft lane's ground, and the walker's boots on it.
#[derive(Clone, Debug)]
pub struct Mire {
    kind: LaneKind,
    /// The height of the ground before anyone trod on it.
    floor: f64,
    terrain: Terrain,
    boots: [Boot; 2],
    sole: BootSole,
    law: Bekker,
    /// How far a boot sinks under the whole weight, m.
    sinks: f64,
    prints: Vec<Print>,
}

/// The soil of a soft lane.
fn soil(kind: LaneKind) -> Option<(SoilKind, f64)> {
    match kind {
        LaneKind::Mud => Some((SoilKind::Clay, MUD)),
        LaneKind::Snow => Some((SoilKind::Snow, SNOW)),
        _ => None,
    }
}

/// The ground of `kind` at `floor`. It keeps the prints and how deep they are; how deep is the lane's own soil's law to say, wet as it is.
fn ground(kind: LaneKind, floor: f64) -> MacroMap {
    let units = |deep: f64| crate::weather::scenario::whole(deep / UNIT.value());
    let deep = |d: f64| i64::try_from(units(d)).unwrap_or(0);
    let mm = i32::try_from(crate::weather::scenario::whole(floor.abs() * 1e3)).unwrap_or(0);
    let mm = if floor < 0.0 { -mm } else { mm };
    let layers = match kind {
        LaneKind::Snow => vec![(SoilKind::Snow, deep(SNOW)), (SoilKind::Gravel, deep(1.0))],
        _ => vec![(SoilKind::Clay, deep(MUD)), (SoilKind::Gravel, deep(1.0))],
    };
    MacroMap::flat(mm, Strata::new(&layers))
}

impl Mire {
    /// The ground of `lane` under `person`'s boots; none on a hard lane. Whatever stands in for it under the rest of the body lets the boots through.
    ///
    /// # Errors
    ///
    /// A body the world refuses, or a person without feet.
    pub fn new(world: &mut World, person: &Person, lane: &Lane) -> Result<Option<Self>, SiteError> {
        let Some((kind, _)) = soil(lane.kind) else { return Ok(None) };
        let Some(law) = lane.kind.soil() else { return Ok(None) };
        let sole = BootSole::of(person.layout());
        let weight = person.layout().build.mass().value() * G;
        // What holds a boot from slipping is the soil's strength under it, no more than the sole's own grip.
        let wet = if lane.kind == LaneKind::Mud { WET } else { 0.0 };
        let (cohesion, friction) = wet_strength(kind, wet);
        let shear = cohesion.value() * sole.length * sole.width / weight + det::tan(friction.value());
        let grip = kn_couple_person::BOOT.friction;
        let pair = det::min(shear, grip);
        let stuff = Material { friction: pair * pair / grip, ..super::lane::FLOOR };
        let strip = lane.strip().position;
        let strip = world.bodies().find(|b| world.pose(*b).is_some_and(|p| p.position == strip));
        let mut boots = Vec::with_capacity(2);
        for side in [Segment::FootLeft, Segment::FootRight] {
            let foot = person.body(side).ok_or(SiteError)?;
            let at = world.pose(foot).ok_or(SiteError)?.position.with_y(lane.floor);
            let under = Pose::at(at - DVec3::Y * (0.5 * LEVEL.y));
            let level = world.add_body(&BodyDesc::fixed(Shape::cuboid(LEVEL), stuff, under)).map_err(|_| SiteError)?;
            for other in Segment::ALL.iter().filter_map(|s| person.body(*s)).filter(|b| *b != foot) {
                world.ignore_contacts(level, other);
            }
            if let Some(strip) = strip {
                world.ignore_contacts(strip, foot);
            }
            boots.push(Boot { foot, level, at, load: 0.0, most: 0.0, clear: true });
        }
        let boots = <[Boot; 2]>::try_from(boots).map_err(|_| SiteError)?;
        let sinks = det::min(sinkage_in(&sole, &law, weight).value(), soil(lane.kind).map_or(0.0, |s| s.1));
        let terrain = Terrain::new(ground(lane.kind, lane.floor));
        let (kind, floor) = (lane.kind, lane.floor);
        Ok(Some(Self { kind, floor, terrain, boots, sole, law, sinks, prints: Vec::new() }))
    }

    /// Takes over the ground that someone before them trod, whose levels go.
    pub fn follow(&mut self, world: &mut World, before: Self) {
        for b in &before.boots {
            world.remove_body(b.level);
        }
        (self.terrain, self.prints) = (before.terrain, before.prints);
    }

    /// How far a boot sinks under the whole weight, m.
    #[must_use]
    pub const fn sinks(&self) -> f64 {
        self.sinks
    }

    /// The prints left so far, the oldest let go.
    #[must_use]
    pub fn prints(&self) -> &[Print] {
        &self.prints
    }

    /// The ground's height at `(x, z)`, m.
    #[must_use]
    pub fn height(&self, x: f64, z: f64) -> f64 {
        let units = self.terrain.world().solid_units(CellPos::under(Meters::new(x), Meters::new(z)));
        f64::from(i32::try_from(units).unwrap_or(0)) * UNIT.value()
    }

    /// The height at which it bears a boot under the whole weight at `(x, z)`, m: no higher than it lies.
    #[must_use]
    pub fn bears(&self, x: f64, z: f64) -> f64 {
        det::min(self.height(x, z), self.floor - self.sinks)
    }

    /// Before the world's step: each boot's level gives way under what stood on it a step ago, or follows the boot through the air; a print left is pressed into the ground.
    pub fn prepare(&mut self, world: &mut World, person: &Person) {
        let lift = person.layout().joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        let dt = world.settings().step.value();
        let deepest = soil(self.kind).map_or(0.0, |s| s.1);
        let mut left = Vec::new();
        let mut touches = Vec::new();
        let ankles = [Joint::AnkleLeft, Joint::AnkleRight].map(|j| person.anchor(world, j));
        for ((i, ankle), side) in ankles.into_iter().enumerate().zip([Side::Left, Side::Right]) {
            let Some(b) = self.boots.get(i).copied() else { continue };
            let (Some(pose), Some(ankle)) = (world.pose(b.foot), ankle) else { continue };
            world.touches(b.foot, &mut touches);
            let load: f64 = touches.iter().filter(|t| t.other == b.level).map(|t| t.force.dot(t.normal)).sum();
            let place = pose.position.with_y(0.0);
            // The sole's lowest point, the toe as it swings off.
            let points = [SolePoint::Heel, SolePoint::BallMedial, SolePoint::BallLateral, SolePoint::Toe];
            let low = points.map(|p| (pose.rotation * (self.sole.point(p, side) - DVec3::Y * lift)).y);
            let low = ankle.y + low.into_iter().fold(f64::INFINITY, det::min);
            let strayed = (place - b.at.with_y(0.0)).length() > STRAYS;
            let off = low > b.at.y + LEAVES;
            let mut next = b;
            if load > LEAST && !strayed {
                // Bekker's depth under this load, unless it is pressed as deep already.
                next.clear = false;
                next.load = b.load + (load - b.load) * (1.0 - det::exp(-dt / FELT));
                next.most = det::max(b.most, next.load);
                let deep = det::min(sinkage_in(&self.sole, &self.law, det::max(next.load, HEEL)).value(), deepest);
                next.at.y = det::clamp(self.floor - deep, b.at.y - GIVES * dt, b.at.y);
            } else if strayed || off {
                if b.most > HEEL {
                    left.push((
                        i,
                        Print { at: place.with_y(self.floor), way: ahead(pose.rotation), deep: self.floor - b.at.y },
                        b.most,
                    ));
                }
                // On its way up out of its print it brushes the soil beside it away; once clear of it, it comes down on what lies there.
                let (lies, low) = (self.height(place.x, place.z), low - LEAVES);
                let clear = b.clear || low > lies;
                let at = place.with_y(if clear { lies } else { det::min(lies, low) });
                next = Boot { at, load: 0.0, most: 0.0, clear, ..b };
                // Followed only so far as it needs to be: what is moved has to be found anew by the solver.
                if !strayed && (next.at.y - b.at.y).abs() < 1e-3 {
                    next.at = b.at;
                }
            }
            if next.at != b.at {
                let to = Pose::at(next.at - DVec3::Y * (0.5 * LEVEL.y));
                let _ = world.teleport(b.level, to, DVec3::ZERO, DVec3::ZERO);
            }
            if let Some(slot) = self.boots.get_mut(i) {
                *slot = next;
            }
        }
        if left.is_empty() {
            return;
        }
        let mut commits = Vec::new();
        for (i, print, load) in left.into_iter().filter(|(_, p, _)| p.deep > 1e-3) {
            let owner = u16::try_from(i).unwrap_or(0);
            let sunk = Meters::new(print.deep);
            let patch = footprint(ContactOwner(1), owner, &self.sole, (print.at, print.way), load, sunk);
            let body = u32::from(owner) + 1;
            commits.extend(rut_edits(&patch).into_iter().zip(0_u32..).map(|(edit, sub)| Commit { body, sub, edit }));
            self.prints.push(print);
        }
        let _ = self.terrain.step(commits, &Weather::default(), world.settings().step);
        let old = self.prints.len().saturating_sub(KEPT);
        self.prints.drain(..old);
    }
}

/// The way a foot turned by `rotation` points, on the ground plane.
fn ahead(rotation: DQuat) -> DVec3 {
    (rotation * DVec3::X).with_y(0.0).normalize_or(DVec3::X)
}

type Saved = (LaneKind, f64, Vec<u8>, [Boot; 2], BootSole, Bekker, f64, Vec<Print>);

impl serde::Serialize for Mire {
    fn serialize<S: serde::Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let terrain = self.terrain.save().map_err(|e| serde::ser::Error::custom(format!("{e:?}")))?;
        let (boots, prints) = (&self.boots, &self.prints);
        (self.kind, self.floor, terrain, boots, &self.sole, &self.law, self.sinks, prints).serialize(to)
    }
}

impl<'de> serde::Deserialize<'de> for Mire {
    fn deserialize<D: serde::Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        let (kind, floor, bytes, boots, sole, law, sinks, prints) = Saved::deserialize(from)?;
        let terrain =
            Terrain::restore(ground(kind, floor), &bytes).map_err(|e| serde::de::Error::custom(format!("{e:?}")))?;
        Ok(Self { kind, floor, terrain, boots, sole, law, sinks, prints })
    }
}

#[cfg(test)]
mod tests {
    use crate::person::{Lane, LaneKind, Walker};
    use kn_physics::{Settings, World};

    /// A lap over mud and one over snow, on their feet: every boot goes as deep as Bekker's law has it for the load on it, snow's 8 cm down to its yard, and the terrain keeps the prints.
    #[test]
    fn they_walk_a_lap_over_mud_and_snow_and_leave_their_prints() {
        for kind in [LaneKind::Snow, LaneKind::Mud] {
            let lane = Lane { kind, start: 0.0, z: 0.0, floor: 0.0 };
            let mut world = World::new(Settings::default());
            lane.build(&mut world).unwrap();
            let mut w = Walker::new(&mut world, lane, 2, 0).unwrap();
            for _ in 0..240 * 24 {
                w.control(&mut world);
                world.step();
                w.advance(&mut world).unwrap();
                if w.laps + w.falls > 0 {
                    break;
                }
            }
            let mire = w.mire().unwrap();
            let deep: Vec<_> = mire.prints().iter().map(|p| p.deep).collect();
            let mean = deep.iter().sum::<f64>() / f64::from(u32::try_from(deep.len()).unwrap());
            println!(
                "{kind:?}: {} laps, {} falls, {} prints, {mean:.3} m deep on the mean of {:.3}, {deep:.3?}",
                w.laps,
                w.falls,
                deep.len(),
                mire.sinks()
            );
            assert!(w.laps == 1 && w.falls == 0 && deep.len() > 12, "{kind:?}");
            let last = mire.prints().last().unwrap();
            assert!(mire.height(last.at.x, last.at.z) < -0.5 * last.deep, "{last:?}");
        }
    }
}
