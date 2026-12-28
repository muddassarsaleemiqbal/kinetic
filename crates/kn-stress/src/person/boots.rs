//! A soft lane's own ground under a walker's boots (`person.md` §5.1's P1, `person-body-balance.md` §2.4): mud, or snow over a firm yard, as `kn-terrain` holds it. A boot goes through what is soft against the
//! soil's own push at the depth it has reached, as Bekker's law has it, and stands where that law bears a step's greatest load, held by the soil's strength. As it leaves, its print goes into the terrain, and a
//! boot that comes down there again goes through nothing.

use kn_couple_person::Person;
use kn_couple_person::ground::{footprint, sinkage_in};
use kn_math::{DQuat, DVec3, det};
use kn_person::balance::lipm::G;
use kn_person::balance::sole::{BootSole, SolePoint};
use kn_person::body::skeleton::Side;
use kn_person::body::{Joint, Segment};
use kn_physics::{BodyDesc, BodyId, Material, Pose, World};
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
/// The greatest load a step puts on a boot, over the walker's weight: the peaks of a walk's push from the ground (about 1.1 to 1.2 at 1 to 1.3 m/s; Winter 2009, §5).
const PEAK: f64 = 1.2;
/// The least load that counts as standing, N (an estimate).
const LEAST: f64 = 1.0;
/// The time over which the load that presses a print is taken, s: the soil has no time to flow under a contact's own blows, a step or two of the world long (an estimate).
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

/// A boot.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Boot {
    foot: BodyId,
    /// The load on it, low-passed over [`FELT`], and the most of that since it came down, N; none while it is off the ground.
    load: f64,
    most: f64,
}

/// A soft lane's ground, and the walker's boots on it.
#[derive(Clone, Debug)]
pub struct Mire {
    kind: LaneKind,
    /// The height of the ground before anyone trod on it.
    floor: f64,
    terrain: Terrain,
    boots: [Boot; 2],
    /// What the boots come to rest on.
    rest: BodyId,
    sole: BootSole,
    law: Bekker,
    /// How far a boot sinks under a step's greatest load, m.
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
        let sinks = det::min(sinkage_in(&sole, &law, PEAK * weight).value(), soil(lane.kind).map_or(0.0, |s| s.1));
        let under = cohesion.value() * sole.length * sole.width / weight + det::tan(friction.value());
        // And the walls of its print, which it has to push out before it: Rankine's passive push on the sole's end, and the soil's cohesion along its two sides.
        let passive = det::tan(core::f64::consts::FRAC_PI_4 + 0.5 * friction.value());
        let walls = cohesion.value() * sinks * (2.0 * passive * sole.width + 2.0 * sole.length);
        let shear = under + walls / weight;
        let grip = kn_couple_person::BOOT.friction;
        let pair = det::min(shear, grip);
        let stuff = Material { friction: pair * pair / grip, ..super::lane::FLOOR };
        let strip = lane.strip();
        let under = Pose { position: strip.position - DVec3::Y * sinks, ..strip };
        let rest = world.add_body(&BodyDesc::fixed(lane.shape(), stuff, under)).map_err(|_| SiteError)?;
        let strip = world.bodies().find(|b| *b != rest && world.pose(*b).is_some_and(|p| p.position == strip.position));
        let feet = [Segment::FootLeft, Segment::FootRight].map(|s| person.body(s));
        for other in Segment::ALL.iter().filter_map(|s| person.body(*s)).filter(|b| !feet.contains(&Some(*b))) {
            world.ignore_contacts(rest, other);
        }
        let [Some(left), Some(right)] = feet else { return Err(SiteError) };
        let boots = [left, right].map(|foot| Boot { foot, load: 0.0, most: 0.0 });
        for foot in [left, right] {
            if let Some(strip) = strip {
                world.ignore_contacts(strip, foot);
            }
        }
        let terrain = Terrain::new(ground(lane.kind, lane.floor));
        let (kind, floor) = (lane.kind, lane.floor);
        Ok(Some(Self { kind, floor, terrain, boots, rest, sole, law, sinks, prints: Vec::new() }))
    }

    /// Takes over the ground that someone before them trod.
    pub fn follow(&mut self, world: &mut World, before: Self) {
        world.remove_body(before.rest);
        (self.terrain, self.prints) = (before.terrain, before.prints);
    }

    /// What the boots come to rest on, inside the ground that is seen.
    #[must_use]
    pub const fn rest(&self) -> BodyId {
        self.rest
    }

    /// How far a boot sinks under a step's greatest load, m.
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

    /// The height at which it bears a boot at `(x, z)`, m: no higher than it lies.
    #[must_use]
    pub fn bears(&self, x: f64, z: f64) -> f64 {
        det::min(self.height(x, z), self.floor - self.sinks)
    }

    /// Before the world's step: what is soft pushes on a boot that goes through it; a print left is pressed into the ground.
    pub fn prepare(&mut self, world: &mut World, person: &Person) {
        let lift = person.layout().joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        let dt = world.settings().step.value();
        let width = Meters::new(det::min(self.sole.width, self.sole.length));
        let mut left = Vec::new();
        let mut touches = Vec::new();
        let ankles = [Joint::AnkleLeft, Joint::AnkleRight].map(|j| person.anchor(world, j));
        for ((i, ankle), side) in ankles.into_iter().enumerate().zip([Side::Left, Side::Right]) {
            let Some(b) = self.boots.get(i).copied() else { continue };
            let (Some(pose), Some(ankle), Some((v, _))) = (world.pose(b.foot), ankle, world.velocity(b.foot)) else {
                continue;
            };
            world.touches(b.foot, &mut touches);
            let load: f64 = touches.iter().filter(|t| t.other == self.rest).map(|t| t.force.dot(t.normal)).sum();
            let place = pose.position.with_y(0.0);
            // The sole's lowest point, the heel as it comes down and the toe as it swings off.
            let points = [SolePoint::Heel, SolePoint::BallMedial, SolePoint::BallLateral, SolePoint::Toe];
            let low = points.map(|p| (pose.rotation * (self.sole.point(p, side) - DVec3::Y * lift)).y);
            let low = ankle.y + low.into_iter().fold(f64::INFINITY, det::min);
            let mut next = b;
            let lies = self.height(place.x, place.z);
            if load > LEAST {
                next.load = b.load + (load - b.load) * (1.0 - det::exp(-dt / FELT));
                next.most = det::max(b.most, next.load);
            } else if low < lies && v.y < 0.0 {
                let push = self.law.pressure(width, Meters::new(lies - low)).value() * self.sole.area();
                world.apply_force(b.foot, DVec3::Y * push, pose.position);
            } else if low > self.floor - self.sinks + LEAVES {
                if b.most > 0.0 {
                    let deep = det::min(sinkage_in(&self.sole, &self.law, b.most).value(), self.sinks);
                    left.push((i, Print { at: place.with_y(self.floor), way: ahead(pose.rotation), deep }, b.most));
                }
                next = Boot { load: 0.0, most: 0.0, ..b };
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

type Saved = (LaneKind, f64, Vec<u8>, ([Boot; 2], BodyId), BootSole, Bekker, f64, Vec<Print>);

impl serde::Serialize for Mire {
    fn serialize<S: serde::Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let terrain = self.terrain.save().map_err(|e| serde::ser::Error::custom(format!("{e:?}")))?;
        let (boots, prints) = ((&self.boots, self.rest), &self.prints);
        (self.kind, self.floor, terrain, boots, &self.sole, &self.law, self.sinks, prints).serialize(to)
    }
}

impl<'de> serde::Deserialize<'de> for Mire {
    fn deserialize<D: serde::Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        let (kind, floor, bytes, (boots, rest), sole, law, sinks, prints) = Saved::deserialize(from)?;
        let terrain =
            Terrain::restore(ground(kind, floor), &bytes).map_err(|e| serde::de::Error::custom(format!("{e:?}")))?;
        Ok(Self { kind, floor, terrain, boots, rest, sole, law, sinks, prints })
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
            // The deepest: a print of a boot that only touched the ground is no deeper than the ground's own steps.
            let most = mire.prints().iter().max_by(|a, b| a.deep.total_cmp(&b.deep)).unwrap();
            assert!(mire.height(most.at.x, most.at.z) < -0.5 * most.deep, "{most:?}");
            // The ground keeps a print in the cells of an eighth of a metre whose middles the sole covers. It covers two in the mean,
            // and where it comes down between the rows of them, none.
            let seen = mire.prints().iter().filter(|p| mire.height(p.at.x, p.at.z) < -0.5 * p.deep).count();
            assert!(3 * seen > 2 * deep.len(), "{seen} of {}", deep.len());
        }
    }
}
