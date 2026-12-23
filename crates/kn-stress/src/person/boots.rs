//! Boots on ground that gives (`person.md` §5.1's P1, `person-body-balance.md` §2.4): each sole stands on the terrain itself through four pads, heel and ball by left and right, so that it sinks as Bekker's law has it, holds by
//! the soil's own strength, turns about its ankle as a sole does, and leaves its print.

use kn_couple_person::Person;
use kn_couple_terrain::Shoe;
use kn_math::DVec3;
use kn_person::body::Segment;
use kn_physics::{BodyId, Shape, World};
use kn_terrain::Commit;
use kn_terrain_world::{CellPos, UNIT, World as Ground};
use kn_units::Meters;

use super::SiteError;

/// A person's two boots on the terrain.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Boots {
    pads: Vec<Shoe>,
}

impl Boots {
    /// `person`'s, their pads numbered from `first` in the terrain's commits, and whatever stands in for that ground under the rest of the body, `floor`, let through by the feet.
    ///
    /// # Errors
    ///
    /// A row the world refuses, or a person without feet.
    pub fn new(world: &mut World, person: &Person, first: u32, floor: Option<BodyId>) -> Result<Self, SiteError> {
        let mut pads = Vec::with_capacity(8);
        for side in [Segment::FootLeft, Segment::FootRight] {
            let body = person.body(side).ok_or(SiteError)?;
            let shape = person.layout().segments.iter().find(|s| s.segment == side).map(|s| s.shape);
            let Some(Shape::Box { half_extents: h }) = shape else { return Err(SiteError) };
            if let Some(floor) = floor {
                world.ignore_contacts(floor, body);
            }
            let h = DVec3::new(h.x, h.y, h.z);
            for (along, across) in [(-0.5, -0.5), (-0.5, 0.5), (0.5, -0.5), (0.5, 0.5)] {
                let at = DVec3::new(along * h.x, -h.y, across * h.z);
                let id = first + u32::try_from(pads.len()).unwrap_or(u32::MAX);
                let size = [Meters::new(h.x), Meters::new(h.z)];
                pads.push(Shoe::new(world, (body, id), at, size).map_err(|_| SiteError)?);
            }
        }
        Ok(Self { pads })
    }

    /// Before the world's step: each pad on what lies under it now. Whether all could be set.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        self.pads.iter_mut().fold(true, |ok, p| p.prepare(world, ground) && ok)
    }

    /// After it: what they press into the ground.
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.pads.iter_mut().flat_map(|p| p.commits(world, ground)).collect()
    }

    /// The load on each, left foot's four then the right's, N.
    #[must_use]
    pub fn loads(&self, world: &World) -> Vec<f64> {
        self.pads.iter().map(|p| p.force(world).map_or(0.0, |f| f.value())).collect()
    }
}

/// The ground's height at `(x, z)`, m, for a walk to plan its footfalls over.
#[must_use]
pub fn height(ground: &Ground, x: f64, z: f64) -> f64 {
    let units = ground.solid_units(CellPos::under(Meters::new(x), Meters::new(z)));
    f64::from(i32::try_from(units).unwrap_or(0)) * UNIT.value()
}

#[cfg(test)]
mod tests {
    use super::{Boots, height};
    use kn_couple_person::Person;
    use kn_math::DVec3;
    use kn_person::body::{Build, Layout, Segment};
    use kn_physics::{Pose, Settings, World};
    use kn_terrain::{Terrain, Weather};
    use kn_terrain_soil::SoilKind;
    use kn_terrain_world::{MacroMap, Strata};
    use kn_units::{MetersPerSecond, Seconds};

    /// Stands two seconds and walks eight on level ground of `kind`.
    fn walks(kind: SoilKind) {
        let mut world = World::new(Settings::default());
        let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(kind, 25_000)])));
        let person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), Pose::at(DVec3::ZERO), DVec3::Y, 1);
        let mut person = person.unwrap();
        let mut boots = Boots::new(&mut world, &person, 1, None).unwrap();
        let dt = Seconds::new(world.settings().step.value());
        let pelvis = person.body(Segment::Pelvis).unwrap();
        for k in 0..240 * 10 {
            let ground = |x: f64, z: f64| height(terrain.world(), x, z);
            let posture = if k < 480 {
                person.standing_posture(&world, DVec3::X)
            } else {
                person.walking_posture(&world, DVec3::X, MetersPerSecond::new(1.0), &ground)
            };
            person.hold(&mut world, &posture);
            assert!(boots.prepare(&mut world, terrain.world()));
            world.step();
            let commits = boots.commits(&world, terrain.world());
            let _ = terrain.step(commits, &Weather::default(), dt);
            if k % 240 == 239 {
                let p = world.pose(pelvis).unwrap().position;
                let feet = person.ankles(&world).unwrap();
                let loads = boots.loads(&world);
                println!(
                    "{kind:?} {} s: pelvis {p:.3}, ankles {feet:.3}, {:.0} N, {} steps",
                    k / 240 + 1,
                    loads.iter().sum::<f64>(),
                    person.footfalls()
                );
            }
        }
    }

    #[test]
    fn a_person_walks_on_real_ground() {
        for kind in [SoilKind::Gravel, SoilKind::Loam, SoilKind::Sand, SoilKind::Snow] {
            walks(kind);
        }
    }
}
