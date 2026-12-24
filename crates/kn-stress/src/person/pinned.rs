//! A worker pinned under a load (`person.md` §9.3's "sustained crush force on the torso"): knocked down, and once they
//! lie, 300 kg of bricks on a pallet are set down on their chest until it is taken off.

use kn_math::DVec3;
use kn_person::balance::fall::GOOD;
use kn_person::body::Segment;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};

use super::cab::solid;
use super::walker::Walker;

/// The pallet with its bricks: its size, m, and its mass, kg; and how far over the chest it is let down from, m.
const LOAD: (DVec3, f64) = (DVec3::new(0.40, 0.35, 1.2), 300.0);
const OVER: f64 = 0.02;
/// How long the knock keeps them out once the load is on them, ms: then they lie awake under it. Under which height
/// their trunk's middle lies, m, and how many steps they have lain so when it comes.
const KNOCK: u64 = 2_000;
const LIES: f64 = 0.35;
const LAIN: u32 = 180;

/// The load over worker `walker`, or on its way.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Pinned {
    /// Who.
    pub walker: usize,
    /// The load, once it is on them.
    pub load: Option<BodyId>,
    /// For how many steps they have lain.
    lain: u32,
}

impl Pinned {
    /// Knocks worker `walker` down, to be pinned as soon as they lie.
    pub fn new(walker: usize, who: &mut Walker) -> Self {
        who.person.put_out(GOOD);
        who.pinned = true;
        Self { walker, load: None, lain: 0 }
    }

    /// Sets the load down once they lie.
    pub fn step(&mut self, world: &mut World, who: &mut Walker) {
        let Some(chest) = who.person.body(Segment::Torso).filter(|_| self.load.is_none()) else { return };
        let Some(at) = world.pose(chest) else { return };
        self.lain = if at.position.y < LIES { self.lain + 1 } else { 0 };
        if self.lain < LAIN {
            return;
        }
        who.person.put_out(KNOCK);
        let up = 0.12 + 0.5 * LOAD.0.y + OVER;
        let desc = BodyDesc::dynamic(Shape::cuboid(LOAD.0), Material::CONCRETE, Pose::at(at.position + DVec3::Y * up));
        self.load = world.add_body(&desc.with_mass(solid(LOAD.1, LOAD.0))).ok();
    }

    /// Takes the load off again.
    pub fn free(self, world: &mut World, who: Option<&mut Walker>) {
        if let Some(load) = self.load {
            world.remove_body(load);
        }
        if let Some(who) = who {
            who.pinned = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::person::Walker;
    use crate::person::lane::{Lane, LaneKind};
    use crate::person::site::{Site, SiteSplit};

    /// Runs a site for `time` seconds, and says what lies on its worker's chest, N, how much of a held
    /// breath is gone, and whether they are out.
    fn run(site: &mut Site, time: u32) -> (f64, f64, bool) {
        for _ in 0..time * 240 {
            site.step(&mut SiteSplit::default());
        }
        let p = &site.walkers().next().unwrap().person;
        (p.pinned_by().value(), p.airway().spent(), p.is_out())
    }

    /// The pallet lies on a knocked worker with what does not rest on the floor of its 2.94 kN. They lie awake under it,
    /// for they cannot throw it off, and their air runs out: at this rate they are out after 2 min 30 s (§1234). Taken
    /// off, it all comes back.
    #[test]
    fn a_worker_under_a_pallet_stays_down_and_runs_out_of_air() {
        let mut site = Site::new();
        let lane = Lane { kind: LaneKind::Level, start: 0.0, z: 0.0, floor: 0.0 };
        lane.build(site.world_mut()).unwrap();
        let who = Walker::new(site.world_mut(), lane, 2, 0).unwrap();
        site.add_walker(who);
        let _ = run(&mut site, 1);
        site.pin(0);
        let (load, before, out) = run(&mut site, 12);
        assert!((2_000.0..3_300.0).contains(&load) && before > 0.0 && !out, "{load} N, {before}");
        let (load, after, _) = run(&mut site, 10);
        println!("{load:.0} N on the chest, {before:.2} of a held breath gone, and {after:.2} ten seconds on");
        assert!((2_000.0..3_300.0).contains(&load) && after > before + 0.1, "{load} N, {before}, {after}");
        site.pin(0);
        let (load, back, out) = run(&mut site, 12);
        assert!(load < 800.0 && back < 0.5 * before && !out, "{load} N, {back}, {out}");
    }
}
