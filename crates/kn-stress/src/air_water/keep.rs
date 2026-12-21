//! An air-and-water scene saved part way through and read back goes on bit for bit (`air-water.md` §6, plan 1.24): its
//! world's own save ([`World::save`]), its steps and each crew's state, every part of it plain data written whole. The
//! sea is not saved: its waves are its seed's, and its surface at the last 60 Hz frame is worked out again from the
//! time ([`kn_water_surface::Ocean::frame`]).

use kn_physics::World;

use super::budget::AirWaterKind;
use super::crew::{Scene, time};
use super::fleet::PER_FRAME;
use super::scene::AirWaterScene;
use crate::save::part::{read, same, write};
use crate::save::{RoundTrip, Whole, go_on};

impl Whole for Scene {
    fn frame(&mut self) {
        let _ = AirWaterScene::frame(self);
    }

    fn hash(&self) -> u64 {
        AirWaterScene::hash(self)
    }

    /// The scene's save: its world's, its steps and each crew's.
    fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the world: {e}"))?;
        let crews = self.crews.iter().map(|c| c.save_state()).collect::<Result<Vec<_>, _>>()?;
        write(&(world, self.steps, crews), "the scene")
    }

    /// Reads the save back into a scene built the same way; after an error the scene is part read, and is not to be
    /// stepped.
    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, steps, crews): (Vec<u8>, u64, Vec<Vec<u8>>) = read(bytes, "the scene")?;
        same("the crews", crews.len(), self.crews.len())?;
        self.world = World::restore(&world).map_err(|e| format!("reading the world: {e}"))?;
        self.steps = steps;
        if let Some(sea) = &mut self.sea {
            // The surface the steps since the last 60 Hz frame read: the frame the last step taken was in.
            let last = steps.saturating_sub(1);
            sea.frame = sea.ocean.frame(time(last - last % u64::from(PER_FRAME)));
        }
        for (crew, bytes) in self.crews.iter_mut().zip(&crews) {
            crew.load_state(bytes)?;
        }
        Ok(())
    }
}

/// [`crate::save::go_on`] for `kind` at `scale`: saved after `before` frames and run `after` more.
///
/// # Errors
///
/// A save that cannot be written or read, or a restored copy that saves or hashes otherwise than its original.
pub fn round_trip(kind: AirWaterKind, scale: u32, before: u32, after: u32) -> Result<RoundTrip, String> {
    go_on(kind.scene(scale), kind.scene(scale), before, after).map_err(|e| format!("{}: {e}", kind.name()))
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;

    use crate::air_water::airfield::Airfield;
    use crate::air_water::convoy::Convoy;
    use crate::air_water::crew::{Scene, Sea};
    use crate::air_water::fleet::Fleet;
    use crate::air_water::rotorcraft::Rotorcraft;
    use crate::save::go_on;

    /// A few of each craft in one world under the storm: five boats, one breached, five helicopters, one in each role,
    /// two trucks, one with a snorkel, and five aircraft, one behind another's wake.
    fn a_few_of_each() -> Scene {
        let mut scene = Scene::new(Some(Sea::storm()));
        let world = scene.world_mut();
        let wind = DVec3::Z * 15.0;
        let boats = Fleet::launch(world, 5, DVec3::ZERO);
        let helicopters = Rotorcraft::add(world, 5, DVec3::Z * -1_200.0, wind);
        let trucks = Convoy::add(world, 2, DVec3::Z * 1_200.0, wind);
        let aircraft = Airfield::add(world, 5, DVec3::Z * 2_500.0, DVec3::X * 12.0);
        scene.add(Box::new(boats));
        scene.add(Box::new(helicopters));
        scene.add(Box::new(trucks));
        scene.add(Box::new(aircraft));
        scene
    }

    /// Saved a few frames in, with the breached boat taking on water and the wakes shedding, every crew goes on bit
    /// for bit as the scene it was saved from; the sea's surface is worked out again from the time.
    #[test]
    fn every_crew_goes_on_bit_for_bit_from_a_save() {
        let r = go_on(a_few_of_each(), a_few_of_each(), 5, 5).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert_ne!(r.saved, r.after[0]);
    }
}
