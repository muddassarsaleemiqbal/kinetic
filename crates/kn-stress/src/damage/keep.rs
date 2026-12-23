//! A damage scene saved part way through and read back goes on bit for bit (`damage-wear.md` §6, plan 1.29): its
//! world's own save ([`World::save`]), its steps and each crew's state, every part of it plain data written whole, a
//! crew's networks by their own save over the networks of a crew built the same way (`kn_net::Network::load`).

use kn_net_core::Network;
use kn_physics::World;

use super::DamageKind;
use super::crew::Scene;
use crate::save::part::{read, same, write};
use crate::save::{RoundTrip, Whole, go_on};

/// The saves of a thing's two networks.
pub(super) type Networks = [Vec<u8>; 2];

/// A thing's two networks' saves.
pub(super) fn networks(nets: [&Network<f64>; 2]) -> Result<Networks, String> {
    let [a, b] = nets.map(|n| n.save().map_err(|e| format!("saving a network: {e}")));
    Ok([a?, b?])
}

/// Reads [`networks`]' saves over `here`, a thing's networks built the same way, and takes them.
pub(super) fn reload(here: [&mut Network<f64>; 2], saves: &Networks) -> Result<[Network<f64>; 2], String> {
    let [a, b] = here;
    let [ra, rb] = saves;
    a.load(ra).map_err(|e| format!("reading a network: {e}"))?;
    b.load(rb).map_err(|e| format!("reading a network: {e}"))?;
    Ok([core::mem::take(a), core::mem::take(b)])
}

impl Scene {
    /// The scene's save: its world's, its steps and each crew's.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the world: {e}"))?;
        let crews = self.crews.iter().map(|c| c.save_state()).collect::<Result<Vec<_>, _>>()?;
        write(&(world, self.steps, crews), "the scene")
    }

    /// Reads [`Scene::save`]'s bytes back into a scene built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not this scene's save; the scene is then part read, and is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, steps, crews): (Vec<u8>, u64, Vec<Vec<u8>>) = read(bytes, "the scene")?;
        same("the crews", crews.len(), self.crews.len())?;
        self.world = World::restore(&world).map_err(|e| format!("reading the world: {e}"))?;
        self.steps = steps;
        for (crew, bytes) in self.crews.iter_mut().zip(&crews) {
            crew.load_state(bytes)?;
        }
        Ok(())
    }
}

impl Whole for Scene {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        Self::save(self)
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        Self::load(self, bytes)
    }
}

/// [`crate::save::go_on`] for `kind` at `scale`: saved after `before` frames and run `after` more; `None` for a scene
/// not built yet.
#[must_use]
pub fn round_trip(kind: DamageKind, scale: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    let (a, b) = (kind.scene(scale)?, kind.scene(scale)?);
    Some(go_on(a, b, before, after).map_err(|e| format!("{}: {e}", kind.name())))
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;

    use crate::damage::cranes::Cranes;
    use crate::damage::fires::Fires;
    use crate::damage::fleet::Fleet;
    use crate::damage::{PileUp, Scene, Structure};
    use crate::save::go_on;

    /// One of each crew's things in one world: a girder line about to be blasted, a car about to strike a wall (its
    /// zones, glass, radiator, cable and bonnet), a crane and an excavator, two vehicles on the hill, and a fire and a
    /// battery rack.
    fn one_of_each() -> Scene {
        let mut scene = Scene::new();
        let world = scene.world_mut();
        let line = Structure::new(world, 1, DVec3::ZERO);
        let car = PileUp::single(world, 25.0, 2.0, None);
        let cranes = Cranes::new(world, (1, 3), DVec3::X * -600.0);
        let fleet = Fleet::new(world, (2, 4), DVec3::X * -2000.0);
        let fires = Fires::new(world, (1, 1), DVec3::X * 600.0);
        scene.add(Box::new(line));
        scene.add(Box::new(car));
        scene.add(Box::new(cranes));
        scene.add(Box::new(fleet));
        scene.add(Box::new(fires));
        scene
    }

    /// Saved with the car's front part folded (6 frames in, 0.1 s: 2.5 m at 25 m/s closes its 2 m gap), every crew
    /// goes on bit for bit through the rest of the crash as the scene it was saved from.
    #[test]
    fn every_crew_goes_on_bit_for_bit_from_a_save_inside_a_crash() {
        let r = go_on(one_of_each(), one_of_each(), 6, 12).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert_ne!(r.saved, r.after[0]);
    }
}
