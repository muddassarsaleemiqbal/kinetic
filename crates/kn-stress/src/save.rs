//! The save gate (plan 1.06): a scene's worlds and networks, saved part way through and read back, are bit for bit
//! the ones they were saved from, and go on bit for bit as they would have.
//!
//! Two copies of a scene are built from one seed and stepped alike. The second is then read back from the first's
//! save ([`Scene::save`], [`Scene::load`]): every world made afresh from its bytes ([`World::restore`]), every
//! machine solver too (`kn_implicit::Solver::restore`), every network read back over its own elements
//! ([`kn_net::Network::load`]). The scenes' controls (a valve's schedule, a switching stream's place) are a bench rig's,
//! built in code and in no save, which is why both copies are stepped alike; the designs' scenes save theirs too, and
//! are read back into a copy never stepped ([`go_on`]). A save that lost anything the next steps read (a kept impulse, a
//! sleep timer, an element's state) shows as the two copies' hashes parting.

pub(crate) mod part;

use kn_physics::World;

use crate::{Hasher, Kind, Scene, Stage, build};

/// What the save gate found for one scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RoundTrip {
    /// Bytes saved over every stage.
    pub bytes: usize,
    /// The scene's hash when it was saved.
    pub saved: u64,
    /// The hashes of the scene stepped on and of its restored copy stepped on alike.
    pub after: [u64; 2],
}

/// Steps a scene `steps` steps, by whole frames where it steps its islands in parallel, as the bench does.
pub fn advance(scene: &mut dyn Scene, steps: u32) {
    if scene.is_parallel_frame() {
        let per = scene.info().steps_per_frame.max(1);
        for _ in 0..(steps / per) {
            scene.step_frame();
        }
        for _ in 0..(steps % per) {
            scene.step();
        }
    } else {
        for _ in 0..steps {
            scene.step();
        }
    }
}

/// The saves read in turn by [`Scene::load`].
pub type Reader<'a> = core::slice::Iter<'a, Vec<u8>>;

/// A stage's saves: its world's, then each network's and its port groups' couplings' (`Coupled::save_groups`), then
/// each AC network's.
///
/// # Errors
///
/// A part that cannot be written.
pub fn save_stage(stage: &Stage, out: &mut Vec<Vec<u8>>) -> Result<(), String> {
    out.push(stage.world.save().map_err(|e| format!("saving a world: {e}"))?);
    for c in &stage.nets {
        out.push(c.net.save().map_err(|e| format!("saving a network: {e}"))?);
        out.push(c.save_groups().map_err(|e| format!("saving a network's port groups: {e}"))?);
    }
    for c in &stage.ac {
        out.push(c.net.save().map_err(|e| format!("saving an AC network: {e}"))?);
    }
    Ok(())
}

/// Reads a stage back from [`save_stage`]'s saves: its world made afresh from its bytes, its networks read back over
/// their own elements.
///
/// # Errors
///
/// Too few saves, or one that cannot be read.
pub fn load_stage(stage: &mut Stage, saves: &mut Reader<'_>) -> Result<(), String> {
    let bytes = saves.next().ok_or("too few saves")?;
    stage.world = World::restore(bytes).map_err(|e| format!("reading a world: {e}"))?;
    for c in &mut stage.nets {
        load_network(&mut c.net, saves)?;
        let bytes = saves.next().ok_or("too few saves")?;
        c.load_groups(bytes).map_err(|e| format!("reading a network's port groups: {e}"))?;
    }
    for c in &mut stage.ac {
        load_network(&mut c.net, saves)?;
    }
    Ok(())
}

/// Reads the next save over `net`.
///
/// # Errors
///
/// Too few saves, or one that cannot be read.
pub fn load_network<S>(net: &mut kn_net::Network<S>, saves: &mut Reader<'_>) -> Result<(), String>
where
    S: kn_net::Scalar + serde::Serialize + serde::de::DeserializeOwned,
{
    let bytes = saves.next().ok_or("too few saves")?;
    net.load(bytes).map_err(|e| format!("reading a network: {e}"))
}

/// Builds the scene twice, steps both `before` steps, restores the second from the first's save, checks that saving
/// the restored copy gives the same bytes, and steps both `after` more.
///
/// # Errors
///
/// A save that cannot be written or read, a restored copy whose save differs from the one it was read from, or a
/// scene whose two copies differ before the save (a scene that is not deterministic).
pub fn round_trip(kind: Kind, scale: u32, seed: u64, before: u32, after: u32) -> Result<RoundTrip, String> {
    let mut a = build(kind, scale, seed);
    let mut b = build(kind, scale, seed);
    advance(a.as_mut(), before);
    advance(b.as_mut(), before);
    let saved = a.hash();
    if b.hash() != saved {
        return Err(format!("{kind:?}: its two copies differ before the save"));
    }
    let saves = a.save().map_err(|e| format!("{kind:?}: {e}"))?;
    b.load(&saves).map_err(|e| format!("{kind:?}: {e}"))?;
    if b.save().map_err(|e| format!("{kind:?}: {e}"))? != saves {
        return Err(format!("{kind:?}: the restored copy saves differently"));
    }
    if b.hash() != saved {
        return Err(format!("{kind:?}: the restored copy's hash differs from the saved scene's"));
    }
    advance(a.as_mut(), after);
    advance(b.as_mut(), after);
    let hashes = [a.hash(), b.hash()];
    if hashes[0] == hashes[1] && a.save()? != b.save()? {
        return Err(format!("{kind:?}: the restored copy parts from its original where its hash does not read"));
    }
    Ok(RoundTrip { bytes: saves.iter().map(Vec::len).sum(), saved, after: hashes })
}

/// A scene of any design that saves its whole state as bytes, as [`go_on`] drives it.
pub trait Whole {
    /// One 60 fps frame.
    fn frame(&mut self);
    /// Its state's hash.
    fn hash(&self) -> u64;
    /// Its save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save(&self) -> Result<Vec<u8>, String>;
    /// Reads a save back into a scene built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not this scene's save.
    fn load(&mut self, bytes: &[u8]) -> Result<(), String>;
}

/// Runs `a` `before` frames, reads `b`, a second copy as built, back from its save, checks that it saves the same
/// bytes and hashes the same, and runs both `after` more frames; where their hashes then agree their whole saves must
/// too, since a hash reads only a part of a scene's state.
///
/// # Errors
///
/// A save that cannot be written or read, or a restored copy that saves or hashes otherwise than its original.
pub fn go_on<T: Whole>(mut a: T, mut b: T, before: u32, after: u32) -> Result<RoundTrip, String> {
    for _ in 0..before {
        a.frame();
    }
    let saved = a.hash();
    let bytes = a.save()?;
    b.load(&bytes)?;
    if b.save()? != bytes {
        return Err("the restored copy saves differently".to_owned());
    }
    if b.hash() != saved {
        return Err("the restored copy's hash differs from the saved scene's".to_owned());
    }
    for _ in 0..after {
        a.frame();
        b.frame();
    }
    let hashes = [a.hash(), b.hash()];
    if hashes[0] == hashes[1] && a.save()? != b.save()? {
        return Err("the restored copy parts from its original in state its hash does not read".to_owned());
    }
    Ok(RoundTrip { bytes: bytes.len(), saved, after: hashes })
}

/// `hash` together with all that was saved beside it.
#[must_use]
pub fn mixed(hash: u64, saves: &[Vec<u8>]) -> u64 {
    let mut h = Hasher::default();
    h.u64(hash);
    saves.iter().for_each(|bytes| h.bytes(bytes));
    h.finish()
}

/// The hash of `scene` together with everything it saves; none where a part of it cannot be written. A scene's own hash reads only a share
/// of its state, and what it leaves out (how wet a person's clothes are, a filter's memory) shows only once it has changed what is read.
#[must_use]
pub fn whole_hash(scene: &impl Whole) -> Option<u64> {
    Some(mixed(scene.hash(), &[scene.save().ok()?]))
}

/// The whole hash ([`whole_hash`]) of the scene that `build` builds after `frames` frames on one thread and on ten, which must be the
/// same; none where it cannot be built or saved.
pub fn agreement<S: Whole>(build: impl Fn() -> Option<S> + Sync, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut scene = build()?;
            for _ in 0..frames {
                scene.frame();
            }
            whole_hash(&scene)
        })
    })
}

#[cfg(test)]
mod tests {
    use super::round_trip;
    use crate::Kind;

    /// Scene A (the machine: joints, contacts, hydraulics coupled to its rams) saved after a few steps goes on bit for
    /// bit as the scene it was saved from. Every scene is checked by `cargo run --example save` (`kn-stress`).
    #[test]
    fn machine_round_trips_bit_for_bit() {
        let r = round_trip(Kind::Machine, 1, 1, 6, 6);
        let r = r.unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert!(r.bytes > 0);
    }

    /// Scene E (the hydraulics: each machine's pump and cylinders coupled through their oil, as compliant couplings
    /// the world solves with their joints, decisions §133) saved after its couplings were made goes on bit for bit:
    /// the couplings' rows and held impulses are the world's save, and which couplings its port groups made is the
    /// stage's (`Coupled::save_groups`). Read back without the latter, the copy made its couplings again and parted.
    #[test]
    fn hydraulics_round_trips_bit_for_bit_with_its_couplings() {
        let r = round_trip(Kind::Hydraulics, 1, 1, 12, 12);
        let r = r.unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
    }

    /// Scene I, its machines and its harness stepped once a frame by then (decisions §1670, §1671), saved in the midst of
    /// a frame.
    #[test]
    fn machines_at_ease_round_trip_bit_for_bit() {
        let r = round_trip(Kind::Vehicle, 1, 1, 82, 12);
        let r = r.unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
    }
}
