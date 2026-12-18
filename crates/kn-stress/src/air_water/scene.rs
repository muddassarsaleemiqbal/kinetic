//! What the bench asks of every air-and-water scene: a frame stepped and timed by side, its state's hash, and a
//! tally of what its craft did.

use kn_units::Meters;

/// A frame's time by side, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FleetSplit {
    /// The air and the water: the ocean, the wakes, every hull's pressure, screw, resistance and flooding, and the
    /// wind on what is built above the water.
    pub water: f64,
    /// The physics' step of the bodies.
    pub physics: f64,
    /// Re-splitting welded parts into rigid groups after a break (the design's re-split hitch, `air-water.md` §5.1).
    pub edit: f64,
}

impl FleetSplit {
    /// Adds `other`'s times to these.
    pub fn add(&mut self, other: Self) {
        self.water += other.water;
        self.physics += other.physics;
        self.edit += other.edit;
    }
}

/// What a scene's craft did by the end of a run.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tally {
    /// Their mean speed ahead, m/s.
    pub speed: f64,
    /// The water in their compartments, m³.
    pub flooded: f64,
    /// Those whose deck is below the mean sea.
    pub awash: usize,
}

/// An air-and-water monster scene, as the bench drives it.
pub trait AirWaterScene {
    /// One 60 fps frame: four 240 Hz steps.
    fn frame(&mut self) -> FleetSplit;
    /// The scene's state hash.
    fn hash(&self) -> u64;
    /// What its craft did so far.
    fn tally(&self) -> Tally;
    /// The sea's significant wave height.
    fn significant_height(&self) -> Meters;
}
