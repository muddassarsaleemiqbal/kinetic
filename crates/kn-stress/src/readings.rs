//! What a scene shows a player and an engineer, read by number: the loads its joints carry, the potentials of its networks'
//! nodes (volts, pascals), how fast its bodies go and where they are. For the quality gate's row R4: the same scene stepped
//! four times as finely must read the same (`docs/roadmap/phase-1-gate.md`).

use kn_math::DVec3;
use kn_physics::World;

use crate::Scene;
use crate::stage::Stage;

#[cfg(test)]
mod tests;

/// One reading of a scene, or the mean of several.
#[derive(Clone, Debug, Default)]
pub struct Readings {
    /// The force each joint carries, N.
    pub loads: Vec<f64>,
    /// Each network node's potential: V or Pa, an AC node's magnitude.
    pub potentials: Vec<f64>,
    /// How fast each body goes, m/s.
    pub speeds: Vec<f64>,
    /// Where each body is.
    pub places: Vec<DVec3>,
}

impl Readings {
    /// Adds what stands on `stage`.
    pub(crate) fn stage(&mut self, stage: &Stage) {
        self.world(&stage.world);
        for c in &stage.nets {
            self.potentials.extend(c.net.nodes().map(|n| c.net.potential(n)));
        }
        for c in &stage.ac {
            self.potentials.extend(c.net.nodes().map(|n| c.net.potential(n).norm_sqr().sqrt()));
        }
    }

    /// Adds a world's joints and bodies.
    fn world(&mut self, world: &World) {
        self.loads.extend(world.joints().map(|j| world.joint_load(j).map_or(0.0, |l| l.force.length())));
        for b in world.bodies() {
            self.speeds.push(world.velocity(b).map_or(0.0, |v| v.0.length()));
            self.places.push(world.pose(b).map_or(DVec3::ZERO, |p| p.position));
        }
    }

    /// Adds `share` of `other` to this one.
    fn take(&mut self, other: &Self, share: f64) {
        let add = |to: &mut Vec<f64>, from: &[f64]| {
            to.resize(from.len(), 0.0);
            to.iter_mut().zip(from).for_each(|(a, b)| *a += share * b);
        };
        add(&mut self.loads, &other.loads);
        add(&mut self.potentials, &other.potentials);
        add(&mut self.speeds, &other.speeds);
        self.places.resize(other.places.len(), DVec3::ZERO);
        self.places.iter_mut().zip(&other.places).for_each(|(a, &b)| *a += share * b);
    }
}

/// How far apart two readings of one scene stand: the same scene stepped at two rates.
#[derive(Clone, Copy, Debug, Default)]
pub struct Apart {
    /// All the loads' differences over all the loads: the whole scene's.
    pub loads: f64,
    /// The most any load of at least [`GREAT`] of the greatest is off, over itself.
    pub load: f64,
    /// The same two of the potentials.
    pub potentials: f64,
    /// See [`Apart::load`].
    pub potential: f64,
}

/// The share of a scene's greatest load or potential from which a reading is held to its own bound: a slack sling's last link
/// that lies on its load is no reading of a crane.
pub const GREAT: f64 = 0.1;

impl Readings {
    /// How far this one stands from `finer`, what the scene reads stepped more finely.
    #[must_use]
    pub fn apart(&self, finer: &Self) -> Apart {
        let whole = |a: &[f64], b: &[f64]| {
            let off: f64 = a.iter().zip(b).map(|(a, b)| (a - b).abs()).sum();
            let all: f64 = b.iter().map(|b| b.abs()).sum();
            if all > 0.0 { off / all } else { 0.0 }
        };
        let one = |a: &[f64], b: &[f64]| {
            let most = b.iter().map(|b| b.abs()).fold(0.0, f64::max);
            let great = a.iter().zip(b).filter(|(_, b)| b.abs() > GREAT * most);
            great.map(|(a, b)| (a / b - 1.0).abs()).fold(0.0, f64::max)
        };
        Apart {
            loads: whole(&self.loads, &finer.loads),
            load: one(&self.loads, &finer.loads),
            potentials: whole(&self.potentials, &finer.potentials),
            potential: one(&self.potentials, &finer.potentials),
        }
    }
}

/// Runs `scene`, each step cut in `finer`, to `end` s, and reads it on the mean over its last `over` s.
pub fn run(scene: &mut dyn Scene, finer: u32, [end, over]: [f64; 2]) -> Readings {
    if finer > 0 {
        scene.make_finer(finer);
    }
    let rate = 240.0 * f64::from(finer.max(1));
    let (last, first) = (libm::round(end * rate), libm::round((end - over) * rate));
    let mut mean = Readings::default();
    let mut step = 0.0;
    while step < last {
        scene.step();
        step += 1.0;
        if step > first {
            mean.take(&scene.readings(), 1.0 / (last - first));
        }
    }
    mean
}
