//! A beach in a blow (`air-water-hydro.md` §1.2): a 1 m sea running in up a 1 in 20 beach, rising as it shoals, breaking a
//! metre and a half deep and piling the water up at the waterline, with crates adrift in it for the surf to bring ashore.
//! `act` drops the tide and brings it back.

use kn_couple_air_water::{HullBody, Swell};
use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Radians, Seconds,
};
use kn_water_surface::{SeaState, Surface};

use super::boat::{GRAVITY, SEA, water};
use super::crew::Sea;
use super::fleet::PER_FRAME;

/// The beach's slope, the still waterline at x 0 and the land ahead, and how far it reaches out and up, m.
const SLOPE: f64 = 0.05;
const REACH: [f64; 2] = [-120.0, 40.0];
/// The crates' size, m, and density, kg/m³.
const CRATE: DVec3 = DVec3::new(1.2, 0.8, 1.0);
const LADEN: f64 = 400.0;
/// Where they are cast adrift, m.
const ADRIFT: [(f64, f64); 3] = [(-36.0, -4.0), (-34.0, 0.0), (-38.0, 4.0)];
/// How far the tide drops, m, and how fast it is shown to, m/s.
const EBB: (f64, f64) = (0.8, 0.05);

/// The beach, its sea and what drifts on it.
pub struct Beach {
    world: World,
    shore: Shore,
    crates: Vec<HullBody>,
    clock: u32,
}

/// The sea on the beach.
struct Shore {
    sea: Sea,
    /// The still water's level and where the tide takes it, m.
    level: (f64, f64),
}

impl Shore {
    /// The sea over `(x, z)` as the beach has made it.
    fn over(&self, x: f64, z: f64) -> Surface {
        self.sea.frame.over(x, z, Meters::new(self.level.0 - Beach::ground(x)))
    }

    /// The water's height at `(x, z)`, m, as it is where the beach is as high as at `middle`: under the sand where that is
    /// dry. A crate's is read by its own middle, for the set-up's slope is held up by the breaking waves' thrust on the
    /// water and is no push on what floats in it.
    fn water(&self, x: f64, z: f64, middle: f64) -> f64 {
        let depth = Meters::new(self.level.0 - Beach::ground(middle));
        let wet = depth.value() + self.sea.frame.setup(depth).value() > 0.0;
        if wet { self.level.0 + self.sea.frame.over(x, z, depth).height } else { Beach::ground(middle) - 1.0 }
    }
}

/// What the bench's readouts show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surf {
    /// The sea's height offshore and at its highest on the beach, m, and the depth it breaks at.
    pub height: [f64; 2],
    /// The depth it breaks at, m.
    pub breaking: f64,
    /// How far the mean water stands over the still water at the waterline, m.
    pub setup: f64,
    /// How far each crate is from the still waterline, m: less than nothing is still out.
    pub crates: [f64; 3],
}

impl Default for Beach {
    fn default() -> Self {
        Self::new(12.0)
    }
}

impl Beach {
    /// A beach with a wind of `wind` m/s blowing on it over 30 km of sea; flat calm for none.
    #[must_use]
    pub fn new(wind: f64) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let turn = DQuat::from_rotation_z(det::atan(SLOPE));
        let long = (REACH[1] - REACH[0]) * det::hypot(1.0, SLOPE);
        let middle = 0.5 * (REACH[0] + REACH[1]);
        let at = DVec3::new(middle, SLOPE * middle, 0.0) - turn * DVec3::Y;
        let slab = Shape::cuboid(DVec3::new(long, 2.0, 60.0));
        let _ = world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::new(at, turn)));
        let state = SeaState {
            wind: MetersPerSecond::new(wind),
            fetch: Meters::new(30_000.0),
            peakedness: 3.3,
            spreading: 8.0,
            heading: Radians::new(0.0),
        };
        let floating = CubicMeters::new(LADEN * CRATE.x * CRATE.y * CRATE.z / SEA);
        let fluid = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let density = KilogramsPerCubicMeter::new(LADEN);
        let crates = ADRIFT
            .iter()
            .filter_map(|&(x, z)| {
                let shape = Shape::cuboid(CRATE);
                let desc =
                    BodyDesc::dynamic(shape, Material { density, ..Material::WOOD }, Pose::at(DVec3::new(x, 0.1, z)));
                let id = world.add_body(&desc).ok()?;
                Some(HullBody::estimated(id, HydroMesh::cuboid(CRATE), floating, fluid).dragged(water().viscosity))
            })
            .collect();
        Self { world, shore: Shore { sea: Sea::of(&state), level: (0.0, 0.0) }, crates, clock: 0 }
    }

    /// The beach's height at `x`, m.
    #[must_use]
    pub fn ground(x: f64) -> f64 {
        SLOPE * x
    }

    /// The tide's one act: out, and back in.
    pub const fn act(&mut self) {
        self.shore.level.1 = if self.shore.level.1 == 0.0 { -EBB.0 } else { 0.0 };
    }

    /// The water's height at `(x, z)`, m: under the sand where the beach is dry.
    #[must_use]
    pub fn water(&self, x: f64, z: f64) -> f64 {
        self.shore.water(x, z, x)
    }

    /// One 60 fps frame: the sea's surface, and four steps on it.
    pub fn frame(&mut self) {
        let shore = &mut self.shore;
        let (now, to) = shore.level;
        shore.level.0 = now + det::clamp(to - now, -EBB.1 / 60.0, EBB.1 / 60.0);
        shore.sea.frame = shore.sea.ocean.frame(Seconds::new(f64::from(self.clock) / 60.0));
        self.clock += 1;
        let (shore, wavenumber) = (&self.shore, self.shore.sea.wavenumber());
        for _ in 0..PER_FRAME {
            for hull in &mut self.crates {
                let Some(at) = self.world.pose(hull.body).map(|p| p.position) else { continue };
                let swell = Swell::under(hull, &self.world, wavenumber, |p| {
                    let here = shore.over(p.x, p.z);
                    (here.lift, here.velocity)
                });
                let surface = |p: DVec3| Meters::new(shore.water(p.x, p.z, at.x));
                let _ = hull.load_in(&mut self.world, KilogramsPerCubicMeter::new(SEA), &surface, swell);
            }
            self.world.step();
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The crates' bodies.
    pub fn crates(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.crates.iter().map(|c| c.body)
    }

    /// What the surf is doing.
    #[must_use]
    pub fn surf(&self) -> Surf {
        let frame = &self.shore.sea.frame;
        let height = |depth: f64| frame.height(Meters::new(depth)).value();
        let highest = (0..60_u32).map(|i| height(0.1 * f64::from(i))).fold(0.0, det::max);
        let line = self.shore.level.0 / SLOPE;
        let mut crates = [f64::NAN; 3];
        for (slot, id) in crates.iter_mut().zip(self.crates()) {
            *slot = self.world.pose(id).map_or(f64::NAN, |p| p.position.x - line);
        }
        Surf {
            height: [self.shore.sea.significant_height().value(), highest],
            breaking: frame.breaking,
            setup: frame.setup(Meters::new(0.0)).value(),
            crates,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{ADRIFT, Beach};

    /// Crates adrift 35 m out, just outside the break, go in with the water: a minute and a half on each is over 10 m nearer the shore,
    /// where every wave has broken, and within 7 m of a cork let go beside it, which goes just as the surface does. On a calm day they
    /// lie where they were.
    #[test]
    fn the_surf_brings_crates_in() {
        let mut calm = Beach::new(0.0);
        for _ in 0..60 * 5 {
            calm.frame();
        }
        assert!(
            calm.surf().crates.iter().zip(ADRIFT).all(|(x, (from, _))| (x - from).abs() < 0.5),
            "{:?}",
            calm.surf()
        );
        let mut beach = Beach::default();
        let mut corks = ADRIFT;
        for _ in 0..60 * 90 {
            beach.frame();
            for (x, z) in &mut corks {
                let v = beach.shore.over(*x, *z).velocity;
                (*x, *z) = (*x + v.x / 60.0, *z + v.z / 60.0);
            }
        }
        let surf = beach.surf();
        println!("{surf:?}");
        let [open, most] = surf.height;
        assert!((1.2..1.7).contains(&surf.breaking) && most < open * 1.05 && surf.setup > 0.2);
        assert!(surf.crates.iter().zip(ADRIFT).all(|(x, (from, _))| x - from > 10.0 && *x < 0.0), "{surf:?}");
        assert!(surf.crates.iter().zip(corks).all(|(x, (cork, _))| (x - cork).abs() < 7.0), "{surf:?} {corks:?}");
    }
}
