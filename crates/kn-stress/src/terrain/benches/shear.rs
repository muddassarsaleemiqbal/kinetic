//! A Bevameter's shear plate on the terrain's ground: pressed at a set load and drawn along at a set speed, the soil's
//! shear stress on it read against how far it has gone (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4).
//!
//! The plate is one shoe of a crawler's track with no grouser (`kn_couple_traction::GroundTrack` on one station), its belt
//! held to its frame by a brake, so what it reads is the shear every track on this ground feels. Beside it stands
//! Janosi and Hanamoto's `(c + p tan φ) (1 − e^(−j/K))`, humped for a brittle soil (Janosi & Hanamoto 1961; Wong 2008,
//! eqs. 2.28 and 2.29). The work of pressing the ground ahead holds the plate back too; the soil's shear is read apart
//! from it.

use kn_couple_traction::{Gear, GroundTrack, Run, Track};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointKind, Material, Pose, RowSide, Shape, World,
};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, GRAVITY, World as Ground};
use kn_track::shoe::{Plate, hump, phi};
use kn_units::{Meters, NewtonMeters};

use super::super::{Machine, Trace};
use super::press::{POINTS, due};
use super::stands;
use crate::Hasher;
use crate::save::part;

/// The plate's side and thickness, and its belt's drum's side and radius over it, m: of steel, since a light body
/// between the ram and the soil leaves the solver's rows all but dependent, and their forces unsettled.
const PLATE: f64 = 0.3;
const THICK: f64 = 0.1;
const DRUM: f64 = 0.2;
const RADIUS: f64 = 0.1;
/// The pressure it is held to the ground with, Pa, come on over its first seconds, and when it is drawn, s.
const PRESSURE: f64 = 50e3;
const LOADED: f64 = 1.5;
const DRAWN: f64 = 2.0;
/// How fast it is drawn, m/s, and how far, m: four times the slowest soil's shear modulus but peat's.
const SPEED: f64 = 0.03;
const FAR: f64 = 0.15;
/// What the oil in the ram that loads it resists it with, N·s/m: near the critical damping of the plate's 160 kg on sand, which gives 2 mm at 50 kPa and
/// back; and the guides' and the brake's hold: far above any load.
const OIL: f64 = 4e4;
const GUIDE: f64 = 1e8;

/// A shear plate at its work.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Shear {
    kind: SoilKind,
    /// The soil's cohesion, Pa, and `tan φ`, as wet as it lies.
    strength: [f64; 2],
    body: BodyId,
    track: GroundTrack,
    /// The load, the draw along x, and the guides: across, and about x, y and z.
    rows: [ExternalRowId; 6],
    /// Its own weight, N, which its ram need not press; where it started, m.
    weight: f64,
    from: f64,
    time: f64,
    /// How far it has gone, m, its shear stress and its pressure, Pa.
    gone: f64,
    shear: f64,
    pressure: f64,
    /// Its pressure on the mean while it is drawn, Pa, and the steps that is over.
    mean: f64,
    steps: f64,
    /// Its travel, cm, and shear stress, kPa, every [`super::press::READ`] steps it is drawn.
    log: Vec<[f64; 2]>,
}

impl Shear {
    /// Janosi and Hanamoto's shear stress at `pressure` once it has gone `j`, Pa.
    fn by_hand(&self, pressure: f64, j: f64) -> f64 {
        let soil = self.kind.params();
        let k = soil.shear_modulus;
        let most = self.strength[0] + pressure * self.strength[1];
        let x = j / k.value();
        most * hump(Meters::new(j), k, soil.residual_ratio) * x * phi(x)
    }
}

impl Machine for Shear {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        self.time += world.settings().step.value();
        let load = (PRESSURE * PLATE * PLATE * (self.time / LOADED).min(1.0) - self.weight).max(0.0);
        let speed = if self.time > DRAWN && self.gone < FAR { SPEED } else { 0.0 };
        if let Some(pose) = world.pose(self.body) {
            let cell = CellPos::under(Meters::new(pose.position.x), Meters::new(pose.position.z));
            let soil = ground.condition(cell).soil(self.kind, Meters::new(PLATE));
            self.strength = [soil.cohesion.value(), libm::tan(soil.friction.value())];
            let rows = [
                (DVec3::X, DVec3::ZERO, speed, GUIDE),
                (DVec3::Z, DVec3::ZERO, 0.0, GUIDE),
                (DVec3::ZERO, DVec3::X, 0.0, GUIDE),
                (DVec3::ZERO, DVec3::Y, 0.0, GUIDE),
                (DVec3::ZERO, DVec3::Z, 0.0, GUIDE),
            ];
            for (row, (force, moment, rate, cap)) in self.rows.iter().skip(1).zip(rows) {
                let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
                let _ = world.set_external_row_sides(*row, &side)
                    && world.set_external_row(*row, ExternalKind::Bounded { cap, slope: 0.0, rate });
            }
        }
        // The ram pushes with the load, less what its oil takes to move, and never pulls.
        let ram =
            ExternalKind::Compliant { stiffness: 1.0, damping: OIL, position: load, least: -4.0 * load, most: 0.0 };
        let _ = world.pose(self.body).is_some_and(|pose| {
            let side = [RowSide::Body { body: self.body, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO }];
            world.set_external_row_sides(self.rows[0], &side) && world.set_external_row(self.rows[0], ram)
        });
        let _ = self.track.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.track.finish(world);
        let area = PLATE * PLATE;
        let sum = |x: f64, y: f64| x + y;
        self.pressure = self.track.track().loads().iter().map(|n| n.value()).fold(0.0, sum) / area;
        self.shear = -self.track.track().forces().iter().map(|f| f[0].value()).fold(0.0, sum) / area;
        self.gone = world.pose(self.body).map_or(self.gone, |p| p.position.x - self.from);
        if self.time > DRAWN && self.gone < FAR {
            self.steps += 1.0;
            self.mean += (self.pressure - self.mean) / self.steps;
            if due(self.time / world.settings().step.value()) {
                self.log.push([100.0 * self.gone, self.shear / 1e3]);
            }
        }
        out.extend(self.track.commits(world, ground));
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        if let Some(plate) = world.pose(self.body) {
            // Its ram stands on the belt's drum.
            stands::drawing(plate.position + DVec3::Y * (0.5 * THICK + 0.02 + DRUM), self.from, out);
        }
    }

    fn describe(&self) -> String {
        format!(
            "{} sheared {:.1} cm at {:.0} kPa: {:.1} kPa of shear, by Janosi's curve {:.1} kPa",
            self.kind.name(),
            100.0 * self.gone,
            self.pressure / 1e3,
            self.shear / 1e3,
            self.by_hand(self.pressure, self.gone.max(0.0)) / 1e3
        )
    }

    fn trace(&self) -> Option<Trace> {
        let by_hand = (0..=POINTS)
            .map(|k| FAR * f64::from(k) / f64::from(POINTS))
            .map(|j| [100.0 * j, self.by_hand(self.mean, j) / 1e3])
            .collect();
        let name = format!("{} sheared", self.kind.name());
        Some(Trace { name, axes: ["travel, cm", "shear, kPa"], measured: self.log.clone(), by_hand })
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a shear plate")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a shear plate")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.gone);
    }
}

/// A shear plate numbered `id` on flat ground of `kind` at `at` (x, z), m, to be drawn along +x.
pub(super) fn shear(world: &mut World, id: u32, kind: SoilKind, at: [f64; 2]) -> Option<Shear> {
    let centre = DVec3::new(at[0], 0.5 * THICK, at[1]);
    let steel = Material::STEEL;
    let mut block = |size: DVec3, place: DVec3| {
        world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), steel, Pose::at(place))).ok()
    };
    let body = block(DVec3::new(PLATE, THICK, PLATE), centre)?;
    // The drum its belt would run on, over it, held still by its brake.
    let over = DVec3::Y * (0.5 * (THICK + DRUM) + 0.02);
    let drum = block(DVec3::splat(DRUM), centre + over)?;
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, over, DVec3::ZERO, DVec3::Z);
    let hub = world.add_joint(body, drum, &hinge).ok()?;
    let gear =
        Gear { frame: body, heading: DVec3::X, sprocket: drum, hub, axle: DVec3::Z, radius: Meters::new(RADIUS) };
    let side = Meters::new(PLATE);
    let plate = Plate { width: side, pitch: side, grouser: Meters::new(0.0), rigid_friction: 0.5 };
    let run = Run { stations: vec![DVec3::new(0.0, -0.5 * THICK, 0.0)], length: side, plate };
    let mut track = Track::new(world, gear, &run).ok()?;
    track.set_brake(NewtonMeters::new(GUIDE));
    let track = GroundTrack::new(world, track, id).ok()?;
    let mut row = |force: DVec3, moment: DVec3| {
        let side = [RowSide::Body { body, force, point: centre, moment }];
        world.add_external_row(&side, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()
    };
    let none = DVec3::ZERO;
    let rows = [
        row(DVec3::Y, none)?,
        row(DVec3::X, none)?,
        row(DVec3::Z, none)?,
        row(none, DVec3::X)?,
        row(none, DVec3::Y)?,
        row(none, DVec3::Z)?,
    ];
    let weight = steel.density.value() * (PLATE * PLATE * THICK + DRUM * DRUM * DRUM) * GRAVITY;
    let (from, time, gone, shear, pressure, mean, steps) = (at[0], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    Some(Shear {
        kind,
        strength: [0.0; 2],
        body,
        track,
        rows,
        weight,
        from,
        time,
        gone,
        shear,
        pressure,
        mean,
        steps,
        log: Vec::new(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::Site;
    use crate::terrain::benches::ground::banded;
    use kn_physics::Settings;
    use kn_terrain::{Terrain, Weather};
    use kn_terrain_world::Strata;

    /// Every soil answers the plate with Janosi and Hanamoto's curve (Wong 2008, eqs. 2.28 and 2.29) within 8 % past the first centimetre, over
    /// which the waves its start sends into the ground die away: loam, brittle, peat, soft and four times as slow to shear, sand and gravel, which
    /// give 2 mm and throw the plate back if nothing damps it, and snow, which the plate digs itself down in as it goes.
    #[test]
    fn the_plate_reads_janosis_curve_on_every_soil() {
        for kind in SoilKind::ALL {
            let map = banded(Strata::new(&[(kind, 75_000)]), 153, Vec::new());
            let mut world = World::new(Settings::default());
            let plate = shear(&mut world, 1, kind, [4.0, 2.0]).expect("built");
            let mut site = Site::new(world, Terrain::new(map), Weather::default(), vec![Box::new(plate)]);
            for _ in 0..240 * 7 {
                site.step();
            }
            let trace = site.traces().pop().expect("a curve");
            assert!(trace.measured.last().is_some_and(|p| p[0] > 14.0), "{:?}", trace.measured.last());
            for [j, t] in trace.measured {
                let pairs = trace.by_hand.windows(2).find(|w| w[1][0] >= j).expect("on the curve");
                let along = (j - pairs[0][0]) / (pairs[1][0] - pairs[0][0]);
                let hand = pairs[0][1] + along * (pairs[1][1] - pairs[0][1]);
                assert!(j < 1.0 || (t - hand).abs() < 0.08 * hand, "{kind:?}, {j} cm: {t} against {hand} kPa");
            }
        }
    }
}
