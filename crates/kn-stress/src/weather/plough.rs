//! The weather lab's snowplough (`weather.md` §8.2, bench 3; `weather-precip.md` §2.2): a truck's body on ideal drives with a
//! blade turned aside before it (`kn_couple_terrain::Blade`), clearing a lane across a field of fresh snow, 20 mm left under
//! its shoes. The turned blade walks the snow along its face to its trailing end, where it lies as a bank by the ground's own
//! relaxation. Once the lane is open a wind blows across it from the open side and drifts it shut (`kn_couple_weather::drift`).

use kn_couple_terrain::Blade;
use kn_couple_weather::drift::{Blow, EVERY, drift};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{SoilKind, TICK};
use kn_terrain_world::{CELL, CellPos, MacroMap, SnowCover, Strata};
use kn_units::{
    Kelvin, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, MetersPerSecond, Newtons, Radians, Seconds,
};
use kn_weather_surface::drift::{Fence, carried};

/// The field: patches of 4 m along the lane and across it, and the lane's middle across it, m.
const PATCHES: [i64; 2] = [16, 5];
const MIDDLE: f64 = 8.0;
/// The fresh snow: 150 mm at 100 kg/m³.
const SNOW: f64 = 15.0;
const FRESH: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(100.0);
/// The truck's body, m: long, tall and wide; its blade's length and height, the angle it is turned aside and its rake.
const BODY: DVec3 = DVec3::new(7.0, 2.4, 2.4);
const BLADE: [f64; 2] = [3.7, 1.0];
const TURNED: f64 = 30.0;
const RAKE: f64 = 70.0;
/// The blade's edge over the ground, m, on its shoes; and its middle ahead of the body's.
const SHOES: f64 = 0.02;
const AHEAD: f64 = 4.8;
/// Its speed, m/s, how it comes up to it, s, and where its run begins and ends along the lane, m.
const SPEED: f64 = 30.0 / 3.6;
const SPIN_UP: f64 = 2.0;
const RUN: [f64; 2] = [-10.0, 62.0];
/// The wind that drifts the lane, m/s 10 m up, on a day at −10 °C, and its air (ISO 2533 at that temperature).
const WIND: f64 = 15.0;
const DAY: Kelvin = Kelvin::STANDARD_AMBIENT;
const COLD: f64 = -10.0;
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.342);
/// The ideal drives' cap, N, and the steps a beat.
const DRIVE: f64 = 1e8;
const PER_BEAT: u32 = 4;

/// How long the wind blows, min: past the lane's drifting shut.
const BLOWS: u64 = 150;
/// The hedge across the wind: how high it stands, m, how open it is, and where it stands across the field, m. A hedge is about as open as
/// the guide's best fence.
const HEDGE: [f64; 3] = [1.0, 0.45, 15.0];
/// The density a new drift lies at, kg/m³, as the drifting itself uses.
const DRIFTED: f64 = 250.0;

/// What goes on in the field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ploughing {
    /// The plough clears the lane.
    Clearing,
    /// The wind drifts it.
    Drifting,
    /// The wind has dropped.
    Shut,
}

/// The plough and its field.
pub struct Plough {
    world: World,
    terrain: Terrain,
    body: BodyId,
    blade: Blade,
    drive: ExternalRowId,
    steps: u32,
    /// Minutes of wind since the lane was opened.
    minutes: u64,
    /// The hedge across the wind at the field's far edge, and how deep its drift has been laid at each cell across the field.
    hedge: Fence,
    laid: Vec<f64>,
}

impl Plough {
    /// The truck's body, m: long, tall and wide.
    pub const BODY: DVec3 = BODY;
    /// How far ahead of the body's middle its blade's middle is, m.
    pub const AHEAD: f64 = AHEAD;
    /// Its blade's length and height, m.
    pub const BLADE: [f64; 2] = BLADE;
    /// How far its blade is turned aside, degrees.
    pub const TURNED: f64 = TURNED;
    /// The lane's middle across the field, m.
    pub const MIDDLE: f64 = MIDDLE;
    /// The wind across it, m/s 10 m up.
    pub const WIND: f64 = WIND;
    /// The hedge across the wind: how high it stands, m, how open it is, and where it stands across the field, m.
    pub const HEDGE: [f64; 3] = HEDGE;

    /// The field under fresh snow and the plough before it; none where a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let terrain = field();
        let shape = Shape::cuboid(BODY);
        let start = DVec3::new(RUN[0], 0.5 * BODY.y + 0.5, MIDDLE);
        let body = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).ok()?;
        let half = 0.5 * BLADE[0];
        let (s, c) = (libm::sin(TURNED.to_radians()), libm::cos(TURNED.to_radians()));
        let edge = |side: f64| DVec3::new(AHEAD + side * half * s, SHOES - start.y, side * half * c);
        let ends = [edge(-1.0), edge(1.0)];
        let blade =
            Blade::new(&mut world, (body, 1), ends, Radians::new(RAKE.to_radians()), Meters::new(BLADE[1])).ok()?;
        let row = |world: &mut World, force: DVec3, moment: DVec3| {
            let side = [RowSide::Body { body, force, point: start, moment }];
            world.add_external_row(&side, ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: 0.0 }).ok()
        };
        let drive = row(&mut world, DVec3::X, DVec3::ZERO)?;
        for (force, moment) in [
            (DVec3::Y, DVec3::ZERO),
            (DVec3::Z, DVec3::ZERO),
            (DVec3::ZERO, DVec3::X),
            (DVec3::ZERO, DVec3::Y),
            (DVec3::ZERO, DVec3::Z),
        ] {
            row(&mut world, force, moment)?;
        }
        let [high, open, _] = HEDGE;
        let hedge = Fence::new(Meters::new(high), open);
        let cells = usize::try_from(PATCHES[1] * 32).unwrap_or(0);
        Some(Self { world, terrain, body, blade, drive, steps: 0, minutes: 0, hedge, laid: vec![0.0; cells] })
    }

    /// Where its body's middle is along the lane, m.
    #[must_use]
    pub fn along(&self) -> f64 {
        self.world.pose(self.body).map_or(RUN[1], |p| p.position.x)
    }

    /// Whether it is still clearing the lane; the wind has it after.
    #[must_use]
    pub fn clearing(&self) -> bool {
        self.along() < RUN[1]
    }

    /// What goes on in the field.
    #[must_use]
    pub fn doing(&self) -> Ploughing {
        match (self.clearing(), self.minutes < BLOWS) {
            (true, _) => Ploughing::Clearing,
            (false, true) => Ploughing::Drifting,
            (false, false) => Ploughing::Shut,
        }
    }

    /// One 60 Hz beat: the plough's four steps, or, once the lane is open, a minute of the wind while it blows.
    pub fn beat(&mut self) {
        if self.doing() == Ploughing::Shut {
            return;
        }
        if !self.clearing() {
            let blow = Blow {
                wind: [MetersPerSecond::new(0.0), MetersPerSecond::new(WIND)],
                air: Kelvin::from_celsius(COLD).unwrap_or(DAY),
                density: AIR,
                upwind: true,
            };
            drift(&mut self.terrain, &blow, EVERY, self.minutes);
            self.hedges(blow.wind[1], blow.air);
            self.minutes += 1;
            return;
        }
        let h = self.world.settings().step.value();
        for _ in 0..PER_BEAT {
            let speed = SPEED * (f64::from(self.steps) * h / SPIN_UP).min(1.0);
            let kind = ExternalKind::Bounded { cap: DRIVE, slope: 0.0, rate: speed };
            let _ = self.world.set_external_row(self.drive, kind);
            let _ = self.blade.prepare(&mut self.world, self.terrain.world());
            self.world.step();
            let commits = self.blade.commits(&self.world, self.terrain.world());
            let _ = self.terrain.step(commits, &Weather::default(), Seconds::new(h));
            for (_, mut soil) in self.terrain.take_cut() {
                let _ = self.blade.fill(&mut soil);
            }
            self.steps += 1;
        }
    }

    /// A minute of the wind at the hedge: what it carries off the field piles against it, and the drift it holds is laid on the ground, each
    /// cell by how much deeper it now lies than when it was last laid, in whole millimetres. The snow comes from the open country upwind, which is where the
    /// wind's own load comes from.
    fn hedges(&mut self, wind: MetersPerSecond, air: Kelvin) {
        let brought = carried(wind, air, AIR, EVERY).value() / DRIFTED;
        let _ = self.hedge.traps(brought);
        let [_, _, across] = HEDGE;
        let hedge = &self.hedge;
        let deep = |z: f64| {
            let back = z - across;
            if back >= 0.0 { hedge.behind(Meters::new(back)) } else { hedge.ahead(Meters::new(-back)) }
        };
        let middle = |j: usize| (f64::from(u32::try_from(j).unwrap_or(0)) + 0.5) * CELL.value();
        let depth_at = |z: f64| deep(z).value();
        // The ground keeps its snow in whole millimetres, so a cell is only deepened when the drift has grown by one.
        let grows: Vec<f64> = (0..self.laid.len())
            .map(|j| {
                let more = depth_at(middle(j)) - self.laid.get(j).copied().unwrap_or(0.0);
                1e-3 * det_max(libm::floor(more * 1e3), 0.0)
            })
            .collect();
        for (j, grew) in grows.iter().enumerate() {
            if let Some(laid) = self.laid.get_mut(j) {
                *laid += grew;
            }
        }
        let first = CellPos::under(Meters::new(0.0), Meters::new(0.0)).z;
        self.terrain.lay_weather(|key, patch| {
            let o = key.origin();
            for (x, z) in (0..32).flat_map(|x| (0..32).map(move |z| (x, z))) {
                let cell = CellPos::new(o.x + x, o.z + z);
                let j = usize::try_from(cell.z - first).unwrap_or(usize::MAX);
                let Some(grew) = grows.get(j).copied().filter(|grew| *grew > 0.0) else { continue };
                let was = patch.snow(cell).unwrap_or_default();
                let mass = was.mass().value() + grew * DRIFTED;
                let depth = was.depth().value() + grew;
                let cover = SnowCover::new(
                    KilogramsPerSquareMeter::new(mass),
                    KilogramsPerCubicMeter::new(mass / det_max(depth, 1e-6)),
                );
                patch.set_snow(cell, cover);
            }
        });
    }

    /// How full the hedge's drift is, from 0 to 1, and how deep it lies against the hedge, m.
    #[must_use]
    pub fn hedge(&self) -> (f64, Meters) {
        (self.hedge.filled(), self.hedge.behind(Meters::new(0.0)))
    }

    /// What holds the plough back: the row's force of its blade's last step.
    #[must_use]
    pub fn draft(&self) -> Newtons {
        self.blade.cutter().draft(&self.world)
    }

    /// The minutes of wind the lane has had.
    #[must_use]
    pub const fn minutes(&self) -> u64 {
        self.minutes
    }

    /// The snow cover and the thrown snow at a place along the lane and across it: how deep each lies.
    #[must_use]
    pub fn snow(&self, along: Meters, across: Meters) -> [Meters; 2] {
        let cell = CellPos::under(along, across);
        let ground = self.terrain.world();
        [ground.snow(cell).depth(), Meters::new(ground.surface(cell))]
    }

    /// The field's length along the lane and its width, m.
    #[must_use]
    pub fn size() -> [f64; 2] {
        PATCHES.map(|n| 4.0 * f64::from(i32::try_from(n).unwrap_or(0)))
    }

    /// How deep the snow cover lies in the lane, m: its mean over the 3 m of its middle and the middle half of its length.
    #[must_use]
    pub fn lane(&self) -> f64 {
        let half = 0.4 * BLADE[0];
        let cell = |z: f64| CellPos::under(Meters::new(0.0), Meters::new(z)).z;
        let (from, to) = (PATCHES[0] * 8, PATCHES[0] * 24);
        let across = cell(MIDDLE - half)..=cell(MIDDLE + half);
        let cells = (from..to).flat_map(|x| across.clone().map(move |z| CellPos::new(x, z)));
        let (mut sum, mut n) = (0.0, 0.0);
        for c in cells {
            sum += self.terrain.world().snow(c).depth().value();
            n += 1.0;
        }
        sum / n
    }

    /// The snow on the field: under the weather's cover and thrown up loose, kg.
    #[must_use]
    pub fn mass(&self) -> [f64; 2] {
        let area = CELL.value() * CELL.value();
        let cells = (0..PATCHES[0] * 32).flat_map(|x| (0..PATCHES[1] * 32).map(move |z| CellPos::new(x, z)));
        let cover = cells.map(|c| self.terrain.world().snow(c).mass().value() * area).sum();
        let ticks = self.terrain.world().total().ticks(SoilKind::Snow);
        [cover, TICK.value() * f64::from(u32::try_from(ticks / 1_000).unwrap_or(u32::MAX)) * 1e3]
    }
}

/// The greater of two, so that no cell is ever asked to lose snow.
fn det_max(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// A field of rock, as hard as a road, under fresh snow.
fn field() -> Terrain {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[])));
    let patches = (0..PATCHES[0]).flat_map(|x| (0..PATCHES[1]).map(move |z| CellPos::new(32 * x + 16, 32 * z + 16)));
    let commits = (0u32..).zip(patches).map(|(sub, cell)| Commit { body: 0, sub, edit: Edit::Bank { cell, units: 0 } });
    let _ = terrain.step(commits.collect(), &Weather::default(), Settings::default().step);
    let fresh = SnowCover::new(KilogramsPerSquareMeter::new(SNOW), FRESH);
    terrain.lay_weather(|key, patch| {
        let o = key.origin();
        for (x, z) in (0..32).flat_map(|x| (0..32).map(move |z| (x, z))) {
            patch.set_snow(CellPos::new(o.x + x, o.z + z), fresh);
        }
    });
    terrain
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The blade leaves its 20 mm and a bank at its trailing end, and every gram it took off lies loose. Then 15 m/s at −10 °C
    /// brings 18.73 g/(m·s) (`kn_weather_surface::drift`, in air of 1.342 kg/m³) across the lane: in an hour 67.4 kg a metre at
    /// 250 kg/m³ over the 3 m of it that are read, 90 mm.
    #[test]
    fn a_ploughed_lane_drifts_shut() {
        let mut plough = Plough::new().unwrap();
        let before: f64 = plough.mass().iter().sum();
        while plough.clearing() {
            plough.beat();
        }
        let [cover, loose] = plough.mass();
        assert!((cover + loose - before).abs() < 0.01 && loose > 2_500.0, "{cover} and {loose} kg of {before}");
        assert!((plough.lane() - 0.020).abs() < 1e-9, "{}", plough.lane());
        let bank = (40..56).map(|n| plough.snow(Meters::new(32.0), Meters::new(0.125 * f64::from(n))));
        let bank = bank.map(|[cover, thrown]| cover.value() + thrown.value()).fold(0.0, f64::max);
        assert!((0.3..0.8).contains(&bank), "{bank}");
        let after = |plough: &mut Plough, minutes: u64| {
            while plough.minutes() < minutes {
                plough.beat();
            }
            plough.lane()
        };
        let (first, second) = (after(&mut plough, 30), after(&mut plough, 90));
        assert!(((second - first) / 0.090 - 1.0).abs() < 0.05, "{first} then {second}");
        // The hedge at the field's far edge has caught what the wind took off the field: 15 m/s at −10 °C brings 18.73 g/(m·s), so in
        // 90 minutes 101 kg a metre, 0.40 m³ of drift at 250 kg/m³, which is a thirtieth of the 9.1 m³ a metre that a hedge a metre high
        // holds. Its drift lies deepest against the hedge and tails off both ways, and upwind it stops short of the lane.
        let (filled, deep) = plough.hedge();
        let at = |z: f64| plough.snow(Meters::new(32.0), Meters::new(z))[0].value();
        let band: Vec<String> =
            [14.9, 14.0, 13.0, 12.0, 11.0, 10.0, 9.0, 8.0].iter().map(|z| format!("{z}: {:.3}", at(*z))).collect();
        println!("{filled:.3} filled, {:.3} m deep at it; across the field {}", deep.value(), band.join(", "));
        assert!((filled - 0.044).abs() < 0.005 && (deep.value() - 0.048).abs() < 0.005);
        assert!(at(14.9) > at(13.0) && at(13.0) > at(11.0) && at(11.0) >= at(10.0));
        // Its drift is spent by 11 m across, 1.2 m short of the lane's near edge, so the lane fills at the wind's own rate, as above.
        assert!((at(10.0) - SNOW / FRESH.value()).abs() < 0.01, "{}", at(10.0));
    }
}
