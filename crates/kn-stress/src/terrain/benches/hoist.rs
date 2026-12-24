//! Bench 10's tippers (`terrain.md` §6.5): two lorry beds 5 m long on a hinge at the tail, each raised at its front by a four-stage ram on a pump
//! that the lorry's engine turns ([`kn_net::fluid::Telescopic`]), with the lorry's frame for a stand.
//!
//! 15 t of dry sand lets go of the steel at 20° and is out before the ram is half way. 27 t of sticky clay go up on a pump whose relief valve is worn: each
//! stage of the ram needs more pressure for them than the one before, and the second more than that valve gives. The bed stands there until its
//! driver lets it down again.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::World as Ground;

use super::super::Machine;
use crate::Hasher;
use crate::save::part;
use crate::seen::{Moving, Piece};
use crate::tipper::{BED, Bed, HINGE, Laden, Lever};

/// What each carries, its soil and how much, kg; and what its relief valve opens at, bar: the second's is worn.
const CARRY: [(&str, SoilKind, f64, f64); 2] = [
    ("15 t of dry sand", SoilKind::Sand, 15_000.0, 150.0),
    ("27 t of sticky clay and a worn relief valve", SoilKind::Clay, 27_000.0, 80.0),
];
/// How many there are.
pub(super) const COUNT: u32 = 2;
/// The driver starts after this, s; gives a ram that stands still this long up; and holds a bed that is up this long.
const STARTS: f64 = 1.0;
const PATIENCE: f64 = 3.0;

/// A bed on its ram.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Hoist {
    label: String,
    bed: Bed,
    /// Where its hinge is, m.
    hinge: DVec3,
    lever: Lever,
    time: f64,
    /// How long it has stood still, s, and the steepest it has been, rad.
    stood: f64,
    most: f64,
    /// The angle its load let go at, rad.
    ran: Option<f64>,
}

/// Tipper `i`, its tail to the east, its hinge over `at`.
pub(super) fn hoist(world: &mut World, i: u32, at: DVec3) -> Option<Hoist> {
    let (label, kind, mass, relief) = CARRY.into_iter().zip(0..).find_map(|(c, k)| (k == i).then_some(c))?;
    let [long, ..] = BED;
    let hinge = at + DVec3::Y * HINGE;
    let group = 40 + i;
    let frame = Shape::cuboid(DVec3::new(long + 0.4, 0.25, 0.9));
    let place = Pose::at(hinge + DVec3::new(-0.5 * long, -0.35, 0.0));
    let frame = world.add_body(&BodyDesc::fixed(frame, Material::STEEL, place)).ok()?;
    world.set_group(frame, group);
    let laden = Laden { kind, mass, id: 990 + i, relief };
    let bed = Bed::new(world, (frame, group), Pose::new(hinge, DQuat::IDENTITY), laden)?;
    let (time, stood, most) = (0.0, 0.0, 0.0);
    Some(Hoist { label: label.to_owned(), bed, hinge, lever: Lever::Hold, time, stood, most, ran: None })
}

impl Hoist {
    /// How steep the bed stands and the most it has, degrees, and the angle its load let go at.
    #[cfg(test)]
    pub(super) fn tilted(&self, world: &World) -> ([f64; 2], Option<f64>) {
        ([self.bed.motion(world).0, self.most].map(f64::to_degrees), self.ran.map(f64::to_degrees))
    }

    /// Works the lever: up until the bed is at its stay or the ram has stood still for a while, then down again if it still carries.
    fn drives(&mut self, (angle, rate): (f64, f64), dt: f64) {
        self.stood = if rate.abs() < 2e-3 { self.stood + dt } else { 0.0 };
        self.lever = match self.lever {
            Lever::Hold if self.most <= 0.0 && self.time > STARTS => {
                self.stood = 0.0;
                Lever::Up
            }
            Lever::Up if self.stood > PATIENCE && self.time > STARTS + PATIENCE => Lever::Down,
            Lever::Down if angle < 1e-3 && self.stood > PATIENCE => Lever::Hold,
            same => same,
        };
        self.most = if self.lever == Lever::Hold { self.most } else { self.most.max(angle).max(1e-6) };
    }
}

impl Machine for Hoist {
    fn prepare(&mut self, world: &mut World, _ground: &Ground) {
        let dt = world.settings().step.value();
        let motion = self.bed.motion(world);
        self.time += dt;
        self.drives(motion, dt);
        self.bed.prepare(world, self.lever);
        if self.ran.is_none() && self.bed.load.sliding() {
            self.ran = Some(motion.0);
        }
    }

    fn commits(&mut self, world: &mut World, _ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.bed.finish(world));
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        *self.bed.load.soil()
    }

    fn describe(&self) -> String {
        let (bar, stage, out) = self.bed.ram();
        let does = match self.lever {
            Lever::Up if self.stood > 0.5 && self.time > STARTS + 0.5 => "stands, its relief valve blowing",
            Lever::Up => "going up",
            Lever::Hold => "at rest",
            Lever::Down => "being let down",
        };
        let ran = self
            .ran
            .map_or_else(|| "still lies on the bed".to_owned(), |a| format!("let go at {:.0}°", a.to_degrees()));
        format!(
            "tipper with {}: {does}, {:.0}° at most, ram {out:.2} m out on stage {stage} at {bar:.0} bar; the load {ran}, {:.1} t left",
            self.label,
            self.most.to_degrees(),
            self.bed.load.soil().mass().value() / 1e3
        )
    }

    fn show(&self, world: &World, out: &mut Moving) {
        // Its frame on four legs, and its ram, whose eye goes where the bed takes it.
        for (x, z) in [(-0.4, -0.36), (-0.4, 0.36), (-4.6, -0.36), (-4.6, 0.36)] {
            let leg = DVec3::new(0.12, HINGE - 0.4, 0.12);
            let at = self.hinge + DVec3::new(x, 0.5 * leg.y - HINGE - 0.02, z);
            out.pieces.push((Piece::Steel, leg, Pose::at(at)));
        }
        let ([foot, eye], shut, plungers) = self.bed.seen(world);
        let place = |[ahead, up]: [f64; 2]| self.hinge + DVec3::new(-ahead, up, 0.0);
        out.telescopic([place(foot), place(eye)], shut, plungers);
        if let (Some((middle, turn, size)), Some(bed)) = (self.bed.load.lies(), world.pose(self.bed.body())) {
            // A little into its floor and clear of its sides.
            let size = DVec3::new(size.x - 0.03, size.y + 0.02, size.z - 0.04);
            let soil = self.bed.load.soil();
            let kind = SoilKind::ALL.into_iter().max_by_key(|&k| soil.ticks(k)).unwrap_or(SoilKind::Clay);
            out.pieces.push((Piece::Soil(kind), size, bed.compose(&Pose::new(middle, turn))));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self, self.bed.oil()?), "a tipper")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (mut read, oil): (Self, Vec<u8>) = part::read(bytes, "a tipper")?;
        read.bed.refill(&mut self.bed, &oil)?;
        *self = read;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.bed.ram().0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_physics::Settings;

    /// By hand, the bed level: 15 t of sand in the middle of 5 m and its own 1.6 t turn it by some 407 kN·m, the ram 5.05 m out takes 80 kN, and its widest
    /// plunger 0.0201 m², 40 bar. At 107 l/min the four stages go at 89, 121, 172 and 251 mm/s. The sand lets go at its 20° on steel. The clay's 27 t
    /// take 72 bar on the first stage and a third more on the second, which is past a relief worn to 80: the ram stands where that begins, 0.95 m out.
    #[test]
    fn a_ram_goes_out_in_stages_and_stands_under_too_much() {
        let run = |i: u32| {
            let mut world = World::new(Settings::default());
            let mut h = hoist(&mut world, i, DVec3::ZERO).unwrap();
            let ground = Ground::new(kn_terrain_world::MacroMap::flat(
                0,
                kn_terrain_world::Strata::new(&[(SoilKind::Loam, 75_000)]),
            ));
            let (mut speeds, mut bars, mut last) = ([(); 5].map(|()| Vec::new()), [0.0_f64; 5], 0.0);
            for k in 0..(60 * 240) {
                h.prepare(&mut world, &ground);
                world.step();
                h.commits(&mut world, &ground, &mut Vec::new());
                let (bar, stage, out) = h.bed.ram();
                if k % 24 == 0 {
                    if h.lever == Lever::Up {
                        if out - last > 1e-3 {
                            speeds[stage].push((out - last) * 10.0);
                        }
                        bars[stage] = bars[stage].max(bar);
                    }
                    last = out;
                }
                if k % 720 == 0 {
                    println!("{:5.1} s {:?} {:.1?}: {}", h.time, h.lever, h.tilted(&world), h.describe());
                }
            }
            let speeds = speeds.map(|mut s| {
                s.sort_by(f64::total_cmp);
                s.get(s.len() / 2).copied().unwrap_or(0.0)
            });
            println!("speeds {speeds:.3?}, bars {bars:.0?}");
            (h.tilted(&world), h.bed.load.soil().mass().value(), speeds, bars)
        };
        let (([now, most], ran), left, speeds, bars) = run(0);
        assert!(now < 0.5 && most > 44.9 && left < 1.0);
        assert!((ran.unwrap() - 20.0).abs() < 1.0 && (bars[1] / 40.0 - 1.0).abs() < 0.12, "{ran:?} {bars:?}");
        for (got, by_hand) in speeds.iter().skip(1).zip([0.089, 0.121, 0.172, 0.251]) {
            assert!((got / by_hand - 1.0).abs() < 0.1, "{got} for {by_hand}");
        }
        let (([now, most], ran), left, _, bars) = run(1);
        assert!(now < 0.5 && ran.is_none() && (left / 27e3 - 1.0).abs() < 1e-3, "{now} {ran:?} {left}");
        assert!(
            (10.0..12.0).contains(&most) && (bars[1] / 72.0 - 1.0).abs() < 0.1 && bars[2] > 80.0,
            "{most} {bars:?}"
        );
    }
}
