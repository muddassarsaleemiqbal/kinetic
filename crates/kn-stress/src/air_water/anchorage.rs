//! Two workboats at anchor in 8 m of water as a gale gets up (`docs/catalogue/marine.md`, `anchor`): each lies to 25 kg of fluke anchor and 8 mm chain on
//! sand ([`kn_hydro::mooring`]), one on three times the depth of it and one on seven. The first drags away; `act` pays its chain out.

use kn_couple_air_water::Swell;
use kn_hydro::{Holds, Kind, Mooring, Seabed, Tackle};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_units::{Kilograms, Meters, Seconds};

use super::boat::{Boat, Class};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};

/// The water's depth, m, and how far the boats lie apart.
const DEPTH: f64 = 8.0;
const APART: f64 = 24.0;
/// Their tackle: 25 kg and 8 mm.
const TACKLE: Tackle = Tackle { anchor: (Kind::Fluke, Kilograms::new(25.0)), bar: Meters::new(0.008) };
/// What each has out, m, and what an act pays out.
const PAID: [f64; 2] = [26.0, 63.0];
const PAYS: f64 = 10.0;
/// The gale, m/s, how long it takes to get up, s, and its gusts' share and period, s.
const GALE: [f64; 4] = [18.0, 40.0, 0.2, 11.0];
/// A workboat's windage from ahead and abeam, m² of plate, and its middle from her own, m: her wheelhouse is forward.
const WINDAGE: [f64; 2] = [6.0, 17.0];
const WHEELHOUSE: DVec3 = DVec3::new(0.7, 1.1, 0.0);
/// Where her chain comes aboard, from her middle, m.
const BOW: DVec3 = DVec3::new(5.6, 0.7, 0.0);
/// Air's density, kg/m³.
const AIR: f64 = 1.225;
/// How many boxes a chain is drawn as.
const LINKS: u32 = 12;

/// The anchorage.
pub struct Anchorage {
    scene: Scene,
    moored: Vec<(Boat, Mooring, Option<Holds>)>,
    clock: u32,
}

/// How a boat lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lies {
    /// What her chain and anchor do.
    pub holds: Holds,
    /// What she has out, m, and how far her anchor has dragged, m.
    pub out: [f64; 2],
}

impl Default for Anchorage {
    fn default() -> Self {
        Self::new()
    }
}

impl Anchorage {
    /// Both just come to anchor, head to a wind from ahead.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let moored = PAID
            .into_iter()
            .zip([0.5, -0.5])
            .filter_map(|(paid, side)| {
                let at = DVec3::Z * (side * APART);
                let mut boat = Boat::launch(world, Class::Workboat, at, 0.0, false).ok()?;
                boat.drives.clear();
                let ahead = det::sqrt(paid * paid - (DEPTH + 1.0) * (DEPTH + 1.0)) - 2.0;
                let bed = at + DVec3::new(BOW.x + ahead, -DEPTH, 0.0);
                Some((boat, Mooring::drop(TACKLE, Meters::new(paid), (Seabed::Sand, bed)), None))
            })
            .collect();
        Self { scene, moored, clock: 0 }
    }

    /// Pays out more chain on the first, up to what the second has; past that both come to anchor afresh.
    pub fn act(&mut self) {
        let [_, most] = PAID;
        match self.moored.first_mut() {
            Some((_, mooring, _)) if mooring.paid.value() < most => {
                mooring.paid = Meters::new((mooring.paid.value() + PAYS).min(most));
            }
            _ => *self = Self::new(),
        }
    }

    /// The wind now, m/s, from ahead.
    #[must_use]
    pub fn wind(&self) -> f64 {
        let [gale, rises, gusts, period] = GALE;
        let now = f64::from(self.clock) / f64::from(STEPS);
        gale * (now / rises).min(1.0) * (1.0 + gusts * det::sin(core::f64::consts::TAU * now / period))
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        for _ in 0..PER_FRAME {
            let wind = DVec3::X * -self.wind();
            let world = self.scene.world_mut();
            for (boat, mooring, holds) in &mut self.moored {
                let _ = boat.load(world, &|_| Meters::new(0.0), Swell::CALM, dt);
                let body = boat.body();
                let (Some(pose), Some((v, _))) = (world.pose(body), world.velocity(body)) else { continue };
                let past = pose.rotation.inverse() * (wind - v);
                let [ahead, abeam] = WINDAGE;
                let blows = DVec3::new(ahead * past.x.abs() * past.x, 0.0, abeam * past.z.abs() * past.z);
                let from = pose.position + pose.rotation * WHEELHOUSE;
                world.apply_force(body, pose.rotation * blows * (0.5 * AIR), from);
                let bow = pose.position + pose.rotation * BOW;
                let held = mooring.step(bow, dt);
                world.apply_force(body, held.force, bow);
                *holds = Some(held);
            }
            let _ = self.scene.step();
            self.clock += 1;
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Whether `body` is one of the boats, whose shells are drawn for them.
    #[must_use]
    pub fn is_boat(&self, body: BodyId) -> bool {
        self.moored.iter().any(|(boat, ..)| boat.body() == body)
    }

    /// Their hulls' shells where they are, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.moored.iter().flat_map(|(boat, ..)| boat.faces(self.world())).collect()
    }

    /// How each lies, the short chain's first.
    pub fn lies(&self) -> impl Iterator<Item = Lies> + '_ {
        self.moored.iter().filter_map(|(_, mooring, holds)| {
            Some(Lies { holds: (*holds)?, out: [mooring.paid.value(), mooring.dragged().value()] })
        })
    }

    /// The anchors and their chains, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        for (boat, mooring, holds) in &self.moored {
            out.push((DVec3::new(0.6, 0.15, 0.7), Pose::at(mooring.anchor)));
            let (Some(pose), Some(holds)) = (self.world().pose(boat.body()), holds) else { continue };
            if mooring.parted() {
                continue;
            }
            let bow = pose.position + pose.rotation * BOW;
            let mut last = mooring.anchor;
            for i in 1..=LINKS {
                let next = holds.chain.along_it(mooring, bow, f64::from(i) / f64::from(LINKS));
                let way = next - last;
                let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
                out.push((DVec3::new(way.length(), 0.06, 0.06), Pose::new(0.5 * (last + next), turn)));
                last = next;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::Anchorage;

    /// The gale up, the boat on three times the depth has dragged off and goes on dragging; the one on seven has dug in and holds. Given as much chain the first brings up too.
    #[test]
    fn the_short_chain_drags() {
        let mut bay = Anchorage::new();
        let run = |bay: &mut Anchorage, seconds: u32| {
            for _ in 0..60 * seconds {
                bay.frame();
            }
            let lies: Vec<_> = bay.lies().collect();
            println!("{:.1} m/s: {lies:.2?}", bay.wind());
            lies.iter().map(|l| l.out[1]).collect::<Vec<f64>>()
        };
        let early = run(&mut bay, 90);
        let late = run(&mut bay, 60);
        assert!(late[0] > early[0] + 5.0 && late[1] < 6.0 && late[1] - early[1] < 1.0, "{early:?} then {late:?}");
        for _ in 0..4 {
            bay.act();
        }
        let _ = run(&mut bay, 40);
        let brought_up = run(&mut bay, 30);
        let held = run(&mut bay, 30);
        assert!(held[0] - brought_up[0] < 0.5, "{brought_up:?} then {held:?}");
    }
}
