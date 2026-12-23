//! A spruce pulled over by a winch, as foresters try what holds a tree up (`terrain.md` §3.9): the line pulls a third of the way up its stem, a little harder every second, until its roots
//! let go. Its root plate comes up with 1.8 m³ of loam and clay and leaves a hole, and stands on its edge beside it with the tree lying behind.

use kn_couple_terrain::{Rest, Uprooted};
use kn_couple_tree::{Air, How, Planted, Tree};
use kn_math::DVec3;
use kn_physics::{Shape, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::World as Ground;
use kn_tree::{Bed, Species, Stem};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons};

use super::super::Machine;
use crate::Hasher;
use crate::save::part;
use crate::seen::{Moving, Rod};

/// Its plate's number in the terrain's commits: no tool's.
const ID: u32 = 901;
/// The spruce, m at breast height and tall, and how deep it roots.
const SIZE: [f64; 2] = [0.30, 16.0];
const DEEP: Meters = Meters::new(0.6);
/// How far up it the line is made fast, m, and where its winch stands from its foot, m.
const FAST: f64 = 5.0;
const WINCH: DVec3 = DVec3::new(3.0, 0.4, -24.0);
/// How fast its pull rises, N/s, from when, s. Once the tree comes the line goes slack.
const RISES: f64 = 1_500.0;
const FROM: f64 = 2.0;
/// Bark on soil.
const BARK: f64 = 0.5;
/// Spring air, kg/m³.
const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.2);

/// The tree, its plate and the winch.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Pulled {
    tree: Tree,
    plate: Uprooted,
    /// Its stem on the ground once it is down.
    lies: Option<Rest>,
    /// The line's pull now and the most it has been, N.
    pull: f64,
    most: f64,
    steps: u32,
}

impl Pulled {
    /// The tree standing at `foot`.
    pub(super) fn new(foot: DVec3) -> Self {
        let stem = Stem::new(Species::Spruce, Meters::new(SIZE[0]), Meters::new(SIZE[1]));
        let planted = Planted { stem, bed: Bed::Mineral, deep: DEEP, soaked: 0.0, foot };
        let bowl = planted.plate();
        let plate = Uprooted::new(ID, foot, bowl.reach, bowl.deep);
        Self { tree: Tree::new(planted), plate, lies: None, pull: 0.0, most: 0.0, steps: 0 }
    }

    /// The line's two ends: at the winch, and where it is made fast.
    fn line(&self, world: &World) -> [DVec3; 2] {
        let foot = self.tree.planted.foot;
        [foot + WINCH, self.tree.up(world, Meters::new(FAST)).unwrap_or(foot + DVec3::Y * FAST)]
    }

    /// The plate's soil and how deep its hole is, for a test.
    #[cfg(test)]
    pub(super) const fn plate(&self) -> &Uprooted {
        &self.plate
    }
}

impl Machine for Pulled {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let time = f64::from(self.steps) * world.settings().step.value();
        self.steps += 1;
        self.pull = if self.tree.turns_out() { 0.0 } else { RISES * (time - FROM).max(0.0) };
        self.most = self.most.max(self.pull);
        if self.pull > 0.0 {
            let [winch, fast] = self.line(world);
            let way = (winch - fast).normalize_or_zero();
            let _ = self.tree.haul(world, Meters::new(FAST), way * self.pull);
        }
        let _ = self.tree.before(world, &[], &Air { density: AIR, wind: &|_| DVec3::ZERO });
        let _ = self.plate.prepare(world, ground);
        if let Some(rest) = &mut self.lies {
            let _ = rest.prepare(world, ground);
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        let went = self.tree.after(world);
        if self.tree.turns_out() {
            out.extend(self.plate.tear(ground));
        }
        if let (Some(_), Some(down)) = (went, self.tree.down()) {
            let middle = Shape::Sphere { radius: self.tree.planted.stem.width(Meters::new(FAST)) * 0.5 };
            self.lies = Rest::new(down.log, middle, BARK);
            if matches!(down.how, How::Uprooted) {
                let _ = self.plate.hang(world, down.log, down.axes);
            }
        }
    }

    fn fill(&mut self, _: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.plate.id() && self.plate.fill(soil)
    }

    fn carried(&self) -> Ledger {
        *self.plate.soil()
    }

    fn describe(&self) -> String {
        let [pull, most] = [self.pull, self.most].map(|n| Newtons::new(n).value() / 1e3);
        let soil = self.plate.soil().mass().value() / 1e3;
        match self.tree.down().map(|d| d.how) {
            None if self.plate.torn() => {
                format!("A spruce goes over: its roots let go at a pull of {most:.0} kN and lift {soil:.1} t of soil")
            }
            None if pull > 0.0 => format!("A winch pulls at a spruce with {pull:.1} kN"),
            None => "A winch is made fast to a spruce".to_owned(),
            Some(How::Uprooted) => {
                format!("A spruce lies uprooted, pulled out by {most:.0} kN, {soil:.1} t of soil on its roots")
            }
            Some(_) => format!("A spruce broke at a pull of {most:.0} kN"),
        }
    }

    fn show(&self, world: &World, out: &mut Moving) {
        let [winch, fast] = self.line(world);
        out.rods.push((Rod::Line, [winch, fast], 0.02));
        out.trees.push(
            self.tree
                .seen(world)
                .into_iter()
                .filter(|(look, ..)| look.is_crown() || self.tree.body().is_none())
                .collect(),
        );
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a tree being pulled over")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a tree being pulled over")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.pull);
        h.f64(self.most);
    }
}

#[cfg(test)]
mod tests {
    use kn_physics::Settings;
    use kn_terrain::{Terrain, Weather};

    use super::super::super::{Site, trench};
    use super::*;

    /// The tree alone. By hand its roots hold 149 N·m a kilogram of stem, and the line pulls at 4.85 m over its ball, less a little for its slope: it goes at that, with its own weight's help.
    /// It comes down with a bowl of soil, half an ellipsoid of 1.47 by 0.6 m, 2.7 m³, on its roots; the ground has a hole as deep as they went; every tick is there; and the plate stands on
    /// its edge with the butt over the ground.
    #[test]
    fn a_winch_turns_a_spruce_out_with_its_soil() {
        let build = || {
            let world = World::new(Settings::default());
            let tree = Pulled::new(DVec3::ZERO);
            (
                Site::new(world, Terrain::new(trench::ground()), Weather::default(), vec![Box::new(tree)]),
                Pulled::new(DVec3::ZERO),
            )
        };
        let (mut site, planted) = build();
        let mut frames = 0;
        while !site.describe()[0].contains("lies uprooted") && frames < 60 * 90 {
            let _ = site.frame();
            frames += 1;
        }
        println!("{} after {frames} frames", site.describe()[0]);
        for _ in 0..60 * 6 {
            let _ = site.frame();
        }
        let mut now = Pulled::new(DVec3::ZERO);
        let saved = {
            let mut twin = build().0;
            twin.load(&site.save().unwrap()).unwrap();
            assert_eq!(site.hash(), twin.hash());
            for _ in 0..10 {
                let _ = (site.frame(), twin.frame());
            }
            assert_eq!(site.hash(), twin.hash());
            site.states().remove(0)
        };
        now.load_state(&saved).unwrap();
        let bowl = planted.tree.planted.plate();
        let (body, size) = now.plate().body().unwrap();
        let (pose, (v, _)) = (site.world.pose(body).unwrap(), site.world.velocity(body).unwrap());
        let mass = now.plate().soil().mass().value();
        let hole = now.plate().hole(site.terrain().world());
        println!(
            "{mass:.0} kg in {:.2} m³, {:.0} N the most; the plate {size:.2} at {:.2}, its stem {:.2} up, {:.3} m/s; the hole {hole:.3} m",
            bowl.volume().value(),
            now.most,
            pose.position,
            (pose.rotation * DVec3::X).y,
            v.length()
        );
        assert!(site.balanced() && site.world.faults() == 0);
        assert!((mass / (1_500.0 * bowl.volume().value()) - 1.0).abs() < 0.2, "{mass}");
        assert!((hole / DEEP.value() - 1.0).abs() < 0.1, "{hole}");
        let roots = planted.tree.anchorage.roots.most.value();
        assert!((0.6..1.05).contains(&(now.most * 4.85 / roots)), "{} of {roots}", now.most * 4.85);
        assert!((pose.rotation * DVec3::X).y.abs() < 0.35 && pose.position.y > 0.4 * size.y && v.length() < 0.05);
    }
}
