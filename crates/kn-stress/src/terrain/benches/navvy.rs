//! Somebody digs a hole with a long-handled shovel, on their feet beside it (`person-motion-interaction.md` §3.4; decisions §1217).
//!
//! The shovel stands in the bank where the last one left it. They take it by both hands, lever it down until the soil breaks out, lift it, turn and throw it to their left, come back, set the
//! edge in the next place and push it in with their arms and a boot on its tread. All of it goes through their hands, their trunk and their feet: they lean as the load needs, and stand on a
//! plank, as one does beside a hole. What a boot puts on the tread is taken off their feet.

use kn_couple_person::Person;
use kn_couple_person::wield::{Stroke, Wield};
use kn_couple_terrain::Shovel;
use kn_math::{DQuat, DVec3, det};
use kn_person::body::{Build, Layout};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, MacroMap, Strata, UNIT, World as Ground};
use kn_units::Meters;

use super::super::{Machine, Site};
use super::spade::{BLADE, ORIGIN, WIDE, made};
use crate::Hasher;
use crate::save::part;

#[cfg(test)]
mod tests;

/// How far ahead of their middle the ground is left bare for the blade, m, and how far back the firm ground runs.
const BARE: f64 = 0.70;
const STANDS: f64 = 2.5;
/// How far the boards lie over the soil's own plane, and the firm ground under it, m: enough that no two surfaces
/// there are in one plane, and little enough to stand on as before (§676).
const CLEARS: f64 = 0.004;
/// How many units of depth a metre of soil is, as the terrain counts them.
const PER_METER: i64 = 25_000;
/// The shovel's number in the terrain's commits.
const ID: u32 = 951;
/// The grip and where the lower hand holds, m from the edge, and how far beside their middle the shaft is, on their right, m.
const GRIP: f64 = 1.35;
const LOWER: f64 = 1.0;
const ASIDE: f64 = 0.05;
/// What a boot puts on the tread at most, N: a part of a person's weight, the other foot staying where it is.
const BOOT: f64 = 130.0;
/// The stroke's legs, s: levered, lifted, turned and thrown, back, down to the next place, in.
const LEGS: [f64; 6] = [1.2, 1.4, 1.2, 2.2, 1.2, 2.0];
/// How steep the blade goes in, how flat it is levered, and how flat it is carried, rad.
const STEEP: f64 = core::f64::consts::FRAC_PI_3;
const FLAT: f64 = 0.8;
const CARRIED: f64 = 0.45;
/// How far ahead of them the edge is as it is carried, m, how high over the plank, and how far round they throw it, rad.
const FAR: f64 = 1.25;
const HIGH: f64 = 0.35;
const THROWN: f64 = 0.8;
/// What the shovel weighs, kg, and how far its middle is from its edge, m, by its own body's.
const WEIGHS: (f64, f64) = (2.2, 0.48);
/// How long they wait before they begin, s.
const STARTS: f64 = 1.0;
/// Where the edge goes in: how far ahead of them the first row is, m, how much nearer each row after it, how far
/// round the first of the two places is, rad, how many places they work turn and turn about, and the gap between
/// them, m.
const FIRST: f64 = 0.94;
const ROUND0: f64 = 0.10;
const ROW: u32 = 2;
const GAP: f64 = 0.01;
/// How far a hand is behind, m, for the stroke to wait.
const BEHIND: f64 = 0.07;
/// How long it does at most, s.
const PATIENCE: f64 = 1.5;
/// How fast they put right how the shaft leans, 1/s, and how far at most, rad (estimates).
const WATCHES: f64 = 1.5;
const MOST_TRIM: f64 = 0.25;
/// How far over the ground it stops before it goes in, m.
const CLEAR: f64 = 0.06;
/// How far in, m.
const IN_THE_BANK: f64 = 0.12;
/// The strokes to a hole: each place twice.
const STROKES: u32 = 12;

/// Where the blade is meant to be, from the plank under their middle: its edge ahead and up, m, its rake, and how far round to the left, rad.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Aim {
    far: f64,
    high: f64,
    rake: f64,
    round: f64,
}

impl Aim {
    fn toward(&self, to: &Self, part: f64) -> Self {
        let mix = |a: f64, b: f64| a + (b - a) * part;
        Self {
            far: mix(self.far, to.far),
            high: mix(self.high, to.high),
            rake: mix(self.rake, to.rake),
            round: mix(self.round, to.round),
        }
    }

    /// The shovel's rotation, and its edge's place from `foot`.
    fn placed(&self, foot: DVec3) -> (DQuat, DVec3) {
        let round = DQuat::from_rotation_y(self.round);
        (round * DQuat::from_rotation_z(-self.rake), foot + round * DVec3::new(self.far, self.high, ASIDE))
    }

    /// The point `up` the shaft from the edge.
    fn at(&self, foot: DVec3, up: f64) -> DVec3 {
        let (turn, edge) = self.placed(foot);
        edge - turn * DVec3::X * up
    }

    /// `deep` m down its own face.
    fn sunk(&self, deep: f64) -> Self {
        Self { far: self.far + deep * det::cos(self.rake), high: self.high - deep * det::sin(self.rake), ..*self }
    }
}

/// The one who digs, and the shovel.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Navvy {
    pub(super) person: Person,
    pub(super) hands: Wield,
    pub(super) shovel: Shovel,
    /// The plank's top under their middle.
    foot: DVec3,
    /// The strokes made, the leg under way and the time in it, s.
    pub(super) stroke: u32,
    pub(super) leg: usize,
    time: f64,
    from: Aim,
    aim: Aim,
    /// How much further than meant they turn the shaft, for it to be as meant, rad.
    trim: f64,
    /// Whether the stroke waits for it.
    waits: bool,
    /// How long it has in this leg, s.
    waited: f64,
    /// Where the edge went in, and where it goes in next.
    entry: Aim,
    /// What was thrown.
    pub(super) thrown: Ledger,
    /// Whether the ground has been looked at for the first entry.
    begun: bool,
    /// The panel's line, as the last step left it.
    said: String,
}

impl Navvy {
    /// On a plank at `at`, facing +x, the shovel standing in the bank before them. `None` for a body or a row the world refuses.
    pub(super) fn new(world: &mut World, at: DVec3, group: u32) -> Option<Self> {
        // Two planks' width of staging, as one lays beside a hole: they work their feet about as they dig, and a
        // digger who steps off the boards is a digger in the hole (§1118).
        // The boards lie a few millimetres over the soil's own plane and the firm ground a few under it, because two
        // surfaces in one plane fight for the picture (§676, §1120).
        let size = DVec3::new(1.3, 0.05, 1.4);
        let board = at + DVec3::new(0.5 * size.x - BARE, CLEARS - 0.5 * size.y, 0.0);
        let plank = BodyDesc::fixed(Shape::cuboid(size), Material::WOOD, Pose::at(board));
        world.add_body(&plank).ok()?;
        // The ground they stand on, up to the line they dig along: the terrain's soil is cut by the blade and holds
        // nothing up, so the side they stand on is a body of its own (§1116).
        let firm = DVec3::new(STANDS, 0.4, 3.0);
        let back = at + DVec3::new(BARE - size.x - 0.5 * STANDS, -0.5 * firm.y - CLEARS, 0.0);
        world.add_body(&BodyDesc::fixed(Shape::cuboid(firm), Material::CONCRETE, Pose::at(back))).ok()?;
        let person = Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(at), DVec3::Y, group).ok()?;
        let foot = person.ankles(world)?.with_y(at.y);
        let entry = Aim { far: FIRST, high: 0.0, rake: STEEP, round: ROUND0 };
        let aim = entry.sunk(IN_THE_BANK);
        let (turn, _) = aim.placed(foot);
        let (body, shovel) = made(world, GRIP, ID, Pose::new(aim.at(foot, ORIGIN), turn))?;
        world.set_group(body, group);
        let holds = [GRIP, LOWER].map(|up| DVec3::new(ORIGIN - up, 0.02, 0.0));
        let hands = Wield::new(body, holds);
        let (leg, time) = (0, 0.0);
        let thrown = Ledger::default();
        Some(Self {
            person,
            hands,
            shovel,
            foot,
            stroke: 0,
            leg,
            time,
            from: aim,
            aim,
            trim: 0.0,
            waits: false,
            waited: 0.0,
            entry,
            thrown,
            begun: false,
            said: String::new(),
        })
    }

    /// Whether the hole is dug.
    pub(super) const fn done(&self) -> bool {
        self.stroke >= STROKES
    }

    /// Where the next stroke's edge goes in: on the ground as it stands there.
    fn enters(&self, ground: &Ground) -> Aim {
        let next = self.stroke + 1;
        let along = next % ROW;
        // A bite shears into the hole the last one left, so the strokes go turn and turn about between two places a
        // blade's width apart, deepening a pit between them: a bite in the middle of flat ground has no face to shear
        // to and cannot be lifted at all, one taken nearer than arm's length brings the handle back over their own
        // feet and pulls them over backward, and one off to the side twists them as they lift it (§1118). The pit's
        // own floor gives each bite its height, so no bite is deeper than the one before.
        let far = FIRST;
        let round = ROUND0 - f64::from(along) * (WIDE + GAP) / FIRST;
        self.grounded(Aim { far, high: 0.0, rake: STEEP, round }, ground)
    }

    /// `aim` with its height taken from the ground under its own edge.
    fn grounded(&self, aim: Aim, ground: &Ground) -> Aim {
        let (_, edge) = aim.placed(self.foot);
        let units = ground.solid_units(CellPos::under(Meters::new(edge.x), Meters::new(edge.z)));
        Aim { high: i32::try_from(units).map_or(0.0, f64::from) * UNIT.value() - self.foot.y, ..aim }
    }

    /// Where the blade really is, from the plank: its own height, and the shaft as it leans.
    fn held(&self, world: &World) -> Aim {
        let Some(pose) = world.pose(self.hands.tool) else { return self.aim };
        let edge = pose.transform_point(DVec3::X * ORIGIN);
        let rake = det::asin(det::clamp((pose.rotation * DVec3::NEG_X).y, -1.0, 1.0));
        let off = edge - self.foot;
        // `far` and `round` with the shaft `ASIDE` to the right: the circle's tangent.
        let far = det::sqrt((off.x * off.x + off.z * off.z - ASIDE * ASIDE).max(0.0));
        let round = det::atan2(-off.z, off.x) + det::atan2(ASIDE, far);
        Aim { far, high: off.y, rake, round }
    }

    /// The place on the ground under the edge as it is, from the plank, the shaft as it leans.
    fn over(&self, world: &World, ground: &Ground) -> Aim {
        let held = self.held(world);
        let rake = det::clamp(held.rake, 0.0, 0.98);
        self.grounded(Aim { rake, ..held }, ground)
    }

    /// Where the blade should be `part` of the way through its leg.
    fn aimed(&self, part: f64) -> Aim {
        let eased = part * part * (3.0 - 2.0 * part);
        // Over the bank's edge: the place on the blade that is at the entry stays there.
        let steep = self.entry.rake;
        let levered = |part: f64| Aim { rake: steep + (FLAT - steep) * part, ..self.entry }.sunk(IN_THE_BANK);
        let carried = Aim { far: FAR, high: HIGH, rake: CARRIED, round: self.entry.round };
        let over = self.entry.sunk(-CLEAR);
        match self.leg {
            0 => levered(eased),
            1 => self.from.toward(&carried, eased),
            // Faster and faster, to let go at full speed.
            2 => self.from.toward(&Aim { round: THROWN, high: HIGH + 0.15, ..carried }, part * part),
            3 => self.from.toward(&Aim { far: over.far, high: over.high + 0.25, ..self.entry }, eased),
            4 => self.from.toward(&over, eased),
            _ => self.from.toward(&self.entry.sunk(IN_THE_BANK), part),
        }
    }

    /// What the shovel weighs in each hand, N, up, the soil on it a sixth of a metre from its edge.
    fn weighs(&self, world: &World) -> [f64; 2] {
        let gravity = world.settings().gravity.length();
        let soil = self.shovel.load().soil().mass().value();
        let (own, middle) = (WEIGHS.0, WEIGHS.1);
        let lower = gravity * (own * (GRIP - middle) + soil * (GRIP - 0.5 * BLADE.length.value())) / (GRIP - LOWER);
        [gravity * (own + soil) - lower, lower]
    }

    /// Before the world's step: `ground` as it is.
    pub(super) fn control(&mut self, world: &mut World, ground: &Ground) {
        let step = world.settings().step.value();
        let mut posture = self.person.balance_posture(world, DVec3::X);
        let works = self.hands.held() && !self.done();
        let mut stroke = None;
        if works {
            let lasts = LEGS.get(self.leg).copied().unwrap_or(1.0);
            // A stroke that the ground holds up waits for the shovel.
            let hold = [GRIP, LOWER].map(|up| self.aim.at(self.foot, up));
            // The stroke goes on at the pace the shovel keeps: its clock runs only while the hands are near their
            // marks, so a bite that will not come, or a shovel still going from the throw, holds the stroke up
            // instead of running away from it and hauling them after it (§1118). Two legs wait for nothing: the throw
            // lets go on purpose, and the push-in has a boot on the tread, which must come off it in its own time.
            let patient = matches!(self.leg, 0 | 1 | 3 | 4);
            self.waits = patient && self.waited < PATIENCE && self.hands.behind(world, hold) > BEHIND;
            self.waited = if self.waits { self.waited + step } else { self.waited };
            let next = if self.waits { self.aim } else { self.aimed(((self.time + step) / lasts).min(1.0)) };
            // In the air they watch the edge, and turn the shaft between their hands until it is where they mean it.
            let leans = world
                .pose(self.hands.tool)
                .map_or(next.rake, |p| det::asin(det::clamp((p.rotation * DVec3::NEG_X).y, -1.0, 1.0)));
            let watched = if matches!(self.leg, 1..=4) { (next.rake - leans) * WATCHES * step } else { 0.0 };
            self.trim = det::clamp(self.trim + watched, -MOST_TRIM, MOST_TRIM);
            let middle = 0.5 * (GRIP + LOWER);
            let to = [GRIP, LOWER].map(|up| {
                let turned = Aim { rake: next.rake + self.trim, ..next };
                let now = next.at(self.foot, middle) + turned.at(DVec3::ZERO, up) - turned.at(DVec3::ZERO, middle);
                (now, (next.at(self.foot, up) - self.aim.at(self.foot, up)) / step)
            });
            let boot = (self.leg == 5).then(|| {
                let pose = world.pose(self.hands.tool).unwrap_or_default();
                let tread = pose.transform_point(DVec3::X * (ORIGIN - BLADE.length.value()));
                (tread, pose.rotation * DVec3::X, BOOT, IN_THE_BANK / lasts)
            });
            self.aim = next;
            stroke = Some(Stroke { to, weighs: self.weighs(world), across: DVec3::Z, boot });
        }
        // Until then the hands wait.
        if self.time >= STARTS || works || self.stroke > 0 {
            let _ = self.hands.step(world, &mut self.person, DVec3::X, stroke.as_ref(), &mut posture);
        }
        self.person.hold(world, &posture);
        let _ = self.shovel.prepare(world, ground);
        if !works {
            self.time += step;
            if self.hands.held() {
                self.time = 0.0;
            }
        }
    }

    /// After the world's step: what the shovel cut and threw.
    pub(super) fn after(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.shovel.commits(world, ground));
        if !self.hands.held() || self.done() {
            return;
        }
        if self.waits {
            return;
        }
        self.time += world.settings().step.value();
        let lasts = LEGS.get(self.leg).copied().unwrap_or(1.0);
        // In far enough, or as far as it goes.
        let edge = world.pose(self.hands.tool).map_or(0.0, |p| p.transform_point(DVec3::X * ORIGIN).y) - self.foot.y;
        let in_it = self.leg == 5 && self.entry.high - edge > 0.95 * IN_THE_BANK * det::sin(self.entry.rake);
        if self.time < lasts && !in_it {
            return;
        }
        (self.time, self.waited) = (0.0, 0.0);
        self.from = self.aim;
        match self.leg {
            2 => {
                let mut soil = *self.shovel.load().soil();
                let _ = self.thrown.absorb(&mut soil);
                out.extend(self.shovel.throw(world));
                self.entry = self.enters(ground);
                self.leg = 3;
            }
            4 => {
                // It goes in where it has come down: a blade pushed in anywhere else is dragged there through the
                // ground it is already in, which throws them over. The next bite is planned beside this real place,
                // not beside the one that was meant (§1118).
                (self.entry, self.leg) = (self.over(world, ground), 5);
                let up = world.pose(self.hands.tool).map_or(0.0, |p| p.transform_point(DVec3::X * ORIGIN).y);
                self.from = self.entry.sunk((self.entry.high + self.foot.y - up) / det::sin(self.entry.rake).max(0.5));
            }
            5 => (self.leg, self.stroke) = (0, self.stroke + 1),
            _ => self.leg += 1,
        }
    }

    pub(super) fn told(&self, world: &World) -> String {
        let pose = world.pose(self.hands.tool).unwrap_or_default();
        let edge = pose.transform_point(DVec3::X * ORIGIN) - self.foot;
        let (_, aim) = self.aim.placed(DVec3::ZERO);
        let off = self.person.centre_of_mass(world).0 - self.foot;
        let ([a, b], boot) = self.hands.forces(world);
        let up = pose.rotation * DVec3::NEG_X;
        let miss = [(0, kn_person::body::skeleton::Side::Right), (1, kn_person::body::skeleton::Side::Left)].map(
            |(k, side)| {
                let at = self.hands.holds.get(k).map(|&h| pose.transform_point(h));
                match (at, self.person.grip_point(world, side)) {
                    (Some(at), Some(p)) => at - p,
                    _ => DVec3::ZERO,
                }
            },
        );
        format!(
            "miss {:.2} {:.2} s{} l{} held {} edge {edge:.2} aim {aim:.2} rake {:.2}/{:.2} bend {:.2} com {off:.2} hands {a:.0} {b:.0} boot {boot:.0} soil {:.1} hold {:.0?} thrown {:.1}",
            miss[0],
            miss[1],
            self.stroke,
            self.leg,
            self.hands.held(),
            det::asin(up.y),
            self.aim.rake,
            self.person.bent(),
            self.shovel.load().soil().mass().value(),
            self.shovel.hold(),
            self.thrown.mass().value()
        )
    }
}

impl Machine for Navvy {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        if !self.begun {
            // The first bite is the place it was made with, at the ground's own height there; `enters` plans the one
            // after a stroke, so it is not the one to ask here.
            self.entry = self.grounded(self.entry, ground);
            self.aim = self.entry.sunk(IN_THE_BANK);
            self.begun = true;
        }
        self.control(world, ground);
        self.said = self.told(world);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.after(world, ground, out);
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.shovel.id() && self.shovel.fill(world, soil)
    }

    // The shovel, the plank and the ground they stand on are bodies of the world's, and the person's own segments are
    // drawn with every other person's, so nothing of this one is drawn by hand.
    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

    fn carried(&self) -> Ledger {
        *self.shovel.load().soil()
    }

    fn describe(&self) -> String {
        let doing = ["levering", "lifting", "throwing", "swinging back", "coming down", "pushing in"];
        let doing = doing.get(self.leg).copied().unwrap_or("done");
        format!("navvy: stroke {}, {doing}; {}", self.stroke + 1, self.said)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a navvy")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a navvy")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.trim);
    }
}

/// The bench: somebody on a plank, digging a hole in 3 m of loam.
pub(super) fn bench() -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(n) = Navvy::new(&mut world, DVec3::ZERO, 1) {
        machines.push(Box::new(n));
    }
    let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 3 * PER_METER)]));
    Site::new(world, Terrain::new(ground), Weather::default(), machines)
}
