//! Somebody digs a hole with a long-handled shovel, on their feet beside it (`person-motion-interaction.md` §3.4; decisions §1217).
//!
//! The shovel stands in the bank where the last one left it. They take it by both hands, lever it down until the soil breaks out, lift it, turn and throw it to their left, come back, set the
//! edge in the next place and push it in with their arms and a boot on its tread. All of it goes through their hands, their trunk and their feet: they lean as the load needs, and stand on a
//! plank, as one does beside a hole, their knees bent. What a boot puts on the tread is taken off their feet, and goes on it and off it no faster than they lean. A bite that will not come up is
//! levered again; the stroke's clock runs as fast as the shovel keeps up; the hands follow through as it lets go of the soil, and steer the edge to its next place (decisions §1270).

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
use super::spade::{BLADE, ORIGIN, WIDE, laden, made};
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
/// The camera's eye and what it looks at, and the ground drawn round that, m.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(3.5, 2.1, 3.1), DVec3::new(0.6, 0.95, -0.1)], 24.0);
/// How many units of depth a metre of soil is, as the terrain counts them.
const PER_METER: i64 = 25_000;
/// The shovel's number in the terrain's commits.
const ID: u32 = 951;
/// The grip and where the lower hand holds, m from the edge, and how far beside their middle the shaft is, on their right, m. Held 0.1 m higher,
/// the upper hand came to the shoulder's height a hand's breadth before the chest, where no arm goes (§1270).
const GRIP: f64 = 1.25;
const LOWER: f64 = 0.9;
const ASIDE: f64 = 0.05;
/// How far they bend their knees to it, m of the hips.
const KNEES: Meters = Meters::new(0.15);
/// What a boot puts on the tread at most, N: a part of a person's weight, the other foot staying where it is.
const BOOT: f64 = 130.0;
/// The stroke's legs, s: levered, lifted, turned and thrown, back, down to the next place, in, and the boot eased off the tread: taken off at
/// once it left them leaning 17 cm ahead of their feet over nothing, and they stepped onto the shovel. And, after the throw, the follow-through:
/// stopped dead in their hands as it let go, the shovel pulled at them with 370 N (§1270).
const LEGS: [f64; 8] = [1.2, 2.0, 1.2, 2.2, 1.2, 2.0, 1.2, 0.5];
/// How fast the boot would go down as it eases off, m/s: a little, so that it bears with all that is left of its weight.
const EASES: f64 = 0.05;
/// How long they take to put their weight on it, s: all at once, they had to step (§1270).
const EASES_ON: f64 = 0.8;
/// How steep the blade goes in, how flat it is levered, and how flat it is carried, rad.
const STEEP: f64 = core::f64::consts::FRAC_PI_3;
const FLAT: f64 = 0.8;
const CARRIED: f64 = 0.45;
/// How far ahead of them the edge is as it is carried, m, how high over the plank, and how far round they throw it, rad.
const FAR: f64 = 1.3;
const HIGH: f64 = 0.35;
const THROWN: f64 = 0.7;
/// The part of the lift in which it only goes up.
const RISES: f64 = 0.4;
/// What the shovel weighs, kg, and how far its middle is from its edge, m, by its own body's.
const WEIGHS: (f64, f64) = (2.2, 0.48);
/// How long they wait before they begin, s.
const STARTS: f64 = 1.0;
/// Where the edge goes in: how far ahead of them the first row is, m, how much nearer each row after it, how far
/// round the first of the two places is, rad, how many places they work turn and turn about, and the gap between
/// them, m.
const FIRST: f64 = 0.9;
const ROUND0: f64 = 0.10;
const ROW: u32 = 2;
const GAP: f64 = 0.01;
/// How far a hand is behind, m, for the stroke to wait.
const BEHIND: f64 = 0.07;
/// How soon its clock follows, s (an estimate).
const SLOWS: f64 = 0.1;
/// How long it does at most, s.
const PATIENCE: f64 = 1.5;
/// How long a bite is behind the lift for them to lever it again, s, how much flatter each time, rad, and how often at most (estimates).
const STICKS: f64 = 0.5;
const FLATTER: f64 = 0.1;
const MOST_ROCKS: u32 = 4;
/// How fast they put right how the shaft leans, 1/s, and how far at most, rad (estimates).
const WATCHES: f64 = 1.5;
const MOST_TRIM: f64 = 0.25;
/// And its place, m, and how fast they give that up once it is in, s (estimates).
const MOST_NUDGE: f64 = 0.15;
const LETS_GO: f64 = 0.5;
/// How far over the ground it stops before it goes in, m.
const CLEAR: f64 = 0.06;
/// And how much higher they bring it back over the next place, m.
const OVER: f64 = 0.12;
/// How far in, m.
const IN_THE_BANK: f64 = 0.12;
/// The strokes to a hole: each place three times. From some 0.25 m down their hands no longer reach with the back bent as far as it goes.
const STROKES: u32 = 6;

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
    /// How far beside the edge's mark they aim, for it to come to its mark, m.
    nudge: DVec3,
    /// How many times more this bite has been levered.
    rocks: u32,
    /// How fast the stroke's clock runs, 0 to 1: slower the further the shovel is behind.
    pace: f64,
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
            nudge: DVec3::ZERO,
            rocks: 0,
            pace: 1.0,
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
        let (steep, flat) = (self.from.rake, FLAT - FLATTER * f64::from(self.rocks));
        let levered = |part: f64| Aim { rake: steep + (flat - steep) * part, ..self.entry }.sunk(IN_THE_BANK);
        let carried = Aim { far: FAR, high: HIGH, rake: CARRIED, round: self.entry.round };
        let over = self.entry.sunk(-CLEAR);
        match self.leg {
            0 => levered(eased),
            // Up out of the ground first, and then out.
            1 => {
                let late = ((part - RISES) / (1.0 - RISES)).max(0.0);
                let late = late * late * (3.0 - 2.0 * late);
                Aim { far: self.from.far + (carried.far - self.from.far) * late, ..self.from.toward(&carried, eased) }
            }
            // Faster and faster, to let go at full speed.
            2 => self.from.toward(&Aim { round: THROWN, high: HIGH + 0.15, ..carried }, part * part),
            3 => self.from.toward(&Aim { far: over.far, high: over.high + OVER, ..self.entry }, eased),
            4 => self.from.toward(&over, eased),
            5 => self.from.toward(&self.entry.sunk(IN_THE_BANK), part),
            // On round at the throw's last speed, and slower and slower.
            7 => {
                let on = 2.0 * (THROWN - self.entry.round) / LEGS[2] * LEGS[7] * (part - 0.5 * part * part);
                Aim { round: THROWN + on, ..self.from }
            }
            // Where it has gone in to.
            _ => self.from,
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
        self.person.crouch(KNEES);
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
            let behind = self.hands.behind(world, hold);
            let goal =
                if patient && self.waited < PATIENCE { det::clamp(2.0 - behind / BEHIND, 0.0, 1.0) } else { 1.0 };
            // Slower and slower rather than stopped and started, which jolts the hands.
            self.pace += (goal - self.pace) * (step / SLOWS).min(1.0);
            self.waited += step * (1.0 - self.pace);
            let next = self.aimed(((self.time + step * self.pace) / lasts).min(1.0));
            // In the air they watch the edge, and turn the shaft between their hands until it is where they mean it.
            let leans = world
                .pose(self.hands.tool)
                .map_or(next.rake, |p| det::asin(det::clamp((p.rotation * DVec3::NEG_X).y, -1.0, 1.0)));
            let watched = if matches!(self.leg, 1..=4 | 7) { (next.rake - leans) * WATCHES * step } else { 0.0 };
            self.trim = det::clamp(self.trim + watched, -MOST_TRIM, MOST_TRIM);
            // And so its place.
            let steers = matches!(self.leg, 3 | 4);
            let off = world
                .pose(self.hands.tool)
                .map_or(DVec3::ZERO, |p| self.aim.placed(self.foot).1 - p.transform_point(DVec3::X * ORIGIN));
            self.nudge = if steers {
                (self.nudge + off * (WATCHES * step)).clamp_length_max(MOST_NUDGE)
            } else {
                self.nudge * (1.0 - step / LETS_GO).max(0.0)
            };
            let middle = 0.5 * (GRIP + LOWER);
            let to = [GRIP, LOWER].map(|up| {
                let turned = Aim { rake: next.rake + self.trim, ..next };
                let now = next.at(self.foot, middle) + turned.at(DVec3::ZERO, up) - turned.at(DVec3::ZERO, middle);
                (now + self.nudge, (next.at(self.foot, up) - self.aim.at(self.foot, up)) / step)
            });
            let boot = matches!(self.leg, 5 | 6).then(|| {
                let pose = world.pose(self.hands.tool).unwrap_or_default();
                let tread = pose.transform_point(DVec3::X * (ORIGIN - BLADE.length.value()));
                if self.leg == 5 {
                    (tread, pose.rotation * DVec3::X, BOOT * (self.time / EASES_ON).min(1.0), IN_THE_BANK / lasts)
                } else {
                    (tread, pose.rotation * DVec3::X, BOOT * (1.0 - self.time / lasts).max(0.0), EASES)
                }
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
        self.time += world.settings().step.value() * self.pace;
        let lasts = LEGS.get(self.leg).copied().unwrap_or(1.0);
        // In far enough, or as far as it goes.
        let edge = world.pose(self.hands.tool).map_or(0.0, |p| p.transform_point(DVec3::X * ORIGIN).y) - self.foot.y;
        // A bite that will not come up is levered once more, and further: swung at with the blade in the ground, it pulled them over.
        let stuck = self.leg == 1
            && edge < self.entry.high
            && (self.waited > STICKS || self.time >= lasts)
            && self.rocks < MOST_ROCKS;
        if stuck {
            (self.time, self.waited, self.leg, self.rocks) = (0.0, 0.0, 0, self.rocks + 1);
            self.from = Aim { rake: self.held(world).rake, ..self.entry }.sunk(IN_THE_BANK);
            return;
        }
        // And one that has come loose early is lifted from where it is.
        if self.leg == 0 && edge > self.entry.high + CLEAR {
            (self.time, self.waited, self.leg, self.from) = (0.0, 0.0, 1, self.held(world));
            return;
        }
        let in_it = self.leg == 5 && self.entry.high - edge > 0.95 * IN_THE_BANK * det::sin(self.entry.rake);
        if self.time < lasts && !in_it {
            return;
        }
        (self.time, self.waited) = (0.0, 0.0);
        self.from = self.aim;
        match self.leg {
            2 => {
                self.rocks = 0;
                let mut soil = *self.shovel.load().soil();
                let _ = self.thrown.absorb(&mut soil);
                out.extend(self.shovel.throw(world));
                self.leg = 7;
            }
            4 => {
                // It goes in where it has come down: a blade pushed in anywhere else is dragged there through the
                // ground it is already in, which throws them over. The next bite is planned beside this real place,
                // not beside the one that was meant (§1118).
                (self.entry, self.leg) = (self.over(world, ground), 5);
                let up = world.pose(self.hands.tool).map_or(0.0, |p| p.transform_point(DVec3::X * ORIGIN).y);
                self.from = self.entry.sunk((self.entry.high + self.foot.y - up) / det::sin(self.entry.rake).max(0.5));
            }
            7 => (self.entry, self.leg) = (self.enters(ground), 3),
            6 => (self.leg, self.stroke) = (0, self.stroke + 1),
            _ => self.leg += 1,
        }
    }

    /// How they do, in words.
    pub(super) fn told(&self, world: &World) -> String {
        let pose = world.pose(self.hands.tool).unwrap_or_default();
        let edge = pose.transform_point(DVec3::X * ORIGIN);
        let off = 100.0 * (edge - self.aim.placed(self.foot).1).length();
        let leans = det::asin(det::clamp((pose.rotation * DVec3::NEG_X).y, -1.0, 1.0));
        let turned = (leans - self.aim.rake).to_degrees().abs();
        let high = (self.person.centre_of_mass(world).0 - self.foot).y;
        let soil = self.shovel.load().soil().mass().value();
        let thrown = self.thrown.mass().value();
        let slipped = if self.hands.held() { "" } else { ", the shovel out of their hands" };
        format!(
            "{soil:.1} kg on the blade, {thrown:.1} kg thrown; the edge {off:.0} cm and {turned:.0}° from where they mean it, their middle {high:.2} m over the boards{slipped}"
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
    // But the soil on its blade.
    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        laden(world, (self.hands.tool, &self.shovel), out);
    }

    fn carried(&self) -> Ledger {
        *self.shovel.load().soil()
    }

    fn describe(&self) -> String {
        let doing = [
            "levering",
            "lifting",
            "throwing",
            "swinging back",
            "coming down",
            "pushing in",
            "easing off",
            "following through",
        ];
        let doing = if self.done() { "the hole is dug" } else { doing.get(self.leg).copied().unwrap_or("resting") };
        format!("digging with a shovel, stroke {} of {STROKES}, {doing}: {}", (self.stroke + 1).min(STROKES), self.said)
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
    bench_at(0.0)
}

/// The bench with them and their plank `x` m further on over the ground's cells.
fn bench_at(x: f64) -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(n) = Navvy::new(&mut world, DVec3::X * x, 1) {
        machines.push(Box::new(n));
    }
    let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 3 * PER_METER)]));
    Site::new(world, Terrain::new(ground), Weather::default(), machines)
}
