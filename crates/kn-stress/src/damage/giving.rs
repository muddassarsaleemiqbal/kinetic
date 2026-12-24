//! One of the testing machine's stations (`damage-wear.md` §8.2, bench 1): steel that is seen to give (`kn_couple_damage::flex`, `kn_structure::Bow`).
//!
//! - **Two ladder frames** alike in weight, five metres long, each on three posts with 280 kg near its head and 60 kg on the corner that stands in the air. One is of channels, one of closed boxes:
//!   the open one's corner hangs down many times as far, because a plate twists so much more easily than a tube.
//! - **A boom** pinned at its foot and held by its ram, 900 kg hung from its tip.
//!
//! In the world all of it is rigid. What is drawn is bent by the loads the world's joints carry.

use kn_couple_damage::flex::{Boom, Flex};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Member, Pose, Section, Settings, Shape, World,
};
use kn_units::{Meters, Pascals, Seconds};

use super::unheld::{PROUD, beam, plates};

/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// The pieces of a rail, each one's length, m, and half the way between the two rails.
const PIECES: usize = 4;
const PIECE: f64 = 1.2;
const HALF: f64 = 0.42;
/// How high they lie, m; the load near the head on each of two cross members, and on the corner, kg.
const HIGH: f64 = 0.9;
const LOAD: f64 = 140.0;
const CORNER: f64 = 60.0;
/// How many steps the frames have to settle on their posts.
const SETTLES: u32 = 240;
/// The boom's length, where its ram holds it, how high it lies, m, and its load, kg.
const BOOM: f64 = 4.5;
const RAM: f64 = 1.5;
const LIFTED: f64 = 2.2;
const HUNG: f64 = 900.0;

/// What the station shows, m: how far the corner in the air hangs down on the open frame and on the closed one, and the boom's tip.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drooped {
    /// The frame of channels.
    pub open: f64,
    /// The frame of boxes.
    pub closed: f64,
    /// The boom.
    pub tip: f64,
}

/// A ladder frame: its pieces with their sections, the piece at the corner in the air, and how it is drawn.
struct Ladder {
    pieces: Vec<(BodyId, Section)>,
    corner: BodyId,
    welds: Vec<(JointId, Member)>,
    flex: Flex,
}

/// The frames and the boom in their world.
pub struct Giving {
    world: World,
    ladders: [Ladder; 2],
    boom: (BodyId, BodyId, Flex),
}

/// The channel's section and the box's: 19 kg a metre each.
fn sections() -> [Section; 2] {
    let m = Meters::new;
    [
        Section::Channel { depth: m(0.16), width: m(0.065), web: m(0.0075), flange: m(0.0105) },
        Section::Box { height: m(0.16), width: m(0.065), wall: m(0.0056) },
    ]
}

/// Steel of `section`.
const fn steel(section: Section) -> Member {
    Member { section, material: Material::STEEL }
}

/// A joint between `a` and `b` at `at`, its axes `turn`; `None` if the world refused it.
fn join(
    world: &mut World,
    kind: JointKind,
    (a, b): (BodyId, BodyId),
    (at, turn): (DVec3, DQuat),
    member: Option<Member>,
) -> Option<JointId> {
    let (pa, pb) = (world.pose(a)?.inverse(), world.pose(b)?.inverse());
    let mut desc = JointDesc::new(kind, pa.transform_point(at), pb.transform_point(at), DVec3::X);
    (desc.frame_parent, desc.frame_child) = (pa.rotation * turn, pb.rotation * turn);
    desc.member = member;
    world.add_joint(a, b, &desc).ok()
}

/// A steel cube of `mass` kg with its middle at `at`.
fn lump(world: &mut World, mass: f64, at: DVec3) -> Option<BodyId> {
    let side = libm::cbrt(mass / Material::STEEL.density.value());
    world.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at))).ok()
}

impl Ladder {
    /// One of `section` with its middle line at `z`, on its posts.
    fn new(world: &mut World, section: Section, z: f64) -> Option<Self> {
        let along = |k: usize| PIECE * (f64::from(u32::try_from(k).unwrap_or(0)) - 1.5);
        let member = steel(section);
        // Put down as one lump, a frame's first steps have shares of its load that no frame has: until it has settled, its welds are not judged ([`Ladder::settled`]).
        let endless = Pascals::new(1e12);
        let material = Material { yield_strength: endless, ultimate_strength: endless, ..Material::STEEL };
        let tough = Member { section, material };
        // Each rail's open side looks inward: the far one is turned half round its length.
        let sides = [(-HALF, DQuat::IDENTITY), (HALF, DQuat::from_rotation_x(core::f64::consts::PI))];
        let (mut rails, mut welds) = ([[None; PIECES]; 2], Vec::new());
        for (rail, (side, turn)) in rails.iter_mut().zip(sides) {
            let mut last = None;
            for (k, slot) in rail.iter_mut().enumerate() {
                let at = DVec3::new(along(k), HIGH, z + side);
                let body = world.add_body(&beam(&section, PIECE, Pose::new(at, turn))).ok()?;
                if let Some(last) = last {
                    let at = at - DVec3::X * (0.5 * PIECE);
                    welds.push((join(world, JointKind::Fixed, (last, body), (at, turn), Some(tough))?, member));
                }
                (*slot, last) = (Some(body), Some(body));
            }
        }
        let mut pieces: Vec<(BodyId, Section)> = rails.iter().flatten().flatten().map(|&b| (b, section)).collect();
        let across = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let [near, far] = rails;
        for (k, (near, far)) in near.into_iter().zip(far).enumerate() {
            let at = DVec3::new(along(k), HIGH, z);
            let body = world.add_body(&beam(&section, 2.0 * HALF - 0.08, Pose::new(at, across))).ok()?;
            for (rail, side) in [(near?, -HALF), (far?, HALF)] {
                let at = (at + DVec3::Z * side, across);
                welds.push((join(world, JointKind::Fixed, (body, rail), at, Some(tough))?, member));
            }
            pieces.push((body, section));
            if k < 2 {
                let up = at + DVec3::Y * 0.32;
                let load = lump(world, LOAD, up)?;
                join(world, JointKind::Fixed, (body, load), (at + DVec3::Y * 0.1, DQuat::IDENTITY), None)?;
            }
        }
        let [Some(corner), Some(head), Some(beside), Some(tail)] =
            [far.last().copied()?, near.first().copied()?, far.first().copied()?, near.last().copied()?]
        else {
            return None;
        };
        let at = DVec3::new(along(PIECES - 1), HIGH, z + HALF);
        let small = lump(world, CORNER, at + DVec3::Y * 0.22)?;
        join(world, JointKind::Fixed, (corner, small), (at + DVec3::Y * 0.1, DQuat::IDENTITY), None)?;
        // Its three posts, under the pieces' own bodies, 110 mm deep.
        let reach = 2.0 * PIECE - 0.1;
        for (x, side) in [(-reach, -HALF), (-reach, HALF), (reach, -HALF)] {
            let tall = HIGH - 0.055;
            let post = Shape::cuboid(DVec3::new(0.12, tall, 0.12));
            let at = Pose::at(DVec3::new(x, 0.5 * tall, z + side));
            world.add_body(&BodyDesc::fixed(post, Material::CONCRETE, at)).ok()?;
        }
        let flex = Flex::new(head, welds.clone(), Vec::new(), vec![head, beside, tail]);
        Some(Self { pieces, corner, welds, flex })
    }

    /// Its welds are of steel from here on.
    fn settled(&self, world: &mut World) {
        for &(joint, member) in &self.welds {
            world.set_joint_member(joint, member);
        }
    }

    /// How far its corner hangs under where the rigid one is, m.
    fn droops(&self, world: &World) -> f64 {
        let end = DVec3::X * (0.5 * PIECE);
        let [Some(own), Some(drawn)] = [world.pose(self.corner), self.flex.pose(self.corner)] else { return 0.0 };
        (own.transform_point(end) - drawn.transform_point(end)).y
    }
}

/// The boom, its load and how it is drawn, its middle line at `z`.
fn boom(world: &mut World, z: f64) -> Option<(BodyId, BodyId, Flex)> {
    let m = Meters::new;
    let section = Section::Box { height: m(0.16), width: m(0.1), wall: m(0.006) };
    let foot = DVec3::new(-0.5 * BOOM, LIFTED, z);
    let body = world.add_body(&beam(&section, BOOM, Pose::at(foot + DVec3::X * (0.5 * BOOM)))).ok()?;
    let tall = LIFTED - 0.1;
    let stand = Shape::cuboid(DVec3::new(0.2, tall, 0.3));
    let at = Pose::at(DVec3::new(foot.x, 0.5 * tall, z));
    let stand = world.add_body(&BodyDesc::fixed(stand, Material::CONCRETE, at)).ok()?;
    let ram = foot + DVec3::X * RAM;
    let rod = Shape::cuboid(DVec3::new(0.06, LIFTED - 0.2, 0.06));
    let rod = BodyDesc::dynamic(rod, Material::STEEL, Pose::at(DVec3::new(ram.x, 0.5 * LIFTED, z)));
    let rod = world.add_body(&rod).ok()?;
    let tip = foot + DVec3::X * BOOM;
    let load = lump(world, HUNG, tip - DVec3::Y * 0.7)?;
    let (hinge, turn) = (JointKind::Hinge { limits: None }, DQuat::from_rotation_arc(DVec3::X, DVec3::Z));
    join(world, hinge, (stand, body), (foot, turn), None)?;
    join(world, hinge, (stand, rod), (ram - DVec3::Y * (LIFTED - 0.1), turn), None)?;
    join(world, hinge, (rod, body), (ram, turn), None)?;
    let hook = join(world, hinge, (body, load), (tip, turn), None)?;
    let made = Boom {
        body,
        near: Pose::at(DVec3::X * (-0.5 * BOOM)),
        length: m(BOOM),
        member: steel(section),
        held: [m(0.0), m(RAM)],
    };
    Some((body, load, Flex::new(body, Vec::new(), vec![made], vec![body]).with_hung(vec![hook])))
}

impl Giving {
    /// The frames on their posts and the boom on its stand; `None` if the world refused one.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(9.0, 0.2, 7.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).ok()?;
        let [open, closed] = sections();
        let ladders = [Ladder::new(&mut world, open, -2.0)?, Ladder::new(&mut world, closed, 0.0)?];
        let boom = boom(&mut world, 1.8)?;
        (0..SETTLES).for_each(|_| world.step());
        ladders.iter().for_each(|l| l.settled(&mut world));
        Some(Self { world, ladders, boom })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One frame.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.world.step();
        }
        for flex in self.ladders.iter_mut().map(|l| &mut l.flex).chain([&mut self.boom.2]) {
            flex.look(&self.world, Seconds::new(FRAME));
        }
    }

    /// Where a body is drawn, if it is one of these that give.
    #[must_use]
    pub fn drawn(&self, body: BodyId) -> Option<Pose> {
        self.ladders.iter().map(|l| &l.flex).chain([&self.boom.2]).find_map(|f| f.pose(body))
    }

    /// What they show.
    #[must_use]
    pub fn standing(&self) -> Drooped {
        let [open, closed] = [0, 1].map(|n| self.ladders.get(n).map_or(0.0, |l| l.droops(&self.world)));
        let (_, load, flex) = &self.boom;
        let tip =
            self.world.pose(*load).zip(flex.pose(*load)).map_or(0.0, |(own, drawn)| (own.position - drawn.position).y);
        Drooped { open, closed, tip }
    }

    /// The pieces' and the boom's bodies, which [`Self::parts`] show whole.
    #[must_use]
    pub fn clad(&self) -> Vec<BodyId> {
        self.ladders.iter().flat_map(|l| l.pieces.iter().map(|(b, _)| *b)).chain([self.boom.0]).collect()
    }

    /// What no body shows, as boxes: each piece's plates where it is drawn, and the boom in short lengths along its bow.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let mut out = Vec::new();
        let mut lay = |section: &Section, long: f64, at: Pose| {
            for ([y, z], place) in plates(section) {
                let place = at.transform_point(DVec3::new(0.0, place[0], place[1]));
                out.push((DVec3::new(long, y, z), Pose::new(place, at.rotation)));
            }
        };
        for ladder in &self.ladders {
            for (k, (body, section)) in ladder.pieces.iter().enumerate() {
                let Some(at) = ladder.flex.pose(*body) else { continue };
                lay(section, PROUD + if k < 2 * PIECES { PIECE } else { 2.0 * HALF - 0.08 }, at);
            }
        }
        let (body, _, flex) = &self.boom;
        if let (Some(at), Some((boom, bow))) = (flex.pose(*body), flex.bows().next()) {
            let near = at.compose(&boom.near);
            for k in 0..12_u32 {
                let long = BOOM / 12.0;
                let x = long * (f64::from(k) + 0.5);
                let g = bow.at(Meters::new(x));
                let bent = Pose::new(DVec3::X * x + g.shift, DQuat::from_scaled_axis(g.turn));
                lay(&boom.member.section, long + 0.004, near.compose(&bent));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The boom's tip hangs by its load's `P a² (l + a) / 3 E I` and its own weight's; both frames stand still on their posts; the open one's corner hangs down many times the closed one's, by
    /// centimetres.
    #[test]
    fn an_open_frame_hangs_its_corner() {
        let mut s = Giving::new().unwrap();
        for _ in 0..120 {
            s.frame();
        }
        let shown = s.standing();
        println!("{shown:?}");
        let used = s.world.joints().filter_map(|j| Some(s.world.joint_stress(j)?.utilisation)).fold(0.0, f64::max);
        assert!(used < 0.8, "{used} of its strength");
        for l in &s.ladders {
            let p = s.world.pose(l.corner).unwrap().position;
            assert!((p.y - HIGH).abs() < 5e-3, "{p}");
        }
        assert!(shown.open > 5.0 * shown.closed && shown.open > 0.03 && shown.open < 0.1, "{shown:?}");
        let (body, _, flex) = &s.boom;
        let member = flex.bows().next().unwrap().0.member;
        let ei = 210e9 * member.section.second_moments()[1].value();
        let weight = s.world.mass(*body).unwrap().mass.value() * 9.806_65 / BOOM;
        let a = BOOM - RAM;
        let hand = HUNG * 9.806_65 * a * a * BOOM / (3.0 * ei)
            + weight * a * (a * a * a / 8.0 + a * a * RAM / 6.0 - RAM * RAM * RAM / 24.0) / ei;
        assert!((shown.tip / hand - 1.0).abs() < 0.03, "{} against {hand}", shown.tip);
    }
}
