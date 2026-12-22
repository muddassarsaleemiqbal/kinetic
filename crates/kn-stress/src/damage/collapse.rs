//! DW1, a 100,000-part structure collapsing (`damage-wear.md` §5.1): at ×1, twenty steel girder lines side by side,
//! each ten 27 m spans on ten 8 m columns, every span balanced on the column under its middle and welded to the next
//! span at a splice: 400 welded groups, each a body made of a lattice of welded parts (375 a span, 125 a column), their
//! mass and inertia the lattice's: 100,000 parts. Each column stands on a base plate and carries its span at a cap.
//!
//! The world solves each line as rigid welded bodies, and there a weld that closes a loop to the ground carries
//! nothing, so what each splice, cap and base plate carries comes from the line's own frame ([`line::Line`]), solved
//! again each 60 Hz frame after something in it has given way. A member past its ultimate breaks; a column whose
//! compression passes its buckling resistance (`kn_structure::Column`, EN 1993-1-1 curve b on a 250 × 250 × 6.3 mm
//! box, 8 m) buckles. Each frame only the worst such member gives way, broken in the world by hand
//! (`World::break_joint_now`, `docs/decisions.md` §436, #144) and left out of the frame, which is solved again the next
//! frame: the cascade is judged a step at a time on the load path the last step left. A buckled column folds and
//! carries nothing more: it is taken out of the world, its remains not modelled.
//!
//! At 2 s two columns in each line are blasted out. Their spans now hang from their neighbours by the splices; the
//! columns beside them take the cut spans' weight and buckle, and the splices to the spans still standing break in
//! bending, until the line stands again: four of its ten spans fall, and the collapse stops at the third column out
//! from the blast. The spans strike the ground and each other. The groups stay whole: their internal welds'
//! checks and the re-split of a group into its parts are left to the speed work's influence tables.

mod line;

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, MassProperties, Material, Member, Pose, Section, World,
};
use kn_structure::{Column, Curve, Profile};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Pascals};

use self::line::{Line, Role};
use super::crew::{Count, Crew, Scene, Step};
use crate::air_water::Weldment;
use crate::hash::Hasher;
use crate::rig::cuboid;
use crate::save::part;

/// Spans (and columns) in a line.
const SPANS: u32 = 10;
/// A span's size, m, and mass, kg (2 t a metre).
const SPAN: DVec3 = DVec3::new(27.0, 1.5, 1.0);
const SPAN_MASS: f64 = 54_000.0;
/// The gap between spans' ends, m: an expansion joint the splice plates bridge. Without it the cut spans' ends bear
/// on their neighbours' as they turn and wedge as an arch, which a real joint's play does not allow.
const GAP: f64 = 0.1;
/// Column to column, m.
const PITCH: f64 = SPAN.x + GAP;
/// A column's height, m, and mass, kg.
const COLUMN_HEIGHT: f64 = 8.0;
const COLUMN_MASS: f64 = 3000.0;
/// The columns' yield strength, Pa.
const YIELD: f64 = 355e6;
/// When the columns are blasted, s, and which.
const BLAST: f64 = 2.0;
const BLASTED: [usize; 2] = [4, 5];
/// Parts in a span's lattice and a column's.
const SPAN_PARTS: [usize; 3] = [15, 5, 5];
const COLUMN_PARTS: [usize; 3] = [5, 5, 5];

/// A plate's member: a solid square of side `side`, m, in structural steel.
fn plate(side: f64) -> Member {
    Member { section: Section::Rectangle { y: Meters::new(side), z: Meters::new(side) }, material: Material::STEEL }
}

/// A plate of side `side` with `strength` for its yield and ultimate, Pa: the world's copy, which never breaks by the
/// world's own rigid-body loads (given more than any load); the frame breaks it ([`World::break_joint_now`]).
fn held(side: f64, strength: f64) -> Member {
    let mut m = plate(side);
    m.material.yield_strength = Pascals::new(strength);
    m.material.ultimate_strength = Pascals::new(strength);
    m
}

/// A body for a group of `size` and `mass` made of a lattice of `parts`, its mass and inertia the lattice's.
fn group(world: &mut World, size: DVec3, (mass, parts): (f64, [usize; 3]), at: DVec3) -> Option<BodyId> {
    let mut weldment = Weldment::default();
    let _ = weldment.lattice((-size / 2.0, size / 2.0), parts, mass);
    let g = weldment.groups().into_iter().next()?;
    let inertia = g.inertia.map(KilogramMetersSquared::new);
    let volume = CubicMeters::new(size.x * size.y * size.z);
    let props = MassProperties { mass: Kilograms::new(g.mass), inertia, volume };
    let desc = BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::at(at)).with_mass(props);
    world.add_body(&desc).ok()
}

/// A column's buckling resistance, N, its thin walls rippled (EN 1993-1-5 §4.4).
fn buckling() -> f64 {
    let profile = Profile::Box {
        height: Meters::new(0.25),
        width: Meters::new(0.25),
        wall: Meters::new(0.0063),
        corner: Meters::new(0.0),
    };
    let column = Column {
        section: profile.pressed(Pascals::new(YIELD)),
        modulus: Pascals::new(210e9),
        yield_strength: Pascals::new(YIELD),
        length: Meters::new(COLUMN_HEIGHT),
    };
    column.resistance(Curve::B).value()
}

/// One line: its world joints by column, its frame, and whether the frame must be solved again.
#[derive(serde::Serialize, serde::Deserialize)]
struct Girder {
    spans: Vec<BodyId>,
    columns: Vec<BodyId>,
    bases: Vec<JointId>,
    caps: Vec<JointId>,
    splices: Vec<JointId>,
    frame: Line,
    dirty: bool,
    buckled: usize,
    /// The height its columns stand on, m.
    floor: f64,
}

/// DW1's crew.
pub struct Structure {
    lines: Vec<Girder>,
    resistance: f64,
}

impl Girder {
    /// A line whose first column stands at `at`, from `ground` (centred at `centre`).
    fn new(world: &mut World, ground: (BodyId, DVec3), at: DVec3) -> Self {
        let mut out = Self {
            spans: Vec::new(),
            columns: Vec::new(),
            bases: Vec::new(),
            caps: Vec::new(),
            splices: Vec::new(),
            frame: Line::new(usize::try_from(SPANS).unwrap_or(0), (plate(0.5), plate(0.5), plate(0.4))),
            dirty: true,
            buckled: 0,
            floor: at.y,
        };
        let deck = COLUMN_HEIGHT + 0.01 + SPAN.y / 2.0;
        let half = DVec3::X * (PITCH / 2.0);
        let top = COLUMN_HEIGHT / 2.0 + 0.005;
        for c in 0..SPANS {
            let foot_at = at + DVec3::X * (PITCH * f64::from(c));
            let span = group(world, SPAN, (SPAN_MASS, SPAN_PARTS), foot_at + DVec3::Y * deck);
            let column = group(
                world,
                DVec3::new(0.25, COLUMN_HEIGHT, 0.25),
                (COLUMN_MASS, COLUMN_PARTS),
                foot_at + DVec3::Y * top,
            );
            let (Some(span), Some(column)) = (span, column) else { continue };
            let foot = JointDesc::new(JointKind::Fixed, foot_at - ground.1, DVec3::Y * -top, DVec3::Y);
            let head = JointDesc::new(JointKind::Fixed, DVec3::Y * top, DVec3::Y * -(SPAN.y / 2.0), DVec3::Y);
            if let Ok(j) = world.add_joint(ground.0, column, &foot.with_member(held(0.5, 1e18))) {
                out.bases.push(j);
            }
            if let Ok(j) = world.add_joint(column, span, &head.with_member(held(0.5, 1e18))) {
                out.caps.push(j);
            }
            if let Some(&prev) = out.spans.last() {
                let desc = JointDesc::new(JointKind::Fixed, half, -half, DVec3::X).with_member(held(0.4, 1e18));
                if let Ok(j) = world.add_joint(prev, span, &desc) {
                    out.splices.push(j);
                }
            }
            out.spans.push(span);
            out.columns.push(column);
        }
        out
    }

    /// Gives way at `role`: the frame drops it and the world breaks its joint.
    fn give(&mut self, world: &mut World, role: Role) {
        self.frame.remove(role);
        self.dirty = true;
        let joint = match role {
            Role::Base(c) => self.bases.get(c),
            Role::Column(c) | Role::Cap(c) => self.caps.get(c),
            Role::Splice(c) => self.splices.get(c),
            Role::Span => None,
        };
        if let Some(&j) = joint {
            world.break_joint_now(j);
        }
        for &span in &self.spans {
            world.wake(span);
        }
    }

    /// Takes column `c` out: blasted, or folded by buckling, it carries nothing more. Its remains are not modelled.
    fn fold(&mut self, world: &mut World, c: usize) {
        if let Some(&column) = self.columns.get(c) {
            world.remove_body(column);
        }
        for &span in &self.spans {
            world.wake(span);
        }
    }

    /// The 60 Hz damage at `now`: the blast, then, if anything gave way, the frame solved again and checked.
    fn frame(&mut self, world: &mut World, now: f64, resistance: f64) {
        if now >= BLAST && BLASTED.iter().any(|&c| self.bases.get(c).is_some_and(|&j| !world.is_broken(j))) {
            for c in BLASTED {
                if self.bases.get(c).is_some_and(|&j| !world.is_broken(j)) {
                    self.give(world, Role::Base(c));
                    self.fold(world, c);
                }
            }
        }
        if !self.dirty {
            return;
        }
        self.dirty = false;
        // Each member's utilisation, a column's its push over its buckling resistance; only the worst gives way, and
        // the frame is solved again the next frame with it gone: a cascade spread over frames, each step judged on
        // the load path the last one left (a member past its limit in a stale solve may be relieved by the first).
        let mut worst: Option<(f64, Role)> = None;
        for (role, member, load) in self.frame.solve() {
            let utilisation = match role {
                Role::Column(_) => load.axial().value().abs() / resistance,
                Role::Base(_) | Role::Cap(_) | Role::Splice(_) => {
                    member.section.stress(&load, &member.material).utilisation
                }
                Role::Span => 0.0,
            };
            if utilisation >= 1.0 && worst.is_none_or(|(u, _)| utilisation > u) {
                worst = Some((utilisation, role));
            }
        }
        let Some((_, role)) = worst else { return };
        self.give(world, role);
        if let Role::Column(c) = role {
            self.buckled += 1;
            self.fold(world, c);
        }
    }
}

impl Structure {
    /// `lines` girder lines side by side, 6 m apart, the first line's first column standing at `origin`.
    #[must_use]
    pub fn new(world: &mut World, lines: u32, origin: DVec3) -> Self {
        let mut out = Self { lines: Vec::new(), resistance: buckling() };
        let width = 6.0 * f64::from(lines);
        let centre = origin + DVec3::new(120.0, -0.5, width / 2.0);
        let ground = BodyDesc::fixed(cuboid(400.0, 1.0, width + 40.0), Material::STEEL, Pose::at(centre));
        let Ok(ground) = world.add_body(&ground) else { return out };
        for line in 0..lines {
            out.lines.push(Girder::new(world, (ground, centre), origin + DVec3::Z * (6.0 * f64::from(line))));
        }
        out
    }
}

impl Crew for Structure {
    fn load(&mut self, world: &mut World, step: &Step) -> f64 {
        if step.frame() {
            for line in &mut self.lines {
                line.frame(world, step.now.value(), self.resistance);
            }
        }
        0.0
    }

    fn settle(&mut self, _: &World, _: &Step) {}

    fn hash(&self, world: &World, h: &mut Hasher) {
        for line in &self.lines {
            for &j in line.bases.iter().chain(&line.caps).chain(&line.splices) {
                h.u64(u64::from(world.is_broken(j)));
            }
            h.u64(u64::try_from(line.buckled).unwrap_or(0));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&self.lines, "the girder lines")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        part::over(bytes, &mut self.lines, "the girder lines")
    }

    fn count(&self, world: &World, out: &mut Count) {
        for line in &self.lines {
            out.broken += line.caps.iter().chain(&line.splices).filter(|&&j| world.is_broken(j)).count();
            out.buckled += line.buckled;
            out.fallen += line
                .spans
                .iter()
                .filter(|&&b| world.pose(b).is_some_and(|p| p.position.y < line.floor + COLUMN_HEIGHT - 1.0))
                .count();
        }
    }
}

/// DW1 at `scale`: twenty girder lines a unit of scale.
#[must_use]
pub fn dw1(scale: u32) -> Scene {
    let mut scene = Scene::new();
    let structure = Structure::new(scene.world_mut(), 20 * scale.max(1), DVec3::ZERO);
    scene.add(Box::new(structure));
    scene
}
