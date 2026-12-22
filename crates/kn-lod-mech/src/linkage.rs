//! How a suspension moves: the bodies between a vehicle's frame and its wheels, the joints between them, and where all
//! of them stand and how fast they go for each travel of its wheels (`docs/design/lod-mechanical.md` §5.2).
//!
//! The linkage is taken as its joints make it, whatever kind it is: each joint gives the rows of relative motion it
//! forbids, and each wheel one more, its hub's height along its travel. Of the motions these allow, the parts take the
//! one of least kinetic energy (Gauss's principle: a motion nothing drives, a strut's rod turning on its own axis,
//! stays still), which is a least-squares problem in the metric of the parts' masses; the position is found by
//! Newton's method on the same rows (Haug, *Computer Aided Kinematics and Dynamics of Mechanical Systems*, 1989,
//! chapters 3 and 4). Everything is in the frame's own axes, the frame standing still.

mod give;

use kn_math::{DQuat, DVec3};
use kn_physics::{JointDesc, JointKind, Pose};

/// Newton's steps at most, and how nearly the joints must then meet (m and rad).
const STEPS: usize = 24;
const CLOSED: f64 = 1e-10;
/// The farthest a wheel is moved at once, m, so that Newton's method starts near its answer.
const STRIDE: f64 = 0.02;

/// A part of the linkage: its mass (kg), principal inertia (kg·m²) and where it stood when it was read.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Part {
    pub mass: f64,
    pub inertia: DVec3,
    pub pose: Pose,
}

/// A joint of the linkage between two parts, or a part and the frame (`None`).
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Pin {
    pub parent: Option<usize>,
    pub child: Option<usize>,
    pub desc: JointDesc,
}

/// A wheel's hub: a point of one part, whose place along `axis` (of any length) is the wheel's travel.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Hub {
    pub part: usize,
    pub point: DVec3,
    pub axis: DVec3,
}

/// A velocity: a turn and its centre's motion.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Twist {
    pub turn: DVec3,
    pub carry: DVec3,
}

impl Twist {
    /// The power of `self` as a wrench (moment, force) on the motion `v`.
    fn dot(self, v: Self) -> f64 {
        self.turn.dot(v.turn) + self.carry.dot(v.carry)
    }

    /// The velocity of the point at `arm` from the centre.
    pub(crate) fn at(self, arm: DVec3) -> DVec3 {
        self.carry + self.turn.cross(arm)
    }
}

/// One row: what it reads of each of its parts' motion, and how far it stands from zero.
struct Row {
    on: [Option<(usize, Twist)>; 2],
    off: f64,
}

/// The bodies between a frame and its wheels.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Linkage {
    pub parts: Vec<Part>,
    pub pins: Vec<Pin>,
    pub hubs: Vec<Hub>,
}

impl Linkage {
    /// The poses the parts were read at.
    pub(crate) fn read(&self) -> Vec<Pose> {
        self.parts.iter().map(|p| p.pose).collect()
    }

    /// Each hub's travel with the parts at `poses`, m.
    pub(crate) fn travels(&self, poses: &[Pose]) -> Vec<f64> {
        self.hubs.iter().map(|h| stands(poses, Some(h.part)).transform_point(h.point).dot(h.axis)).collect()
    }

    /// Where the parts stand with the hubs at `travels`, from where they stand at `from`; `None` where the joints do not
    /// reach.
    pub(crate) fn at(&self, from: &[Pose], travels: &[f64]) -> Option<Vec<Pose>> {
        let start = self.travels(from);
        let far = start.iter().zip(travels).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        let strides = kn_math::det::max((far / STRIDE).ceil(), 1.0);
        let mut poses = from.to_vec();
        let mut done = 0.0;
        while done < strides {
            done += 1.0;
            let share = done / strides;
            let aim: Vec<f64> = start.iter().zip(travels).map(|(a, b)| a + (b - a) * share).collect();
            poses = self.close(poses, &aim)?;
        }
        Some(poses)
    }

    /// Newton's method from `poses` onto the joints and the hubs' `travels`.
    fn close(&self, mut poses: Vec<Pose>, travels: &[f64]) -> Option<Vec<Pose>> {
        for _ in 0..STEPS {
            let rows = self.rows(&poses, travels);
            if rows.iter().all(|r| r.off.abs() < CLOSED) {
                return Some(poses);
            }
            let wanted: Vec<f64> = rows.iter().map(|r| -r.off).collect();
            let moves = self.least(&poses, &rows, &wanted)?;
            for (pose, v) in poses.iter_mut().zip(moves) {
                pose.position += v.carry;
                pose.rotation = (DQuat::from_scaled_axis(v.turn) * pose.rotation).normalize();
            }
        }
        None
    }

    /// Each hub's motion of the linkage: every part's velocity with that hub travelling at 1 m/s and the others still.
    pub(crate) fn motions(&self, poses: &[Pose]) -> Option<Vec<Vec<Twist>>> {
        let rows = self.rows(poses, &self.travels(poses));
        let first = rows.len() - self.hubs.len();
        (0..self.hubs.len())
            .map(|h| {
                let wanted: Vec<f64> = (0..rows.len()).map(|r| if r == first + h { 1.0 } else { 0.0 }).collect();
                self.least(poses, &rows, &wanted)
            })
            .collect()
    }

    /// The parts' motion of least kinetic energy that gives each row its `wanted` rate: `v = M⁻¹ Jᵀ λ`, `J M⁻¹ Jᵀ λ =
    /// wanted`, rows that depend on others dropped (`kn_constraint::solve_symmetric`).
    fn least(&self, poses: &[Pose], rows: &[Row], wanted: &[f64]) -> Option<Vec<Twist>> {
        let n = rows.len();
        // Each row's answer in the parts it acts on.
        let answer = |r: &Row| r.on.map(|side| side.map(|(p, w)| (p, self.answer(p, poses, w))));
        let answers: Vec<_> = rows.iter().map(answer).collect();
        let mut m = vec![0.0; n * n];
        for (i, a) in answers.iter().enumerate() {
            for (j, row) in rows.iter().enumerate().take(i + 1) {
                let mut sum = 0.0;
                for (p, v) in a.iter().flatten() {
                    sum += row.on.iter().flatten().filter(|(q, _)| q == p).map(|(_, w)| w.dot(*v)).sum::<f64>();
                }
                if let Some(slot) = m.get_mut(i * n + j) {
                    *slot = sum;
                }
            }
        }
        let own: Vec<f64> = (0..n).filter_map(|i| m.get(i * n + i).copied()).collect();
        let mut lambda = wanted.to_vec();
        if !kn_constraint::solve_symmetric(&mut m, &mut lambda, &own, n) {
            return None;
        }
        let mut out = vec![Twist::default(); self.parts.len()];
        for (a, l) in answers.iter().zip(lambda) {
            for (p, v) in a.iter().flatten() {
                if let Some(slot) = out.get_mut(*p) {
                    slot.turn += v.turn * l;
                    slot.carry += v.carry * l;
                }
            }
        }
        Some(out)
    }

    /// The velocity a wrench `w` for a second gives part `p` free.
    fn answer(&self, p: usize, poses: &[Pose], w: Twist) -> Twist {
        let Some(part) = self.parts.get(p) else { return Twist::default() };
        let r = stands(poses, Some(p)).rotation;
        Twist { turn: r * ((r.inverse() * w.turn) / part.inertia), carry: w.carry / part.mass }
    }

    /// Every joint's rows and then one a hub, with the parts at `poses` and the hubs wanted at `travels`.
    fn rows(&self, poses: &[Pose], travels: &[f64]) -> Vec<Row> {
        let mut out = Vec::new();
        for pin in &self.pins {
            self.pin_rows(pin, poses, &mut out);
        }
        for (h, travel) in self.hubs.iter().zip(travels) {
            let pose = stands(poses, Some(h.part));
            let at = pose.transform_point(h.point);
            let reads = Twist { turn: (at - pose.position).cross(h.axis), carry: h.axis };
            out.push(Row { on: [Some((h.part, reads)), None], off: at.dot(h.axis) - travel });
        }
        out
    }

    /// The rows of one joint: the relative motions its kind forbids. A bushing holds as a ball does, its rubber's give
    /// left out, and a worn pin or ball as a new one, its play left out.
    fn pin_rows(&self, pin: &Pin, poses: &[Pose], out: &mut Vec<Row>) {
        let frames = Frames::of(pin, poses);
        let Frames { parent, child, .. } = frames;
        let axes = [DVec3::X, DVec3::Y, DVec3::Z].map(|a| parent.rotation * a);
        let apart = child.position - parent.position;
        let turned = parent.rotation * kn_math::rotation_vector(parent.rotation.inverse() * child.rotation);
        let leans = axes[0].cross(child.rotation * DVec3::X);
        let (lines, turns, lean): (&[usize], &[usize], DVec3) = match pin.desc.kind {
            JointKind::Fixed => (&[0, 1, 2], &[0, 1, 2], turned),
            JointKind::Hinge { .. } | JointKind::Pin { .. } => (&[0, 1, 2], &[1, 2], leans),
            JointKind::Slider { .. } => (&[1, 2], &[0, 1, 2], turned),
            JointKind::Ball | JointKind::Socket { .. } | JointKind::Bushing(_) => (&[0, 1, 2], &[], DVec3::ZERO),
        };
        for n in lines.iter().filter_map(|&k| axes.get(k)) {
            out.push(Row { on: frames.reads(pin, |arm| Twist { turn: arm.cross(*n), carry: *n }), off: apart.dot(*n) });
        }
        for n in turns.iter().filter_map(|&k| axes.get(k)) {
            out.push(Row { on: frames.reads(pin, |_| Twist { turn: *n, carry: DVec3::ZERO }), off: lean.dot(*n) });
        }
    }
}

/// A joint's two frames in the vehicle's frame, and its point's arm from each side's centre.
#[derive(Clone, Copy)]
pub(crate) struct Frames {
    pub parent: Pose,
    pub child: Pose,
    arms: [DVec3; 2],
}

impl Frames {
    pub(crate) fn of(pin: &Pin, poses: &[Pose]) -> Self {
        let (a, b) = (stands(poses, pin.parent), stands(poses, pin.child));
        let parent = a.compose(&Pose::new(pin.desc.anchor_parent, pin.desc.frame_parent));
        let child = b.compose(&Pose::new(pin.desc.anchor_child, pin.desc.frame_child));
        // Both read at the child's point: a slider's lies along its axis from the parent's.
        Self { parent, child, arms: [child.position - a.position, child.position - b.position] }
    }

    /// What a row reads of the child's motion less the parent's, `with` giving it from the arm.
    fn reads(&self, pin: &Pin, with: impl Fn(DVec3) -> Twist) -> [Option<(usize, Twist)>; 2] {
        let [a, b] = self.arms;
        let minus = |t: Twist| Twist { turn: -t.turn, carry: -t.carry };
        [pin.parent.map(|p| (p, minus(with(a)))), pin.child.map(|c| (c, with(b)))]
    }

    /// The child's motion past the parent at the joint in the motion `v`: its turn and its point's velocity.
    pub(crate) fn past(&self, pin: &Pin, v: &[Twist]) -> Twist {
        let of = |side: Option<usize>| side.and_then(|p| v.get(p)).copied().unwrap_or_default();
        let (a, b) = (of(pin.parent), of(pin.child));
        let [arm_a, arm_b] = self.arms;
        Twist { turn: b.turn - a.turn, carry: b.at(arm_b) - a.at(arm_a) }
    }
}

/// Where a part stands, the frame at the origin.
fn stands(poses: &[Pose], part: Option<usize>) -> Pose {
    part.and_then(|p| poses.get(p)).copied().unwrap_or(Pose::IDENTITY)
}
