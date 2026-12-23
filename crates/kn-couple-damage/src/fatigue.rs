//! Welds that tire of the loads a machine really carries (`damage-wear-structure.md` §5, §7.2): a welded group is one
//! rigid body in the world, its welds a frame ([`WeldedFrame`]), and after each world step the loads on the body, its joints'
//! and contacts' and what else is given, become the stress at each watched weld toe ([`StressHistory`]) and the next
//! sample of its rainflow count ([`HotSpot`]).
//!
//! Every step is sampled, not every fourth as the design has it: a chassis or a boom rings at 6 to 25 Hz, and at 60 Hz a
//! 25 Hz swing would be read 2.4 times a turn, up to a fifth of its range missed and its damage halved. A body asleep
//! keeps its loads, so its stress stands still and is not read.

use kn_fatigue::{Detail, HotSpot, Stage};
use kn_math::{DMat3, DVec3};
use kn_physics::{BodyId, BodyLoad, Member, World};
use kn_structure::{
    Beam, DAMPING, Frame, Influence, JointLoad, Load, Mode, Node, PointLoad, Scratch, StressHistory, Toe,
};
use kn_units::{KilogramMetersSquared, Kilograms, Pascals, RadiansPerSecond};

/// The modes looked for: all but the last ring, the last sets how fast the rest answers.
const MODES: usize = 4;
/// How many times the group's own mass and inertia a firm hold has: enough that it stays where it is.
const FIRM: f64 = 1e3;

/// What a welded group is held by at a port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hold {
    /// Nothing that weighs: a hook's rope, a wheel on its spring. The group moves there as its modes would have it.
    Loose,
    /// A pin in something far heavier, about the frame's axis of this number (0 to 2): it may turn there, not move.
    Pin(usize),
    /// Bolted or welded to something far heavier: it may do neither.
    Firm,
}

/// A place joints or ropes hold a welded group, in its frame's coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Port {
    /// Where.
    pub at: DVec3,
    /// By what.
    pub hold: Hold,
}

/// What the group's own motion drives a mode by.
#[derive(Clone, Copy, Debug)]
struct Driving {
    /// Its force for a unit of the group's acceleration at its centre and of its turning's, less.
    linear: DVec3,
    angular: DVec3,
    /// `Σ m φ rᵀ`, from which its force from turning steadily.
    spread: DMat3,
}

/// A welded group's frame as its body's fatigue reads it: shared by every body welded alike and held alike.
#[derive(Debug)]
pub struct WeldedFrame {
    frame: Frame,
    modes: Vec<Mode>,
    /// Each mode's.
    driving: Vec<Driving>,
    /// The frame's loads for a unit at each of its ports; without one each step is solved.
    table: Option<Influence>,
    mass: f64,
    centre: DVec3,
    inertia: DMat3,
}

impl WeldedFrame {
    /// The fatigue model of the group of `nodes` and `beams`, in its body's axes from the body's centre, its masses the
    /// body's. A load at one of `ports` is read from a table, any other solved for (`kn_structure::Influence`; a port on
    /// a node is refused, and then every load is solved for).
    ///
    /// The group rings as it is held: a boom pinned at its foot swings at a sixth of the frequency it would have flying
    /// free. So its modes are found with [`FIRM`] times its mass at the node nearest each port that holds it, and are
    /// driven by its body's own acceleration as a building is by the ground's (Chopra, *Dynamics of Structures*, 4th
    /// ed., 2012, §13.1).
    ///
    /// # Errors
    ///
    /// The frame's own ([`Frame::new`]).
    pub fn new(nodes: Vec<Node>, beams: &[Beam], ports: &[Port]) -> Result<Self, kn_sparse::SolveError> {
        let mass: f64 = nodes.iter().map(|n| n.mass.value()).sum();
        let centre = nodes.iter().map(|n| n.at * n.mass.value()).sum::<DVec3>() / mass;
        let own = |n: &Node| {
            let [x, y, z] = n.inertia.map(KilogramMetersSquared::value);
            DVec3::new(x, y, z)
        };
        let inertia = nodes.iter().fold(DMat3::ZERO, |sum, n| {
            let r = n.at - centre;
            let square = DMat3::from_diagonal(DVec3::splat(r.length_squared())) - outer(r, r);
            sum + DMat3::from_diagonal(own(n)) + square * n.mass.value()
        });
        let frame = Frame::new(nodes.clone(), beams)?;
        let mut held = nodes.clone();
        let most = inertia.x_axis.x.max(inertia.y_axis.y).max(inertia.z_axis.z);
        for port in ports {
            let free = match port.hold {
                Hold::Loose => continue,
                Hold::Pin(axis) => Some(axis),
                Hold::Firm => None,
            };
            if let Some(n) = held.get_mut(frame.nearest(port.at)) {
                n.mass += Kilograms::new(FIRM * mass);
                for (_, about) in n.inertia.iter_mut().enumerate().filter(|(i, _)| free != Some(*i)) {
                    *about += KilogramMetersSquared::new(FIRM * most);
                }
            }
        }
        let modes = Frame::new(held, beams)?.modes(MODES, &mut Scratch::default());
        let driving = modes.iter().map(|mode| {
            let (mut linear, mut angular, mut spread) = (DVec3::ZERO, DVec3::ZERO, DMat3::ZERO);
            for (i, n) in nodes.iter().enumerate() {
                let ((u, t), r, m) = (mode.shape(i), n.at - centre, n.mass.value());
                linear += u * m;
                angular += r.cross(u * m) + own(n) * t;
                spread += outer(u, r) * m;
            }
            Driving { linear, angular, spread }
        });
        let driving = driving.collect();
        let at: Vec<DVec3> = ports.iter().map(|p| p.at).collect();
        let table = Influence::new(&frame, &at, Vec::new(), &[]).ok();
        Ok(Self { frame, modes, driving, table, mass, centre, inertia })
    }

    /// Its modes' natural frequencies, lowest first, those it rings at and the one the rest answers at.
    pub fn frequencies(&self) -> impl Iterator<Item = RadiansPerSecond> + '_ {
        self.modes.iter().map(Mode::omega)
    }

    /// Each of `beams`' load at its middle with `loads` (frame coordinates) held and the frame turning at `omega`, and
    /// each mode's force.
    fn read(&self, loads: &[PointLoad], omega: DVec3, beams: &[usize]) -> (Vec<JointLoad>, Vec<f64>) {
        let table = self.table.as_ref().and_then(|t| Some((t, t.coefficients(loads, omega)?)));
        let moved = table.as_ref().map(|(t, _)| t.at_ports(loads));
        let loads = moved.as_deref().unwrap_or(loads);
        let mut spread: Vec<Load> = Vec::new();
        for l in loads {
            self.frame.spread(l.at, l.force, l.moment, &mut spread);
        }
        let statics = if let Some((table, c)) = table {
            beams.iter().map(|&b| table.load(b, &c)).collect()
        } else {
            let (all, _) = self.frame.member_loads(&spread, (omega, DVec3::ZERO), &mut Scratch::default());
            beams.iter().map(|&b| all.get(b).copied().unwrap_or_default()).collect()
        };
        // The body's own acceleration under these loads: gravity pulls every part alike, so bends nothing.
        let force: DVec3 = loads.iter().map(|l| l.force).sum();
        let moment: DVec3 = loads.iter().map(|l| (l.at - self.centre).cross(l.force) + l.moment).sum();
        let (linear, angular) =
            (force / self.mass, self.inertia.inverse() * (moment - omega.cross(self.inertia * omega)));
        let forces = self
            .modes
            .iter()
            .zip(&self.driving)
            .map(|(mode, d)| {
                let applied: f64 = spread
                    .iter()
                    .map(|l| {
                        let (u, t) = mode.shape(l.node);
                        l.force.dot(u) + l.moment.dot(t)
                    })
                    .sum();
                let trace = d.spread.x_axis.x + d.spread.y_axis.y + d.spread.z_axis.z;
                let turning = omega.length_squared() * trace - omega.dot(d.spread * omega);
                applied - d.linear.dot(linear) - d.angular.dot(angular) + turning
            })
            .collect();
        (statics, forces)
    }
}

/// `member` with a fatigue crack across it at `stage` (`damage-wear-structure.md` §5.3): the section it has left bears bending as its
/// stiffness falls, and its metal gives at the share of its strength the crack leaves, so its loads break it at both. A member that has
/// broken through keeps a thousandth, which [`World::set_joint_member`] takes and any load breaks.
#[must_use]
pub fn cracked(member: Member, stage: Stage) -> Member {
    let left = (stage.stiffness() * stage.strength()).max(1e-3);
    let mut out = member;
    out.material.youngs_modulus = member.material.youngs_modulus * stage.stiffness().max(1e-3);
    out.material.yield_strength = member.material.yield_strength * left;
    out.material.ultimate_strength = member.material.ultimate_strength * left;
    out
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// A body's welds and how far each has tired.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct WeldFatigue {
    body: BodyId,
    /// Each watched toe's hot-spot, in the order given.
    pub spots: Vec<HotSpot>,
    history: StressHistory,
    beams: Vec<usize>,
}

impl WeldFatigue {
    /// Watches `welds` of `body`, welded as `welded`: each a toe and its detail, sound. `None` if a toe is on no beam.
    #[must_use]
    pub fn new(body: BodyId, welded: &WeldedFrame, welds: &[(Toe, Detail)]) -> Option<Self> {
        let toes: Vec<Toe> = welds.iter().map(|w| w.0).collect();
        let history = StressHistory::new(&welded.frame, &welded.modes, &toes);
        (history.toes().count() == toes.len()).then(|| Self {
            body,
            spots: welds.iter().map(|w| HotSpot::new(w.1)).collect(),
            history,
            beams: toes.iter().map(|t| t.beam).collect(),
        })
    }

    /// After a step of `world`: the loads on the body over it, with `pulls` (world frame) for the forces applied to it
    /// that no joint or contact carries, taken to each toe's stress and counted. Gives the stresses, none for a body
    /// asleep or gone.
    pub fn sample(&mut self, world: &World, welded: &WeldedFrame, pulls: &[BodyLoad]) -> &[Pascals] {
        let (Some(pose), Some((_, omega))) = (world.pose(self.body), world.velocity(self.body)) else { return &[] };
        if world.is_asleep(self.body) {
            return &[];
        }
        let mut loads = Vec::new();
        world.body_loads(self.body, &mut loads);
        let turn = pose.rotation.inverse();
        let local: Vec<PointLoad> = loads
            .iter()
            .chain(pulls)
            .map(|l| PointLoad { at: turn * (l.at - pose.position), force: turn * l.force, moment: turn * l.moment })
            .collect();
        let (statics, forces) = welded.read(&local, turn * omega, &self.beams);
        let beams = &self.beams;
        let at =
            |b: usize| beams.iter().position(|&k| k == b).and_then(|i| statics.get(i)).copied().unwrap_or_default();
        let stresses = self.history.step(&welded.modes, (at, &forces), world.settings().step, DAMPING);
        for (spot, &stress) in self.spots.iter_mut().zip(stresses) {
            spot.sample(stress);
        }
        stresses
    }
}
