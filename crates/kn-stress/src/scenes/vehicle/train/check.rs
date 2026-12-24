//! One body's weld check on a step: its loads in its frame, its elastic modes driven by them, and, when its watch
//! calls for a check, the case to check: the static loads, each mode's motion above its static response added
//! (`damage-wear-structure.md` §7.2 (2), #59). The modes are fed the step's loads as the solver gave them, an impact's
//! impulse included, as its momentum is what sets them ringing; the step of an impact is checked by its
//! energy-equivalent load alone (§7.2 (1)), which stands for the whole response to it. A body's motion starts at
//! rest under its loads (§7.2 (3)).

use kn_math::DVec3;
use kn_physics::{BodyLoad, Pose};
use kn_structure::{Coefficients, DAMPING, PointLoad, Response, SIXTY_HERTZ, Scratch, Watch};
use kn_units::{Newtons, Seconds};

use super::super::groups::{Frames, local_loads, node_loads};
use super::super::impact::{Touch, check_loads};

/// A body's welds to solve directly: its frame, the loads on it, its turning rate and gravity, body frame, and its
/// modes' motion above their static response.
pub(super) type Case = (usize, Vec<PointLoad>, DVec3, DVec3, Vec<f64>);

/// A due body's check: a table case (batched per shared frame) or a direct solve.
pub(super) enum Due {
    Table(usize, Coefficients, Case),
    Direct(usize, Case),
}

/// A body's elastic modes' response, and the frame whose modes it is.
#[derive(Clone, Debug, Default)]
pub(super) struct Motion {
    frame: Option<usize>,
    response: Response,
}

impl Motion {
    /// The response, if it is frame `f`'s.
    pub(super) fn on(&self, f: usize) -> Option<Response> {
        (self.frame == Some(f)).then(|| self.response.clone())
    }

    /// Frame `f`'s modes going on as `response` had them.
    pub(super) const fn resuming(f: usize, response: Response) -> Self {
        Self { frame: Some(f), response }
    }
}

/// What a body is read as on a step: where it is, the loads the solver read on it (its `held` joints' first), its
/// touches, a pull on it, and its turning rate and gravity (world frame).
pub(super) struct Read<'a, K> {
    pub(super) pose: Pose,
    pub(super) read: &'a [BodyLoad],
    pub(super) held: usize,
    pub(super) touches: &'a [Touch<K>],
    pub(super) pulled: Option<BodyLoad>,
    pub(super) omega: DVec3,
    pub(super) g: DVec3,
}

/// Body on frame slot `f` read as `body` for step `step` of length `h`: its modes stepped, and its check if its
/// `watch` calls for one, with the largest load on it.
pub(super) fn assess<K: Copy + PartialEq>(
    (frames, f): (&Frames, usize),
    motion: &mut Motion,
    body: &Read<'_, K>,
    (watch, step, h): (&Watch, u64, Seconds),
    scratch: &mut Scratch,
) -> Option<(Newtons, Due)> {
    let (frame, table) = frames.frame(f)?;
    let modes = frames.modes(f);
    let (loads, impact) = check_loads(frame, body.pose, (body.read, body.held, body.touches), body.pulled, scratch);
    // A body starts its motion (spawned, woken, or on a new frame) at rest under its loads: still, at its static
    // response, not undeformed, which would ring as if they had been dropped on it (§7.2 (3)). So does one whose frame's
    // modes are found only now (`Frames::take_up`).
    let fresh = motion.frame != Some(f) || motion.response.len() != modes.len();
    let turn = body.pose.rotation.inverse();
    let (omega, g) = (turn * body.omega, turn * body.g);
    if !modes.is_empty() {
        let raw = impact.then(|| {
            let mut raw = local_loads(body.pose, body.read);
            raw.extend(body.pulled.map(|l| local_loads(body.pose, &[l])).into_iter().flatten());
            raw
        });
        let fed = raw.as_deref().unwrap_or(&loads);
        // A table's ports carry its body's loads, so their modal forces follow from the coefficients, unspread.
        let forces = match table.and_then(|t| t.coefficients(fed, omega).map(|c| t.modal_forces(&c, modes, omega))) {
            Some(forces) => forces,
            None => {
                let spread = node_loads(frame, fed);
                modes.iter().map(|m| m.force(&spread, omega)).collect()
            }
        };
        if fresh {
            *motion = Motion { frame: Some(f), response: Response::resting_on(modes, &forces) };
        }
        motion.response.drive(modes, &forces, h, DAMPING);
    } else if fresh {
        *motion = Motion { frame: Some(f), response: Response::new(modes) };
    }
    let peak = Newtons::new(loads.iter().map(|l| l.force.length()).fold(0.0, kn_math::det::max));
    if !SIXTY_HERTZ.due(watch, step, peak) {
        return None;
    }
    let excess: Vec<f64> = if impact { Vec::new() } else { motion.response.excess(modes).collect() };
    let Some(table) = table else { return Some((peak, Due::Direct(1, (f, loads, omega, g, excess)))) };
    let loads = table.at_ports(&loads);
    Some((
        peak,
        match table.coefficients(&loads, omega) {
            Some(mut c) => {
                table.excite(&mut c, &excess);
                Due::Table(f, c, (f, loads, omega, g, excess))
            }
            None => Due::Direct(1, (f, loads, omega, g, excess)),
        },
    ))
}

/// Adds each mode's motion `excess` times its member loads to `members` (frame slot `f`'s beams, in order).
pub(super) fn add_motion(frames: &Frames, f: usize, excess: &[f64], members: &mut [kn_structure::JointLoad]) {
    for (mode, &x) in frames.modes(f).iter().zip(excess) {
        for (out, m) in members.iter_mut().zip(mode.members()) {
            out.force += m.force * x;
            out.moment += m.moment * x;
        }
    }
}
