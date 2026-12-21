//! Kelvin wakes acting on other boats (§4.4): a moving hull's wave pattern as a ring buffer of wave packets.
//!
//! A source moving steadily at `U` over deep water leaves behind it, from each point it passed `τ` ago, the waves
//! whose phase speed `U cos θ` keeps pace with it in their direction `θ` from its heading. They travel at their group
//! speed, half that, so they lie on a circle through the point, `d = ½ U τ cos θ`, of wavenumber
//! `k = g / (U cos θ)²`. Every such circle touches the two lines at `arcsin(1/3) = 19.47°` either side of the track,
//! and nowhere outside them: Kelvin's construction of the ship-wave cusp (W. Thomson, Lord Kelvin, "On ship waves",
//! *Proc. Inst. Mech. Eng.*, 1887; M. J. Lighthill, *Waves in Fluids*, Cambridge, 1978).
//!
//! A hull moving faster than [`LEAST_SPEED`] leaves a packet node every [`SPACING`], [`NODES`] of them, each fading
//! out over [`LIFETIME`]. A node's wave at a point is `A G(d − ½ U τ cos θ) cos(k (d − U τ cos θ))`, a Gaussian
//! packet one node's spacing wide moving at the group speed with its crests at the phase speed, spread as `d^{−1/2}`
//! beyond a transverse wavelength. Where neighbouring nodes' circles crowd along the cusp lines their packets add, so
//! the highest wave a boat abeam sees comes as the 19.47° line passes it. The amplitude is the design's
//! `A = √(R_W / (ρ g B))` from the hull's wave-making resistance and beam ([`amplitude`]).
//!
//! Its orbital velocity is the deep-water wave's: `ω η` along the wave's travel and `ω` times the quadrature
//! elevation upward, `ω = √(g k)`. A hull never feels its own wake: [`sample`] leaves out the emitter it is told to.
//! Wakes are summed in their emitters' order, so the sum does not depend on the order the caller holds them in.

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, Newtons, Seconds};

/// The packet nodes a wake keeps.
pub const NODES: usize = 32;
/// The time between nodes, s.
pub const SPACING: f64 = 0.5;
/// How long a node lasts, s.
pub const LIFETIME: f64 = 16.0;
/// The slowest a hull leaves a wake at, m/s.
pub const LEAST_SPEED: f64 = 1.0;

/// One packet node: where the hull was, its heading and speed then, when, and the wave's amplitude.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Node {
    position: DVec3,
    heading: DVec3,
    speed: f64,
    born: f64,
    amplitude: f64,
}

/// One hull's wake.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wake {
    emitter: u32,
    nodes: Vec<Node>,
    next: usize,
    last: Option<f64>,
}

/// What wakes do to the water at a point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WakeSample {
    /// The surface's rise.
    pub height: Meters,
    /// The water's velocity, m/s.
    pub velocity: DVec3,
}

impl Wake {
    /// The wake of hull `emitter`, empty.
    #[must_use]
    pub fn new(emitter: u32) -> Self {
        Self { emitter, nodes: Vec::with_capacity(NODES), next: 0, last: None }
    }

    /// The hull it is the wake of.
    #[must_use]
    pub fn emitter(&self) -> u32 {
        self.emitter
    }

    /// The hull at `position` moving at `velocity` (m/s) at `time`, its waves of `amplitude`: leaves a node when one
    /// is due and it is fast enough.
    pub fn emit(&mut self, position: DVec3, velocity: DVec3, amplitude: Meters, time: Seconds) {
        let t = time.value();
        if self.last.is_some_and(|last| t - last < SPACING * (1.0 - 1e-9)) {
            return;
        }
        let flat = DVec3::new(velocity.x, 0.0, velocity.z);
        let speed = flat.length();
        if speed <= LEAST_SPEED {
            return;
        }
        let node = Node { position, heading: flat / speed, speed, born: t, amplitude: amplitude.value() };
        if let Some(slot) = self.nodes.get_mut(self.next) {
            *slot = node;
        } else {
            self.nodes.push(node);
        }
        self.next = (self.next + 1) % NODES;
        self.last = Some(t);
    }

    /// Forgets every node, as when the hull is moved without travelling.
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.next = 0;
        self.last = None;
    }

    /// The wake at `point` at `time` under `gravity`.
    #[must_use]
    pub fn at(&self, point: DVec3, time: Seconds, gravity: MetersPerSecondSquared) -> WakeSample {
        let g = gravity.value();
        let (mut height, mut velocity) = (0.0, DVec3::ZERO);
        for node in &self.nodes {
            if let Some((eta, v)) = packet(node, point, time.value(), g) {
                height += eta;
                velocity += v;
            }
        }
        WakeSample { height: Meters::new(height), velocity }
    }
}

/// One node's wave at `point` at time `t`: the surface's rise and the water's velocity.
fn packet(node: &Node, point: DVec3, t: f64, g: f64) -> Option<(f64, DVec3)> {
    let age = t - node.born;
    if age <= 0.0 || age > LIFETIME {
        return None;
    }
    let reach = DVec3::new(point.x - node.position.x, 0.0, point.z - node.position.z);
    let d = reach.length();
    let direction = reach.try_normalize()?;
    let cos = direction.dot(node.heading);
    if cos <= 0.0 {
        return None;
    }
    let phase_speed = node.speed * cos;
    let group = 0.5 * phase_speed;
    let k = g / (phase_speed * phase_speed);
    let width = group * SPACING;
    let off = (d - group * age) / width;
    let envelope = det::exp(-0.5 * off * off) / det::sqrt(2.0 * core::f64::consts::PI);
    let transverse = 2.0 * core::f64::consts::PI * node.speed * node.speed / g;
    let spread = det::sqrt(transverse / (transverse + d));
    let fade = det::cos(0.5 * core::f64::consts::PI * age / LIFETIME);
    let size = node.amplitude * envelope * spread * fade * fade;
    let phase = k * (d - phase_speed * age);
    let (eta, quadrature) = (size * det::cos(phase), size * det::sin(phase));
    let omega = det::sqrt(g * k);
    Some((eta, direction * (omega * eta) + DVec3::Y * (omega * quadrature)))
}

/// Every wake's sum at `point` at `time`, leaving out hull `except`'s own, summed in emitter order.
#[must_use]
pub fn sample(
    wakes: &[Wake],
    point: DVec3,
    time: Seconds,
    gravity: MetersPerSecondSquared,
    except: Option<u32>,
) -> WakeSample {
    let mut order: Vec<&Wake> = wakes.iter().filter(|w| Some(w.emitter) != except).collect();
    order.sort_by_key(|w| w.emitter);
    order.iter().fold(WakeSample::default(), |sum, wake| {
        let one = wake.at(point, time, gravity);
        WakeSample {
            height: Meters::new(sum.height.value() + one.height.value()),
            velocity: sum.velocity + one.velocity,
        }
    })
}

/// A hull's wave amplitude from its wave-making resistance `resistance` and `beam`: `√(R_W / (ρ g B))`.
#[must_use]
pub fn amplitude(
    resistance: Newtons,
    beam: Meters,
    density: KilogramsPerCubicMeter,
    gravity: MetersPerSecondSquared,
) -> Meters {
    let weight = density.value() * gravity.value() * beam.value();
    Meters::new(if weight > 0.0 { det::sqrt(resistance.value().max(0.0) / weight) } else { 0.0 })
}

#[cfg(test)]
mod tests;
