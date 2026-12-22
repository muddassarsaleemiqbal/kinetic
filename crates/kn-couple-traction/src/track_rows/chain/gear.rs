//! What a link chain is made of and what it runs round, in the track's plane: `x` forward along the frame, `y` up, both
//! from the mount's origin, the chain's middle plane at `z` 0.

use kn_math::DVec3;
use kn_physics::{BodyId, JointId};
use kn_track::running::{Circle, Recoil, Sprocket, Tread};
use kn_track::shoe::Plate;

/// Where the running gear hangs: the frame, the track's axes in it and the sprocket that drives the chain.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mount {
    /// The track frame (or the machine's body, where the track hangs on it).
    pub frame: BodyId,
    /// The origin of the track's plane, in the frame's own frame.
    pub origin: DVec3,
    /// Forward along the track, in the frame's own frame.
    pub heading: DVec3,
    /// Up from the ground run, in the frame's own frame, square to `heading`.
    pub up: DVec3,
    /// The sprocket's body, its centre on the chain's middle plane.
    pub sprocket: BodyId,
    /// The sprocket's hinge on the frame.
    pub hub: JointId,
    /// The way to the first gullet's middle from the sprocket's centre, in the sprocket's own frame.
    pub gullet: DVec3,
}

/// One link: a shoe on its two rails, `x` along it from its rear pin to its front pin going clockwise round the loop
/// (forward over the top), `y` out from the loop, its origin its centre of mass.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Link {
    /// The distance between its pins, m.
    pub pitch: f64,
    /// Its mass, kg, with its shoe, rails, bush and pin.
    pub mass: f64,
    /// Its principal moments of inertia, kg m².
    pub inertia: [f64; 3],
    /// How far its centre of mass lies out from the line of its pins, m.
    pub centre: f64,
    /// How far its rails' running faces lie in from the line of its pins, m.
    pub rail: f64,
    /// How far each rail stands to the side of its middle, m, and a rail's width, m.
    pub rails: [f64; 2],
    /// How far its shoe's bottom face lies out from the line of its pins, m.
    pub sole: f64,
    /// Its pin's drag in its bush, N m s/rad ([`pin_drag`]).
    pub pin: f64,
    /// How far a link bends back on the next, away from the wheels, before its shoe's grouser meets the next shoe's
    /// overlap (US 4,036,538, which cushions that knock), rad.
    pub back: f64,
}

/// The drag of each pin in its bush, N m s/rad, that gives a track carrying `load` newtons round wheels of `radius`
/// metres the part of the running gear's resistance that grows with speed: Bekker's `W (222 + 3 V)` N, `W` in tonnes and
/// `V` in km/h (Bekker, *Introduction to Terrain-Vehicle Systems*, 1969; Wong, *Theory of Ground Vehicles*, 4th ed.,
/// 2008, eq. 4.30). A pin turns as its links come onto a wheel and off it, four times a round of the loop and each time
/// at `v / r`, so four pins are always turning and take `4 c v² / r²`; the part that does not grow is the rollers' own
/// ([`Roller::drag`]).
#[must_use]
pub fn pin_drag(load: f64, radius: f64) -> f64 {
    // 3 N a tonne and km/h, as N s/m a newton of load.
    let grows = 3.0 * 3.6 / (1_000.0 * 9.806_65);
    0.25 * grows * load.max(0.0) * radius * radius
}

/// A wheel the links run round: its centre in the track's plane, and its tread.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Roller {
    /// Its centre, `x` and `y`, m.
    pub at: [f64; 2],
    /// Its tread and flanges.
    pub tread: Tread,
    /// Its bearing's drag at the tread over its load: `μ d / D` for the bearing's friction and its shaft's diameter over
    /// the tread's (`kn_track::running::roller_bearing`); the rail's own friction for a seized one.
    pub drag: f64,
}

/// A track's running gear and its chain.
#[derive(Clone, Debug, PartialEq)]
pub struct Chain {
    /// The links.
    pub link: Link,
    /// How many.
    pub count: u32,
    /// The shoes.
    pub plate: Plate,
    /// The sprocket's teeth.
    pub sprocket: Sprocket,
    /// The front idler where its grease cylinder holds it, the recoil spring at its preload.
    pub idler: Roller,
    /// The idler's mass, kg, with its yoke.
    pub idler_mass: f64,
    /// The recoil spring behind it.
    pub recoil: Recoil,
    /// The carrier rollers under the top run, rear to front.
    pub carriers: Vec<Roller>,
    /// The rollers on the ground run, front to rear.
    pub rollers: Vec<Roller>,
}

impl Chain {
    /// The circles the pins stand on round the running gear, clockwise from the sprocket, its centre at `hub`: on a wheel the chain wraps,
    /// chords whose rails touch the tread; on the rollers it passes straight over, the rail's height off the tread.
    pub(super) fn circles(&self, hub: [f64; 2]) -> Vec<Circle> {
        let straight = |r: &Roller| Circle { centre: r.at, radius: r.tread.radius + self.link.rail };
        let wrapped = libm::hypot(self.idler.tread.radius + self.link.rail, 0.5 * self.link.pitch);
        let over = |r: &Roller| Circle {
            centre: r.at,
            radius: libm::hypot(r.tread.radius + self.link.rail, 0.5 * self.link.pitch),
        };
        let mut round = vec![Circle { centre: hub, radius: self.sprocket.radius }];
        round.extend(self.carriers.iter().map(over));
        round.push(Circle { centre: self.idler.at, radius: wrapped });
        round.extend(self.rollers.iter().map(straight));
        round
    }
}
