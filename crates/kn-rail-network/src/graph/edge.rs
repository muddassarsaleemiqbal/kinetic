//! One edge of track and its frame.

use kn_align::{Plan, Profile, Ramp};
use kn_units::{Meters, Radians, RadiansPerMeter};
use libm::{cos, sin, sqrt};
use serde::{Deserialize, Serialize};

/// A length of track.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Edge {
    /// Its centreline in plan.
    pub plan: Plan,
    /// Its height and grade along the plan.
    pub profile: Profile,
    /// Its cant, positive rolling the running plane towards the side positive curvature turns to.
    pub cant: Ramp<Radians>,
    /// Its nominal gauge.
    pub gauge: Meters,
    /// The gauge's widening over nominal along it.
    pub widening: Ramp<Meters>,
    /// Which rail profile it is laid with, as the part catalogue numbers them.
    pub rail: u32,
}

/// The track's frame at a station, in world axes `(x, y, z)` with `y` up.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// The centreline's point on the running plane.
    pub position: [Meters; 3],
    /// The unit tangent, climbing at the grade.
    pub tangent: [f64; 3],
    /// The unit lateral in the running plane, towards the side positive curvature turns to.
    pub lateral: [f64; 3],
    /// The unit normal to the running plane.
    pub up: [f64; 3],
    /// The plan curvature.
    pub curvature: RadiansPerMeter,
    /// The cant.
    pub cant: Radians,
    /// The gauge here.
    pub gauge: Meters,
}

impl Edge {
    /// A straight-graded, uncanted edge of standard form on `plan` from height `height` at grade `grade`.
    #[must_use]
    pub fn level(plan: Plan, height: Meters, grade: f64, gauge: Meters) -> Option<Self> {
        let profile = Profile::new(height, grade, &[kn_align::Grade { length: plan.length(), end: grade }])?;
        Some(Edge {
            plan,
            profile,
            cant: Ramp::constant(Radians::new(0.0)),
            gauge,
            widening: Ramp::constant(Meters::new(0.0)),
            rail: 0,
        })
    }

    /// Its length.
    #[must_use]
    pub fn length(&self) -> Meters {
        self.plan.length()
    }

    /// The frame at `station`, clamped to the edge.
    #[must_use]
    pub fn frame(&self, station: Meters) -> Frame {
        let s = Meters::new(station.value().clamp(0.0, self.length().value()));
        let at = self.plan.sample(s);
        let (height, grade) = self.profile.at(s);
        let [tx, tz] = at.tangent();
        let [nx, nz] = at.normal();
        let norm = sqrt(1.0 + grade * grade);
        let tangent = [tx / norm, grade / norm, tz / norm];
        let lateral0 = [nx, 0.0, nz];
        // up = lateral × tangent: (0, 1, 0) on level track heading +x.
        let up0 = cross(lateral0, tangent);
        let phi = self.cant.at(s).value();
        let (c, sn) = (cos(phi), sin(phi));
        let up = combine(up0, c, lateral0, sn);
        let lateral = combine(lateral0, c, up0, -sn);
        Frame {
            position: [at.pose.x, height, at.pose.z],
            tangent,
            lateral,
            up,
            curvature: at.curvature,
            cant: Radians::new(phi),
            gauge: self.gauge + self.widening.at(s),
        }
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

fn combine(a: [f64; 3], ka: f64, b: [f64; 3], kb: f64) -> [f64; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ka * ax + kb * bx, ka * ay + kb * by, ka * az + kb * bz]
}
