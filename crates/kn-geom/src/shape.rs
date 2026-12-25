//! A body's shape: what it collides with and what its mass and inertia are computed from.

use kn_math::DVec3;
use kn_units::{CubicMeters, Meters};

/// A body's collision and mass shape, centred on the body's origin.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Shape {
    /// A box with these half extents along its local x, y and z.
    Box {
        /// Half the size along each local axis, in metres.
        half_extents: DVec3,
    },
    /// A sphere.
    Sphere {
        /// Its radius.
        radius: Meters,
    },
    /// A capsule along its local x axis: a cylinder of `half_length` each side of the centre, capped by hemispheres.
    Capsule {
        /// Half the cylinder's length (not counting the caps).
        half_length: Meters,
        /// The radius of the cylinder and the caps.
        radius: Meters,
    },
    /// A box whose edges and corners are rounded: every point within `radius` of the box that much smaller all round. A
    /// boot's sole, a seat's cushion, a cast housing.
    RoundBox {
        /// Half its whole size along each local axis, in metres.
        half_extents: DVec3,
        /// Its edges' radius: at most the smallest half extent.
        radius: Meters,
    },
    /// A solid prism whose cross-section across its local z is a trapezoid: as wide as `2 half_extents.x` at its
    /// `-y` face and `2 taper` narrower at its `+y` face, `2 half_extents.y` tall and `2 half_extents.z` deep. An
    /// arch's voussoir, a ramp, a plough's share, a bucket's tooth. Its origin is its centre of mass, which lies
    /// toward the wide face, not the middle of its height: [`Shape::centroid_rise`] gives how far.
    ///
    /// Three things still treat a wedge as nothing, each by a `let Shape::Box ... else` of its own
    /// and each silently: `kn_geom::Skin::fits`, so a wedge takes no dent; `find_surfaces` in
    /// `kn-implicit`'s solver, so a rope finds no surface on a fixed wedge; and `box_face` in
    /// `kn-contact`'s `narrow/side.rs`, which left two wedges resting exactly face to face with no
    /// face to push along and was what made the stone arch fall too soon (§1482 and after). The
    /// first two are limits nothing needs yet; whoever builds a wedge ramp or a dented wedge should
    /// start there.
    Wedge {
        /// Half the wide face's width, half the height and half the depth, in metres.
        half_extents: DVec3,
        /// How much narrower each side of the `+y` face is: from nothing, a box, to `half_extents.x`, a knife edge.
        taper: Meters,
    },
    /// A solid cylinder along its local x axis: a disc, a shaft, a gear's blank.
    Cylinder {
        /// Half its length.
        half_length: Meters,
        /// Its radius.
        radius: Meters,
    },
}

impl Shape {
    /// A box from its full size along x, y and z.
    #[must_use]
    pub fn cuboid(size: DVec3) -> Self {
        Self::Box { half_extents: size * 0.5 }
    }

    /// The volume.
    #[must_use]
    pub fn volume(&self) -> CubicMeters {
        let pi = core::f64::consts::PI;
        CubicMeters::new(match *self {
            Self::Box { half_extents: h } => 8.0 * h.x * h.y * h.z,
            Self::Sphere { radius } => 4.0 / 3.0 * pi * radius.value() * radius.value() * radius.value(),
            Self::Capsule { half_length, radius } => {
                let (l, r) = (2.0 * half_length.value(), radius.value());
                pi * r * r * l + 4.0 / 3.0 * pi * r * r * r
            }
            Self::Cylinder { half_length, radius } => pi * radius.value() * radius.value() * 2.0 * half_length.value(),
            // A trapezoid of height `2h` between widths `2a` and `2(a − t)`, `2c` deep.
            Self::Wedge { half_extents: h, taper } => 4.0 * h.y * h.z * (2.0 * h.x - taper.value()),
            // Steiner's formula for a box grown by `r` all round.
            Self::RoundBox { radius, .. } => {
                let (c, r) = (self.core(), radius.value());
                let faces = 8.0 * (c.x * c.y + c.y * c.z + c.z * c.x);
                8.0 * c.x * c.y * c.z + faces * r + 2.0 * pi * r * r * (c.x + c.y + c.z) + 4.0 / 3.0 * pi * r * r * r
            }
        })
    }

    /// Half the size of what a shape is grown from by its radius: a round box's inner box; for any other its bounds.
    #[must_use]
    pub fn core(&self) -> DVec3 {
        match *self {
            Self::RoundBox { half_extents, radius } => (half_extents - DVec3::splat(radius.value())).max(DVec3::ZERO),
            _ => self.local_half_extents(),
        }
    }

    /// How far a wedge's centre of mass lies from the middle of its height, toward its wide face (so a negative
    /// number along its own y), m; zero for every other shape. A trapezoid of height `H` between parallel sides `w1`
    /// at the bottom and `w2` at the top has its centroid `H (w1 + 2 w2) / (3 (w1 + w2))` up from the bottom
    /// (Beer & Johnston, *Vector Mechanics for Engineers*, the composite-area method), so it sits below the middle
    /// whenever the top is the narrow one.
    #[must_use]
    pub fn centroid_rise(&self) -> f64 {
        match *self {
            Self::Wedge { half_extents: h, taper } => {
                let (wide, narrow) = (2.0 * h.x, 2.0 * (h.x - taper.value()));
                let total = wide + narrow;
                if total <= 0.0 { 0.0 } else { 2.0 * h.y * (wide + 2.0 * narrow) / (3.0 * total) - h.y }
            }
            _ => 0.0,
        }
    }

    /// The half extents of the box that bounds the shape in its own axes.
    #[must_use]
    pub fn local_half_extents(&self) -> DVec3 {
        match *self {
            Self::Box { half_extents } | Self::RoundBox { half_extents, .. } => half_extents,
            Self::Sphere { radius } => DVec3::splat(radius.value()),
            Self::Capsule { half_length, radius } => {
                DVec3::new(half_length.value() + radius.value(), radius.value(), radius.value())
            }
            Self::Cylinder { half_length, radius } => DVec3::new(half_length.value(), radius.value(), radius.value()),
            // About its centre of mass, so its height reaches farther on the side the centroid moved away from.
            Self::Wedge { half_extents, .. } => half_extents + DVec3::new(0.0, self.centroid_rise().abs(), 0.0),
        }
    }
}
