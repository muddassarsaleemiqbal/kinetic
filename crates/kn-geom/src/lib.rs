//! Shapes and their collision geometry (plan, section 19.2: foundation): a body's [`Shape`], the box that bounds
//! it, and the parry collider made from it ([`collider`]). The solvers collide and weigh exactly these shapes, and
//! the game draws them (plan, section 15). A box with a dented face
//! collides as its [`Skin`], a body of several shapes as its [`Parts`].
//!
//! It depends only on `kn-units`, `kn-math` and parry: it is in the foundation layer, below every solver.

mod collider;
mod parts;
mod shape;
mod skin;

pub use collider::collider;
pub use parry3d_f64::shape::SharedShape;
pub use parts::{Part, Parts};
pub use shape::Shape;
pub use skin::Skin;
