//! The determinism hash: FNV-1a (Fowler, Noll & Vo) over the bits of every pose, velocity and potential, so two runs
//! that differ in any bit anywhere give different hashes.

use kn_math::DVec3;
use kn_net::{Network, Scalar};
use kn_physics::World;

/// An FNV-1a 64-bit hash being built.
#[derive(Clone, Copy, Debug)]
pub struct Hasher(u64);

impl Default for Hasher {
    fn default() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
}

impl Hasher {
    /// Adds 64 bits.
    pub fn u64(&mut self, x: u64) {
        for byte in x.to_le_bytes() {
            self.0 ^= u64::from(byte);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }

    /// Adds a number's bits.
    pub fn f64(&mut self, x: f64) {
        self.u64(x.to_bits());
    }

    /// Adds a vector's bits.
    pub fn vec(&mut self, v: DVec3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }

    /// Adds every body's pose and velocity.
    pub fn world(&mut self, world: &World) {
        for b in world.bodies() {
            if let Some(p) = world.pose(b) {
                self.vec(p.position);
                self.f64(p.rotation.x);
                self.f64(p.rotation.y);
                self.f64(p.rotation.z);
                self.f64(p.rotation.w);
            }
            if let Some((v, w)) = world.velocity(b) {
                self.vec(v);
                self.vec(w);
            }
        }
    }

    /// Adds every node's potential.
    pub fn network<S: Scalar>(&mut self, net: &Network<S>) {
        for node in net.nodes() {
            let [re, im] = net.potential(node).parts();
            self.f64(re);
            self.f64(im);
        }
    }

    /// The hash.
    #[must_use]
    pub const fn finish(self) -> u64 {
        self.0
    }
}
