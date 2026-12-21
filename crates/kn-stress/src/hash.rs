//! The determinism hash: FNV-1a (Fowler, Noll & Vo) over everything the world and the networks carry from one step to
//! the next, every number exactly (`World::write_state`, `Network::write_state`): poses and velocities, kept impulses,
//! rope lengths, sleep flags, the loop armature, element states and potentials. Two runs that differ in any bit of
//! their state give different hashes. (It once took poses, velocities and potentials alone, and the thread-count test
//! a box pile's positions; the determinism audit of 2026-12-11, R1.)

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

    /// Adds some text's bytes.
    pub fn text(&mut self, text: &str) {
        for byte in text.bytes() {
            self.0 ^= u64::from(byte);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }

    /// Adds some bytes, eight at a time.
    pub fn bytes(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0_u8; 8];
            for (w, b) in word.iter_mut().zip(chunk) {
                *w = *b;
            }
            self.u64(u64::from_le_bytes(word));
        }
    }

    /// Adds every body's pose and velocity, and everything else the world carries between steps.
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
        let mut state = String::new();
        // Writing to a `String` cannot fail.
        let _ = world.write_state(&mut state);
        self.text(&state);
    }

    /// Adds every node's potential and every element's state.
    pub fn network<S: Scalar>(&mut self, net: &Network<S>) {
        let mut state = String::new();
        let _ = net.write_state(&mut state);
        self.text(&state);
    }

    /// The hash.
    #[must_use]
    pub const fn finish(self) -> u64 {
        self.0
    }
}
