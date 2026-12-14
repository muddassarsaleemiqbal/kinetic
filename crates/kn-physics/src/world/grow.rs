//! Growing the world's storage as bodies, trees and joints are added, so a step never pays for the growth.
//!
//! A full `Vec` grows by `realloc`. The macOS allocator can move a large block by remapping its pages copy-on-write
//! (`vm_copy`; Apple's open-source libmalloc, the large-allocation reallocation path), which costs nothing at the
//! time and a page fault at the first write to each page afterwards. A 10,000-box pile, built body by body, paid it in
//! its first step: setting one flag in each of its 10,000 trees (8.5 MB) took 1.3 ms there and 0.02 ms a second time
//! (scene H, 2026-12-15, decisions §40). Growing into a fresh allocation and moving the elements in writes every new
//! page as it copies: the same amortised copying, done when the body is added.

/// Pushes `x` onto `v`, first moving `v` into a fresh allocation of twice its capacity if it is full.
pub(super) fn push<T>(v: &mut Vec<T>, x: T) {
    if v.len() == v.capacity() {
        let mut grown = Vec::with_capacity(v.capacity().saturating_mul(2).max(4));
        grown.append(v);
        *v = grown;
    }
    v.push(x);
}
