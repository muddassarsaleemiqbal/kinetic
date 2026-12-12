//! A cluster's local velocities must be the tree's own, impulse by impulse, to rounding.

use kn_body::Sv;
use kn_math::DVec3;

use crate::Source;
use crate::sparse::tests::branched;

fn close(a: Sv, b: Sv) -> bool {
    let d = a - b;
    d.lin.length() + d.ang.length() <= 1e-12 * (1.0 + a.lin.length() + a.ang.length())
}

#[test]
fn a_cluster_tracks_its_members_as_pushes_would() {
    // Handle 4 with children 5 (which has a child, 6) and 7; impulses already pending elsewhere.
    let mut reference = branched();
    reference.compute_omega();
    reference.push_impulse(&[
        Source::Link(3, Sv::new(DVec3::new(0.1, 0.0, 0.3), DVec3::new(2.0, -1.0, 0.5))),
        Source::Link(6, Sv::new(DVec3::ZERO, DVec3::new(0.0, 3.0, 0.0))),
        Source::Joint(5, DVec3::new(0.7, 0.0, 0.0)),
    ]);
    let mut tree = reference.clone();
    let h = 4;
    let members = [4, 5, 7];
    // The cluster's read: once at the handle, each child one step out from it.
    let dv_h = tree.pending_at(h).map_or(Sv::ZERO, |p| p.0);
    let base: Vec<Sv> = members
        .iter()
        .map(|&m| {
            let v = tree.link_velocity(m);
            if m == h { v + dv_h } else { v + tree.child_change(m, dv_h, tree.pending_u_of(m)) }
        })
        .collect();
    let mut delta_h = Sv::ZERO;
    let mut own = [Sv::ZERO; 3];
    let impulses = [
        (1, Sv::new(DVec3::new(0.0, 0.1, 0.0), DVec3::new(1.0, 0.5, -0.2))),
        (2, Sv::new(DVec3::new(0.3, 0.0, 0.1), DVec3::new(0.0, -2.0, 0.0))),
        (0, Sv::new(DVec3::new(0.0, 0.0, 0.2), DVec3::new(0.4, 0.0, 0.3))),
        (1, Sv::new(DVec3::new(-0.2, 0.0, 0.0), DVec3::new(0.0, 0.0, 1.5))),
    ];
    for (k, f) in impulses {
        let Some(&m) = members.get(k) else { continue };
        reference.push_impulse(&[Source::Link(m, f)]);
        if let Some(o) = own.get_mut(k) {
            *o += f;
        }
        delta_h += tree.omega_mul(h, if m == h { f } else { tree.transmit(m, f) });
        for (i, &n) in members.iter().enumerate() {
            let change = if n == h {
                delta_h
            } else {
                tree.child_change(n, delta_h, tree.joint_share(n, own.get(i).copied().unwrap_or(Sv::ZERO)))
            };
            let local = base.get(i).copied().unwrap_or(Sv::ZERO) + change;
            let (want, _) = reference.velocity_at(n);
            assert!(close(local, want), "member {n}: {local:?} against {want:?}");
        }
    }
    // One push of the sums leaves the same velocities everywhere.
    let sources: Vec<Source> = members.iter().zip(own).map(|(&m, f)| Source::Link(m, f)).collect();
    tree.push_impulse(&sources);
    tree.flush();
    reference.flush();
    for (a, b) in tree.links.iter().zip(&reference.links) {
        assert!(close(a.v, b.v), "{:?} against {:?}", a.v, b.v);
    }
}
