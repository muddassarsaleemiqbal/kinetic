use super::*;

const M: fn(f64) -> Meters = Meters::new;

/// A spruce 0.2 m wide and 17 m tall: 0.2 / (15.7/17)^0.7 = 0.2115 m at its foot; its stem is `π/4 d² H / 2.4 × 800` = 199 kg and
/// its crown half that, its middle at 0.62 of its height; the stem's own centre lies at `H / 3.4`.
#[test]
fn a_tree_weighs_what_its_taper_has() {
    let tree = Stem::new(Species::Spruce, M(0.2), M(17.0));
    assert!((tree.foot.value() - 0.2115).abs() < 1e-4 && (tree.breast().value() - 0.2).abs() < 1e-12);
    let h = tree.heft();
    assert!((h.stem.value() - 199.0).abs() < 0.5 && (h.crown.value() - 99.5).abs() < 0.3, "{h:?}");
    let centre = (17.0 / 3.4 + 0.5 * 0.62 * 17.0) / 1.5;
    assert!((h.centre.value() - centre).abs() < 1e-9);
    // Its inertia, by slices.
    let slices = 20_000;
    let dz = 17.0 / f64::from(slices);
    let mut about = h.crown.value() * (0.62 * 17.0 - centre) * (0.62 * 17.0 - centre);
    for n in 0..slices {
        let z = (f64::from(n) + 0.5) * dz;
        let d = tree.width(M(z)).value();
        about += 0.25 * PI * d * d * dz * 800.0 * (z - centre) * (z - centre);
    }
    assert!((h.across.value() / about - 1.0).abs() < 1e-6, "{h:?} {about}");
}

/// Pushed low it breaks at its foot, by `π d³ σ / 32` over the height; pushed at its crown's middle, `(2.1 h − H) / 1.1` up, where
/// no other place bears more.
#[test]
fn it_breaks_where_it_is_bent_most() {
    let tree = Stem::new(Species::Birch, M(0.16), M(15.0));
    let (at, force) = tree.breaks(M(0.5));
    let foot = tree.foot.value();
    assert!(at.value() == 0.0 && (force.value() - PI / 32.0 * foot * foot * foot * 53.6e6 / 0.5).abs() < 1e-6);
    let (at, force) = tree.breaks(M(11.25));
    assert!((at.value() - (2.1 * 11.25 - 15.0) / 1.1).abs() < 1e-9);
    let stress = |z: f64| force.value() * (11.25 - z) / (PI / 32.0 * tree.width(M(z)).value().powi(3));
    assert!((stress(at.value()) / 53.6e6 - 1.0).abs() < 1e-9);
    assert!((0..110).all(|n| stress(0.1 * f64::from(n)) <= 53.6e6 * (1.0 + 1e-9)));
}

/// Its stiffness against the bow summed by slices; and on roots of its own, with its crown's weight pulling it further over, it
/// sways as measured conifers do, `f = 0.0948 + 3.4317 D / H²` in Hz, cm and m (J. R. Moore and D. A. Maguire, *Trees* 18, 2004, 602
/// trees of eight species), within the third that single trees scatter about it.
#[test]
fn it_sways_as_trees_do() {
    use crate::{Anchorage, Bed, Crown, Roots};
    for (species, breast, height) in [
        (Species::Spruce, 0.2, 17.0),
        (Species::Spruce, 0.3, 23.0),
        (Species::Pine, 0.3, 20.0),
        (Species::Birch, 0.16, 15.0),
    ] {
        let tree = Stem::new(species, M(breast), M(height));
        let up = Crown::of(&tree).middle.value();
        let k = tree.stiffness(M(up)).value();
        let slices = 20_000;
        let dz = up / f64::from(slices);
        let bow: f64 = (0..slices)
            .map(|n| (f64::from(n) + 0.5) * dz)
            .map(|z| {
                (up - z) * (up - z) * dz
                    / (species.wood().stiffness.value() * PI / 64.0 * tree.width(M(z)).value().powi(4))
            })
            .sum();
        assert!((k * bow / (up * up) - 1.0).abs() < 1e-5, "{k} {bow}");
        let roots = Roots::new(&tree, Bed::Mineral, M(0.6), 0.0);
        let h = tree.heft();
        let (mass, centre) = (h.stem.value() + h.crown.value(), h.centre.value());
        let holds = Anchorage::new(roots, tree.stiffness(M(up))).stiffness().value() - mass * 9.81 * centre;
        let sways = (holds / (h.across.value() + mass * centre * centre)).sqrt() / (2.0 * PI);
        let measured = 0.0948 + 3.4317 * 100.0 * breast / (height * height);
        println!("{species:?} {breast} m: {sways:.3} Hz, measured {measured:.3}");
        assert!((sways / measured - 1.0).abs() < 0.38, "{species:?}: {sways} Hz against {measured}");
    }
}

/// A blow half a metre up on a birch 0.16 m wide: the wood below it, 0.0114 m³, takes 1.26 kJ before it breaks, some 24 mm of give
/// at 52 kN.
#[test]
fn a_blow_must_do_the_woods_work() {
    let tree = Stem::new(Species::Birch, M(0.16), M(15.0));
    let (force, give) = tree.blow(M(0.5));
    let beam = 0.25 * PI * tree.foot.value() * tree.foot.value() * 0.5;
    assert!((force.value() * give.value() / (111e3 * beam) - 1.0).abs() < 1e-9);
    assert!((give.value() - 0.024).abs() < 0.001 && (force.value() / 52e3 - 1.0).abs() < 0.02, "{force:?} {give:?}");
}
