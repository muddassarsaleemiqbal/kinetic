//! Lists a scene's bodies and joints in a range as built: each body's shape and place, each joint's bodies and
//! whether it closes a loop. `cargo run --release -p kn-stress --example bodies -- <scene> <first> <last>`.

use kn_stress::Kind;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(kind) = args.first().and_then(|s| Kind::by_name(s)) else { return };
    let first: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(0);
    let last: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(first);
    let scene = kn_stress::build(kind, 1, 1);
    let Some(stage) = scene.stages().into_iter().next() else { return };
    let w = &stage.world;
    for b in w.bodies().skip(first).take(last + 1 - first) {
        println!("{b:?} {:?} at {:?}", w.shape(b), w.pose(b).map(|p| p.position));
    }
    for j in w.joints() {
        if let Some((a, c)) = w.joint_bodies(j)
            && (first..=last)
                .any(|i| format!("{a:?}") == format!("BodyId({i})") || format!("{c:?}") == format!("BodyId({i})"))
        {
            println!("{j:?} {a:?} -> {c:?} loop {} motion {:?}", w.is_loop(j), w.joint_motion(j));
        }
    }
}
