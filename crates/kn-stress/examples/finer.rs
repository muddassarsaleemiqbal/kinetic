//! Reads a scene at 240 steps a second and at `finer` times as many (`cargo run --release -p kn-stress --example finer --
//! <scene> <end s> <over s> [finer]`), and prints how far the two stand apart (`kn_stress::readings`; the gate's row R4).

use kn_stress::readings::run;
use kn_stress::{Kind, build};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |k: usize| args.get(k).and_then(|a| a.parse::<f64>().ok());
    let (Some(kind), Some(end), Some(over)) = (args.first().and_then(|n| Kind::by_name(n)), number(1), number(2))
    else {
        println!("finer <scene> <end s> <over s> [finer]");
        return;
    };
    let finer = args.get(3).and_then(|a| a.parse().ok()).unwrap_or(4);
    let read = |finer| {
        let mut scene = build(kind, 1, 1);
        (run(scene.as_mut(), finer, [end, over]), scene.status())
    };
    let ((coarse, one), (fine, other)) = rayon::join(|| read(1), || read(finer));
    println!("{}: {:?}\n  {one}\n  {other}", kind.name(), coarse.apart(&fine));
}
