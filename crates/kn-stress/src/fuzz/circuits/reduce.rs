//! A tool, not a test: shrinks a failing circuit seed to the fewest parts that still fail, by removing one part at
//! a time while it does. `KN_REDUCE_SEED=<seed> cargo test --release -p kn-stress --lib reduce -- --ignored
//! --nocapture`; with `KN_REDUCE_CRAWL` set, only an unconverged solve within its flow tolerance counts.
use super::*;

fn fails(d: &Drawn) -> Option<String> {
    let mut t = build(d);
    for step in 0..super::super::STEPS {
        if let Err(e) = t.step(step) {
            if std::env::var_os("KN_REDUCE_CRAWL").is_some() {
                let r: f64 = e.rsplit(' ').next().and_then(|x| x.parse().ok()).unwrap_or(1e9);
                if !e.contains("unconverged") || r >= 1.0 {
                    return None;
                }
            }
            return Some(format!("step {step}: {e}"));
        }
    }
    None
}

#[test]
#[ignore = "a tool"]
fn reduce() {
    let seed: u64 = std::env::var("KN_REDUCE_SEED").unwrap().parse().unwrap();
    let mut d = draw(&mut Rng::new(seed));
    let first = fails(&d).expect("seed passes");
    println!("seed {seed}: {} parts, {}", d.parts.len(), first);
    let mut changed = true;
    while changed {
        changed = false;
        let mut i = 0;
        while i < d.parts.len() {
            let mut e = d.clone();
            e.parts.remove(i);
            if fails(&e).is_some() {
                d = e;
                changed = true;
            } else {
                i += 1;
            }
        }
    }
    println!("reduced to {} parts: {}", d.parts.len(), fails(&d).unwrap());
    for p in &d.parts {
        println!("  {p:?}");
    }
}
