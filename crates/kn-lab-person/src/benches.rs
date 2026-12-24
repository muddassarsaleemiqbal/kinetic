//! The lab's benches and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::{Bench, round};
use kn_stress::person::PersonBench;

use crate::sim::{Lab, after};

/// Every bench; bench 6's scenes at once their size.
#[must_use]
pub fn benches() -> Vec<Bench> {
    let own = |b: PersonBench| Bench::new(format!("{}-{b:?}", b.number()), &[&format!("Digit{}", b.number() % 10)]);
    let mut out: Vec<Bench> = PersonBench::ALL.into_iter().map(own).collect();
    out.extend(Bench::stations("Digit6", round(Lab::FIRST_SCENE, after).iter().map(|kind| format!("6-{kind:?}"))));
    out
}
