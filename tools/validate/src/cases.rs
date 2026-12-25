//! The cases, by domain.

mod ac;
mod dc;
mod fluid;
mod heat;
mod mech;
mod protection;

use crate::case::Case;

/// Every case, in `validation.md`'s order.
pub fn all() -> impl Iterator<Item = &'static Case> {
    [dc::CASES, protection::CASES, ac::CASES, fluid::CASES, heat::CASES, mech::CASES].into_iter().flatten()
}

#[cfg(test)]
mod tests {
    use crate::case::Tier;

    /// Every CI case against its hand value or its standard's band, each to its own tolerance. One test for them all:
    /// a case that fails is named with every reading it missed, and the others still run.
    #[test]
    fn every_ci_case_reads_its_value() {
        let mut missed = Vec::new();
        for case in super::all().filter(|c| c.tier == Tier::Ci) {
            match (case.run)() {
                Ok(readings) => {
                    missed.extend(readings.iter().filter(|r| !r.pass()).map(|r| format!("{} {r:?}", case.id)));
                }
                Err(why) => missed.push(format!("{}: {why}", case.id)),
            }
        }
        assert!(missed.is_empty(), "{}", missed.join("\n"));
    }

    /// No two cases share a number, and no case reads two things under one name (an outside tool answers by name).
    #[test]
    fn names_are_unique() {
        let mut ids: Vec<_> = super::all().map(|c| c.id).collect();
        let count = ids.len();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), count);
        for case in super::all().filter(|c| c.tier == Tier::Ci) {
            let mut names: Vec<_> = (case.run)().unwrap().iter().map(|r| r.name).collect();
            let count = names.len();
            names.sort_unstable();
            names.dedup();
            assert_eq!(names.len(), count, "{}", case.id);
        }
    }
}
