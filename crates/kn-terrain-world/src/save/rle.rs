//! Run-length coding: a cell array as runs of one value.

/// `values` as runs of (count, value), each count at most 65,535.
pub(crate) fn encode<T: Copy + PartialEq>(values: &[T]) -> Vec<(u16, T)> {
    let mut out: Vec<(u16, T)> = Vec::new();
    for &v in values {
        match out.last_mut() {
            Some((n, last)) if *last == v && *n < u16::MAX => *n += 1,
            _ => out.push((1, v)),
        }
    }
    out
}

/// The array the runs make, where it is exactly `len` long.
pub(crate) fn decode<T: Copy>(runs: &[(u16, T)], len: usize) -> Option<Vec<T>> {
    let mut out = Vec::with_capacity(len);
    for &(n, v) in runs {
        out.extend(core::iter::repeat_n(v, usize::from(n)));
    }
    (out.len() == len).then_some(out)
}
