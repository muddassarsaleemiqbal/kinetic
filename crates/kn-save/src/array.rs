//! Fixed-size arrays of any length, for `#[serde(with = "kn_save::array")]`: `serde` itself reads and writes arrays
//! of at most 32 items, and a solver's 6 × 6 blocks hold 36. An array is written as a tuple of its items (no length,
//! since its type gives it) and read back the same way; [`vec`] and [`pairs`] do the same for a list of them.

use core::fmt;
use core::marker::PhantomData;

use serde::de::{self, Deserialize, Deserializer, SeqAccess, Visitor};
use serde::ser::{Serialize, SerializeTuple, Serializer};

/// Writes an array as a tuple of its items.
///
/// # Errors
///
/// As the serializer's.
pub fn serialize<S: Serializer, T: Serialize, const N: usize>(array: &[T; N], s: S) -> Result<S::Ok, S::Error> {
    let mut t = s.serialize_tuple(N)?;
    for x in array {
        t.serialize_element(x)?;
    }
    t.end()
}

/// Reads an array written by [`serialize`].
///
/// # Errors
///
/// As the deserializer's, or if it holds another number of items.
pub fn deserialize<'de, D: Deserializer<'de>, T: Deserialize<'de>, const N: usize>(d: D) -> Result<[T; N], D::Error> {
    d.deserialize_tuple(N, Items(PhantomData))
}

struct Items<T, const N: usize>(PhantomData<T>);

impl<'de, T: Deserialize<'de>, const N: usize> Visitor<'de> for Items<T, N> {
    type Value = [T; N];

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "an array of {N} items")
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<[T; N], A::Error> {
        let mut items = Vec::with_capacity(N);
        while items.len() < N {
            match seq.next_element()? {
                Some(x) => items.push(x),
                None => return Err(de::Error::invalid_length(items.len(), &self)),
            }
        }
        items.try_into().map_err(|v: Vec<T>| de::Error::invalid_length(v.len(), &self))
    }
}

/// One array, borrowed for writing.
struct Ref<'a, T, const N: usize>(&'a [T; N]);

impl<T: Serialize, const N: usize> Serialize for Ref<'_, T, N> {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        serialize(self.0, s)
    }
}

/// One array, read.
struct Owned<T, const N: usize>([T; N]);

impl<'de, T: Deserialize<'de>, const N: usize> Deserialize<'de> for Owned<T, N> {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        deserialize(d).map(Owned)
    }
}

/// A list of arrays, for `#[serde(with = "kn_save::array::vec")]`.
pub mod vec {
    use super::{Deserialize, Deserializer, Owned, Ref, Serialize, Serializer};

    /// Writes the list.
    ///
    /// # Errors
    ///
    /// As the serializer's.
    pub fn serialize<S: Serializer, T: Serialize, const N: usize>(list: &[[T; N]], s: S) -> Result<S::Ok, S::Error> {
        s.collect_seq(list.iter().map(Ref))
    }

    /// Reads a list written by [`serialize`].
    ///
    /// # Errors
    ///
    /// As the deserializer's.
    pub fn deserialize<'de, D: Deserializer<'de>, T: Deserialize<'de>, const N: usize>(
        d: D,
    ) -> Result<Vec<[T; N]>, D::Error> {
        Ok(Vec::<Owned<T, N>>::deserialize(d)?.into_iter().map(|a| a.0).collect())
    }
}

/// A list of indexed arrays, for `#[serde(with = "kn_save::array::pairs")]`.
pub mod pairs {
    use super::{Deserialize, Deserializer, Owned, Ref, Serialize, Serializer};

    /// Writes the list.
    ///
    /// # Errors
    ///
    /// As the serializer's.
    pub fn serialize<S: Serializer, T: Serialize, const N: usize>(
        list: &[(usize, [T; N])],
        s: S,
    ) -> Result<S::Ok, S::Error> {
        s.collect_seq(list.iter().map(|(i, a)| (i, Ref(a))))
    }

    /// Reads a list written by [`serialize`].
    ///
    /// # Errors
    ///
    /// As the deserializer's.
    pub fn deserialize<'de, D: Deserializer<'de>, T: Deserialize<'de>, const N: usize>(
        d: D,
    ) -> Result<Vec<(usize, [T; N])>, D::Error> {
        Ok(Vec::<(usize, Owned<T, N>)>::deserialize(d)?.into_iter().map(|(i, a)| (i, a.0)).collect())
    }
}
