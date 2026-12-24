//! Every piece has a place and every number on a panel is one (CK-12).

use bevy::prelude::*;

use crate::finding::Book;

pub(crate) fn told(
    mut book: ResMut<Book>,
    drawn: Query<(Entity, &GlobalTransform), With<Mesh3d>>,
    texts: Query<&Text, Changed<Text>>,
    spans: Query<&TextSpan, Changed<TextSpan>>,
) {
    for (entity, at) in &drawn {
        if !at.affine().is_finite() {
            book.fault("CK-12", format!("{entity} stands nowhere"));
        }
    }
    for line in texts.iter().map(|t| &t.0).chain(spans.iter().map(|t| &t.0)).filter(|t| unread(t)) {
        book.fault("CK-12", format!("a panel says: {}", line.trim()));
    }
}

/// Whether a line gives a number that is none, as Rust writes one.
pub(crate) fn unread(line: &str) -> bool {
    line.split(|c: char| !c.is_alphanumeric()).any(|word| matches!(word, "NaN" | "inf"))
}
