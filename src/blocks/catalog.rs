//! Look up a block by its numeric wire ID.
//!
//! See [`super::BLOCK_CATALOG`] for supported IDs, revisions and decoding
//! levels. The [receiver notes](https://github.com/Burrdi/sbf-tools/blob/main/README.md#layout-differences)
//! explain differences between receiver and legacy layouts.

/// Resolve a catalogued wire ID, returning "Unknown" for unrecognised IDs.
/// All names now share the same source as [`super::block_name`].
pub fn fallback_name(id: u16) -> &'static str {
    super::block_name(id)
}
