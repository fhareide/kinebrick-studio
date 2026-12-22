//! LDraw library and parser for Kinebrick Studio (spec: `docs/specs/S01-ldraw-library.md`).
//!
//! - [`parse_document`] / [`write_document`]: lenient, span-preserving parsing with a
//!   byte-identical round-trip for unchanged documents.
//! - [`Library`]: library roots (folders or ldraw.org zips), a cached part index, colours,
//!   loading and reference resolution.
//! - [`discover`]: finds an installed library.
//! - [`read_model`]: a model file's LDraw text, Studio `.io` archives included, old
//!   `!GBCW` lines made `!KINEBRICK` ([`upgrade_legacy`]).

mod ast;
mod colour;
mod diag;
pub mod ids;
mod legacy;
mod library;
mod model_file;
mod name;
mod parse;
mod search;
mod write;

pub use ast::*;
pub use colour::{ColourDef, ColourTable, EdgeColour, Finish, parse_colour};
pub use diag::{DiagKind, Diagnostic};
pub use legacy::{Legacy, upgrade as upgrade_legacy};
pub use library::{
    Contents, FileKind, IndexEntry, Library, LibraryChoice, LibraryConfig, LibraryError, LibraryRoot, OpenStats, Resolved, RootKind,
    RootSource, contents, discover, extra_source,
};
pub use model_file::{Bundled, LibraryFiles, ModelText, is_bundled, is_studio, read_model};
pub use name::PartName;
pub use parse::{parse_document, parse_line};
pub use search::{Query, normalize};
pub use write::{fmt_num, format_line, write_document};
