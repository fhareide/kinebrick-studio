//! Model editing for Kinebrick Studio (spec: `docs/specs/S12-editor.md`, plan: `docs/plans/editor.md`).
//!
//! - [`EditDoc`]: the loaded documents with a stable [`LineId`] per line, changed only by
//!   [`Command`]s on their LDraw lines; unchanged lines stay byte-identical.
//! - [`Editor`]: the documents plus one undo stack (a drag is one entry) and which documents
//!   differ from their files.
//! - [`lines`]: commands for a moved or recoloured part and for the app's placement fixes and
//!   connection overrides.
//! - [`ops`]: whole-part delete, copy and paste (a submodel placement edits as one unit).
//! - [`band`]: the rubber band helper (a belt stretched round pulley grooves).
//! - [`chain`]: the chain and tread helper (links wrapped round two or more wheels).
//! - [`curve`]: the flexible axle and hose helper (a part bent between two holes).
//! - [`grid`]: the building grid (Technic, Fine, System, Free or typed steps).
//! - [`helpers`]: parts a tool generates from an intent (`!KINEBRICK … GENERATED` blocks): find,
//!   stamp, group, detach, regenerate.
//! - [`palette`]: the part palette's category tree (`data/palette.ron`) and search.
//! - [`instance_keys`] / [`remap`]: instance identity across edits.
//! - [`replace`]: a placed part swapped for another whose connectors keep its connections.
//! - [`snap`]: connection-first snapping (candidate poses for a moving set near the cursor).
//! - [`script`]: headless edit scripts.
//! - [`shock`]: the shock absorber helper (a telescoping part fitted between two pins).
//! - [`submodel`]: making a submodel from selected lines, and releasing one back to loose lines.
//!
//! No UI: the app keeps only the panels and viewport input.

pub mod band;
pub mod chain;
pub mod curve;
mod doc;
pub mod grid;
pub mod helpers;
mod history;
mod keys;
pub mod ldcad_path;
pub mod lines;
pub mod ops;
pub mod palette;
pub mod partbin;
pub mod replace;
pub mod rod;
pub mod script;
pub mod shock;
pub mod snap;
pub mod string;
pub mod submodel;
pub mod ujoint;

pub use doc::{At, ChangeSet, Command, EditDoc, EditError, HiddenSet, LineId, NewFile, NewLine};
pub use history::{Editor, Tx};
pub use keys::{InstKey, instance_keys, placement_keys, remap};

#[cfg(test)]
mod band_tests;
#[cfg(test)]
mod chain_tests;
#[cfg(test)]
mod helper_tests;
#[cfg(test)]
mod string_tests;
#[cfg(test)]
mod submodel_tests;
#[cfg(test)]
mod tests;
