use smol_str::SmolStr;

/// A non-fatal problem found while parsing or resolving. Parsing never fails on bad input; it
/// keeps the line verbatim and reports one of these.
#[derive(Debug, Clone, PartialEq)]
pub struct Diagnostic {
    /// 1-based line number in the source file (0 when not tied to a line).
    pub line: u32,
    pub kind: DiagKind,
    pub message: SmolStr,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum DiagKind {
    /// A line that could not be parsed as its line type (kept as `Line::Raw`).
    BadLine,
    /// A colour token that is not a number.
    BadColour,
    /// A line type other than 0–5.
    UnknownLineType,
    /// A referenced file could not be found.
    MissingFile,
    /// `0 NOFILE` without an open `0 FILE`, or similar MPD structure problems.
    MpdStructure,
}

impl Diagnostic {
    pub fn new(line: u32, kind: DiagKind, message: impl Into<SmolStr>) -> Self {
        Self { line, kind, message: message.into() }
    }
}
