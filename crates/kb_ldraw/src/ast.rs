use crate::colour::ColourDef;
use crate::name::PartName;
use glam::{DAffine3, DVec3};
use smol_str::SmolStr;
use std::sync::Arc;

/// An LDraw colour number. Codes `16` (main) and `24` (edge) are resolved against the parent at
/// bake time; direct colours are stored as `0x02RRGGBB`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ColorCode(pub u32);

impl ColorCode {
    pub const MAIN: ColorCode = ColorCode(16);
    pub const EDGE: ColorCode = ColorCode(24);

    /// `Some([r, g, b])` for a direct `0x2RRGGBB` colour.
    pub fn direct_rgb(self) -> Option<[u8; 3]> {
        (self.0 >> 24 == 0x02).then_some([(self.0 >> 16) as u8, (self.0 >> 8) as u8, self.0 as u8])
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Winding {
    Ccw,
    Cw,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BfcCmd {
    Certify(Option<Winding>),
    NoCertify,
    Winding(Winding),
    Clip(Option<Winding>),
    NoClip,
    InvertNext,
}

/// A recognised type-0 meta command.
#[derive(Debug, Clone, PartialEq)]
pub enum Meta {
    /// `0 FILE <name>`: starts an embedded file in an MPD.
    File(SmolStr),
    /// `0 NOFILE`: ends an embedded file.
    NoFile,
    Bfc(BfcCmd),
    Step,
    /// `0 ROTSTEP ...` (kept as text).
    RotStep(SmolStr),
    Name(SmolStr),
    Author(SmolStr),
    /// `0 !LDRAW_ORG <type> [qualifiers] [UPDATE yyyy-rr]`.
    LdrawOrg(SmolStr),
    License(SmolStr),
    Category(SmolStr),
    Keywords(Vec<SmolStr>),
    History(SmolStr),
    Help(SmolStr),
    Colour(Box<ColourDef>),
    /// `0 !DATA <name>`: starts embedded base64 data (textures).
    Data(SmolStr),
    /// `0 !: <base64>`.
    DataLine(SmolStr),
    TexMap(SmolStr),
    /// Our own `0 !KINEBRICK ...` command; interpreted by `kb_model`.
    Kinebrick(SmolStr),
    /// Any other `0 !TOOL ...` (`!LDCAD`, `!LPUB`, `!LSYNTH`, ...), preserved verbatim.
    Foreign {
        tool: SmolStr,
        rest: SmolStr,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub enum Line {
    /// An empty or whitespace-only line.
    Empty,
    /// `0 <text>` that is not a recognised meta (includes `0 // ...`).
    Comment(SmolStr),
    Meta(Meta),
    /// Type 1: a reference to another file.
    Ref {
        color: ColorCode,
        xform: DAffine3,
        file: PartName,
    },
    /// Type 2: an edge line.
    Line {
        color: ColorCode,
        v: [DVec3; 2],
    },
    /// Type 3: a triangle.
    Tri {
        color: ColorCode,
        v: [DVec3; 3],
    },
    /// Type 4: a quad.
    Quad {
        color: ColorCode,
        v: [DVec3; 4],
    },
    /// Type 5: an optional (conditional) line with two control points.
    CondLine {
        color: ColorCode,
        v: [DVec3; 2],
        ctrl: [DVec3; 2],
    },
    /// A line that could not be parsed; kept verbatim (see the file's diagnostics).
    Raw(SmolStr),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Eol {
    #[default]
    CrLf,
    Lf,
    Cr,
    /// The last line of a file without a trailing newline.
    None,
}

impl Eol {
    pub fn as_bytes(self) -> &'static [u8] {
        match self {
            Eol::CrLf => b"\r\n",
            Eol::Lf => b"\n",
            Eol::Cr => b"\r",
            Eol::None => b"",
        }
    }
}

/// One line plus what is needed to write it back unchanged.
#[derive(Debug, Clone, PartialEq)]
pub struct LineEntry {
    pub line: Line,
    /// Byte range of the original text (without line ending) in the document source.
    /// `None` once the line has been edited; the writer then formats `line`.
    pub span: Option<(u32, u32)>,
    pub eol: Eol,
    /// 1-based line number in the source (0 for lines created in memory).
    pub number: u32,
}

impl LineEntry {
    pub fn new(line: Line) -> Self {
        Self { line, span: None, eol: Eol::CrLf, number: 0 }
    }

    /// Replaces the line content; it will be re-formatted on write.
    pub fn set(&mut self, line: Line) {
        self.line = line;
        self.span = None;
    }
}

/// Header fields gathered from the leading type-0 lines of a file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Header {
    /// The first line's text (the part title), e.g. `Technic Gear 24 Tooth`.
    pub description: SmolStr,
    pub name: Option<SmolStr>,
    pub author: Option<SmolStr>,
    pub org: Option<SmolStr>,
    /// `!CATEGORY` if present, otherwise the first word of the description.
    pub category: Option<SmolStr>,
    pub keywords: Vec<SmolStr>,
    pub bfc: Option<BfcCmd>,
}

impl Header {
    /// `Some("3001")` for a `~Moved to 3001` stub.
    pub fn moved_to(&self) -> Option<&str> {
        self.description.strip_prefix("~Moved to ").map(str::trim)
    }

    /// The `!LDRAW_ORG` type, e.g. `Part`, `Subpart`, `Primitive`, `Shortcut`.
    pub fn org_type(&self) -> Option<&str> {
        let org = self.org.as_deref()?;
        let t = org.split_whitespace().next()?;
        Some(t.strip_prefix("Unofficial_").unwrap_or(t))
    }
}

/// One LDraw file: a library part, a model, or one embedded file of an MPD.
#[derive(Debug, Clone)]
pub struct LdFile {
    /// The `0 FILE` name for MPD members; `None` for a plain single-file document.
    pub name: Option<PartName>,
    pub header: Header,
    pub lines: Vec<LineEntry>,
}

impl LdFile {
    /// All type-1 references in file order.
    pub fn refs(&self) -> impl Iterator<Item = (ColorCode, &DAffine3, &PartName)> {
        self.lines.iter().filter_map(|e| match &e.line {
            Line::Ref { color, xform, file } => Some((*color, xform, file)),
            _ => None,
        })
    }
}

/// A parsed `.ldr`/`.dat`/`.mpd` file. Plain files have exactly one member in `files`.
#[derive(Debug, Clone)]
pub struct Document {
    /// The original bytes; line spans index into this.
    pub source: Arc<[u8]>,
    /// Lines before the first `0 FILE` of an MPD (normally none).
    pub preamble: Vec<LineEntry>,
    pub files: Vec<LdFile>,
    pub is_mpd: bool,
}

impl Document {
    /// The main model: the first file.
    pub fn main(&self) -> Option<&LdFile> {
        self.files.first()
    }

    /// Finds an embedded MPD file by (normalized) name.
    pub fn embedded(&self, name: &PartName) -> Option<&LdFile> {
        self.files.iter().find(|f| f.name.as_ref() == Some(name))
    }
}
