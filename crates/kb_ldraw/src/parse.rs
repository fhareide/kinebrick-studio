//! Lenient, span-preserving LDraw parser.
//!
//! Every input line becomes exactly one [`LineEntry`] that remembers its original bytes, so an
//! unchanged document is written back byte-for-byte. Lines that cannot be parsed are kept as
//! [`Line::Raw`] with a [`Diagnostic`]; parsing never fails.

use crate::ast::*;
use crate::colour::parse_colour;
use crate::diag::{DiagKind, Diagnostic};
use crate::name::PartName;
use glam::DVec3;
use kb_math::affine_from_ldraw;
use smol_str::SmolStr;
use std::borrow::Cow;
use std::sync::Arc;

/// Parses a whole `.ldr`/`.dat`/`.mpd` file.
pub fn parse_document(bytes: &[u8]) -> (Document, Vec<Diagnostic>) {
    let source: Arc<[u8]> = Arc::from(bytes);
    let mut diags = Vec::new();
    let entries = split_lines(&source)
        .map(|(n, start, end, eol)| {
            let text = decode(&source[start..end]);
            let text = if n == 1 { text.trim_start_matches('\u{feff}') } else { &text };
            let line = parse_line(text, n, &mut diags);
            LineEntry { line, span: Some((start as u32, end as u32)), eol, number: n }
        })
        .collect::<Vec<_>>();
    let doc = group_files(source, entries, &mut diags);
    (doc, diags)
}

/// Parses one line (without its line ending). `number` is used for diagnostics only.
pub fn parse_line(text: &str, number: u32, diags: &mut Vec<Diagnostic>) -> Line {
    let t = text.trim();
    let Some(kind) = t.split_ascii_whitespace().next() else {
        return Line::Empty;
    };
    let parsed = match kind {
        "0" => Ok(parse_type0(t[1..].trim())),
        "1" => parse_ref(t),
        "2" => parse_geom::<2, 0>(t).map(|(color, v, _)| Line::Line { color, v }),
        "3" => parse_geom::<3, 0>(t).map(|(color, v, _)| Line::Tri { color, v }),
        "4" => parse_geom::<4, 0>(t).map(|(color, v, _)| Line::Quad { color, v }),
        "5" => parse_geom::<2, 2>(t).map(|(color, v, ctrl)| Line::CondLine { color, v, ctrl }),
        _ => Err((DiagKind::UnknownLineType, "unknown line type")),
    };
    parsed.unwrap_or_else(|(kind, msg)| {
        diags.push(Diagnostic::new(number, kind, msg));
        Line::Raw(SmolStr::new(text))
    })
}

type ParseResult<T> = Result<T, (DiagKind, &'static str)>;

fn parse_type0(rest: &str) -> Line {
    let (kw, args) = match rest.split_once(|c: char| c.is_ascii_whitespace()) {
        Some((k, a)) => (k, a.trim()),
        None => (rest, ""),
    };
    let s = SmolStr::new;
    let meta = match kw.to_ascii_uppercase().as_str() {
        "" => return Line::Comment(SmolStr::default()),
        "FILE" => Meta::File(s(args)),
        "NOFILE" => Meta::NoFile,
        "STEP" => Meta::Step,
        "ROTSTEP" => Meta::RotStep(s(args)),
        "BFC" => match parse_bfc(args) {
            Some(b) => Meta::Bfc(b),
            None => return Line::Comment(s(rest)),
        },
        "NAME:" => Meta::Name(s(args)),
        "AUTHOR:" => Meta::Author(s(args)),
        "!LDRAW_ORG" => Meta::LdrawOrg(s(args)),
        "!LICENSE" => Meta::License(s(args)),
        "!CATEGORY" => Meta::Category(s(args)),
        "!KEYWORDS" => Meta::Keywords(args.split(',').map(str::trim).filter(|k| !k.is_empty()).map(s).collect()),
        "!HISTORY" => Meta::History(s(args)),
        "!HELP" => Meta::Help(s(args)),
        "!COLOUR" => match parse_colour(args) {
            Some(c) => Meta::Colour(Box::new(c)),
            None => return Line::Comment(s(rest)),
        },
        "!DATA" => Meta::Data(s(args)),
        "!:" => Meta::DataLine(s(args)),
        "!TEXMAP" => Meta::TexMap(s(args)),
        "!KINEBRICK" => Meta::Kinebrick(s(args)),
        k if k.starts_with('!') && k.len() > 1 => Meta::Foreign { tool: s(&kw[1..]), rest: s(args) },
        _ => return Line::Comment(s(rest)),
    };
    Line::Meta(meta)
}

fn parse_bfc(args: &str) -> Option<BfcCmd> {
    let mut w = args.split_ascii_whitespace().map(|x| x.to_ascii_uppercase());
    let first = w.next()?;
    let winding = |x: Option<String>| match x.as_deref() {
        Some("CCW") => Some(Some(Winding::Ccw)),
        Some("CW") => Some(Some(Winding::Cw)),
        None => Some(None),
        _ => None,
    };
    Some(match first.as_str() {
        "CERTIFY" => BfcCmd::Certify(winding(w.next())?),
        "NOCERTIFY" => BfcCmd::NoCertify,
        "CCW" => BfcCmd::Winding(Winding::Ccw),
        "CW" => BfcCmd::Winding(Winding::Cw),
        "CLIP" => BfcCmd::Clip(winding(w.next())?),
        "NOCLIP" => BfcCmd::NoClip,
        "INVERTNEXT" => BfcCmd::InvertNext,
        _ => return None,
    })
}

fn parse_color(tok: &str) -> ParseResult<ColorCode> {
    let v = if let Some(h) = tok.strip_prefix("0x").or_else(|| tok.strip_prefix("0X")) {
        u32::from_str_radix(h, 16).ok()
    } else {
        tok.parse::<u32>().ok()
    };
    v.map(ColorCode).ok_or((DiagKind::BadColour, "colour is not a number"))
}

fn parse_num(tok: &str) -> ParseResult<f64> {
    match fast_float2::parse::<f64, _>(tok) {
        Ok(v) if v.is_finite() => Ok(v),
        _ => Err((DiagKind::BadLine, "malformed number")),
    }
}

fn parse_ref(t: &str) -> ParseResult<Line> {
    // "1 <colour> x y z a b c d e f g h i <file name, may contain spaces>"
    let mut rest = t;
    let mut toks = [""; 14];
    for slot in &mut toks {
        rest = rest.trim_start();
        let end = rest.find(|c: char| c.is_ascii_whitespace()).unwrap_or(rest.len());
        if end == 0 {
            return Err((DiagKind::BadLine, "type 1 line has too few fields"));
        }
        *slot = &rest[..end];
        rest = &rest[end..];
    }
    let file = rest.trim();
    if file.is_empty() {
        return Err((DiagKind::BadLine, "type 1 line has no file name"));
    }
    let color = parse_color(toks[1])?;
    let mut n = [0.0; 12];
    for (dst, tok) in n.iter_mut().zip(&toks[2..]) {
        *dst = parse_num(tok)?;
    }
    Ok(Line::Ref { color, xform: affine_from_ldraw(&n), file: PartName::new(file) })
}

/// Parses `<type> <colour>` followed by `V` points and `C` control points (3 numbers each).
fn parse_geom<const V: usize, const C: usize>(t: &str) -> ParseResult<(ColorCode, [DVec3; V], [DVec3; C])> {
    let mut it = t.split_ascii_whitespace().skip(1);
    let color = parse_color(it.next().ok_or((DiagKind::BadLine, "missing colour"))?)?;
    let mut point = || -> ParseResult<DVec3> {
        let mut c = [0.0; 3];
        for v in &mut c {
            *v = parse_num(it.next().ok_or((DiagKind::BadLine, "too few coordinates"))?)?;
        }
        Ok(DVec3::from_array(c))
    };
    let mut v = [DVec3::ZERO; V];
    for p in &mut v {
        *p = point()?;
    }
    let mut c = [DVec3::ZERO; C];
    for p in &mut c {
        *p = point()?;
    }
    Ok((color, v, c))
}

/// Splits into `(line_number, start, end, eol)` without the line endings.
fn split_lines(src: &[u8]) -> impl Iterator<Item = (u32, usize, usize, Eol)> + '_ {
    let mut pos = 0;
    let mut n = 0u32;
    std::iter::from_fn(move || {
        if pos >= src.len() {
            return None;
        }
        n += 1;
        let start = pos;
        let mut i = pos;
        while i < src.len() && src[i] != b'\n' && src[i] != b'\r' {
            i += 1;
        }
        let (eol, next) = match src.get(i) {
            None => (Eol::None, i),
            Some(b'\n') => (Eol::Lf, i + 1),
            Some(_) if src.get(i + 1) == Some(&b'\n') => (Eol::CrLf, i + 2),
            Some(_) => (Eol::Cr, i + 1),
        };
        pos = next;
        Some((n, start, i, eol))
    })
}

fn decode(b: &[u8]) -> Cow<'_, str> {
    String::from_utf8_lossy(b)
}

fn group_files(source: Arc<[u8]>, entries: Vec<LineEntry>, diags: &mut Vec<Diagnostic>) -> Document {
    let is_mpd = entries.iter().any(|e| matches!(e.line, Line::Meta(Meta::File(_))));
    if !is_mpd {
        let header = header_of(&entries);
        let files = vec![LdFile { name: None, header, lines: entries }];
        return Document { source, preamble: Vec::new(), files, is_mpd };
    }
    let mut preamble = Vec::new();
    let mut files: Vec<LdFile> = Vec::new();
    let mut open = false;
    for e in entries {
        match &e.line {
            Line::Meta(Meta::File(name)) => {
                files.push(LdFile { name: Some(PartName::new(name)), header: Header::default(), lines: vec![e] });
                open = true;
            }
            Line::Meta(Meta::NoFile) => {
                match files.last_mut() {
                    Some(f) if open => f.lines.push(e),
                    _ => {
                        diags.push(Diagnostic::new(e.number, DiagKind::MpdStructure, "NOFILE without FILE"));
                        push_trailing(&mut files, &mut preamble, e);
                    }
                }
                open = false;
            }
            _ => push_trailing(&mut files, &mut preamble, e),
        }
    }
    for f in &mut files {
        f.header = header_of(&f.lines[1..]);
    }
    Document { source, preamble, files, is_mpd }
}

fn push_trailing(files: &mut [LdFile], preamble: &mut Vec<LineEntry>, e: LineEntry) {
    match files.last_mut() {
        Some(f) => f.lines.push(e),
        None => preamble.push(e),
    }
}

fn header_of(lines: &[LineEntry]) -> Header {
    let mut h = Header::default();
    let mut first = true;
    for e in lines {
        match &e.line {
            Line::Empty => continue,
            Line::Comment(c) if first => h.description = c.clone(),
            Line::Meta(m) => match m {
                Meta::Name(v) => h.name = Some(v.clone()),
                Meta::Author(v) => h.author = Some(v.clone()),
                Meta::LdrawOrg(v) => h.org = Some(v.clone()),
                Meta::Category(v) => h.category = Some(v.clone()),
                Meta::Keywords(k) => h.keywords.extend(k.iter().cloned()),
                Meta::Bfc(b @ (BfcCmd::Certify(_) | BfcCmd::NoCertify)) if h.bfc.is_none() => h.bfc = Some(*b),
                _ => {}
            },
            Line::Comment(_) => {}
            _ => break, // the header ends at the first non-type-0 line
        }
        first = false;
    }
    if h.category.is_none() {
        let word = h.description.trim_start_matches(['~', '_', '=', '|']).split_whitespace().next();
        h.category = word.filter(|w| !w.is_empty()).map(SmolStr::new);
    }
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one(text: &str) -> (Line, Vec<Diagnostic>) {
        let mut d = Vec::new();
        (parse_line(text, 1, &mut d), d)
    }

    #[test]
    fn parses_reference_with_spaces_in_name() {
        let (l, d) = one("1 16 0 -24 0 1 0 0 0 1 0 0 0 1 My Sub Model.ldr");
        assert!(d.is_empty());
        let Line::Ref { color, xform, file } = l else { panic!("{l:?}") };
        assert_eq!(color, ColorCode::MAIN);
        assert_eq!(xform.translation, DVec3::new(0.0, -24.0, 0.0));
        assert_eq!(file.as_str(), "my sub model.ldr");
    }

    #[test]
    fn parses_geometry_and_hex_colours() {
        assert!(matches!(one("2 24 0 0 0 1 1 1").0, Line::Line { color: ColorCode::EDGE, .. }));
        assert!(matches!(one("3 0x2FF0000 0 0 0 1 0 0 0 1 0").0, Line::Tri { color: ColorCode(0x02FF0000), .. }));
        assert!(matches!(one("4 16 0 0 0 1 0 0 1 1 0 0 1 0").0, Line::Quad { .. }));
        let Line::CondLine { ctrl, .. } = one("5 24 0 0 0 0 -4 0 1 0 0 -1 0 0").0 else { panic!() };
        assert_eq!(ctrl[1], DVec3::new(-1.0, 0.0, 0.0));
    }

    #[test]
    fn bad_lines_are_kept_raw() {
        let (l, d) = one("3 16 0 0 0 1 0");
        assert_eq!(l, Line::Raw("3 16 0 0 0 1 0".into()));
        assert_eq!(d[0].kind, DiagKind::BadLine);
        assert_eq!(one("7 hello").1[0].kind, DiagKind::UnknownLineType);
        assert_eq!(one("1 red 0 0 0 1 0 0 0 1 0 0 0 1 x.dat").1[0].kind, DiagKind::BadColour);
        assert_eq!(one("   ").0, Line::Empty);
    }

    #[test]
    fn parses_metas() {
        assert_eq!(one("0 BFC CERTIFY CCW").0, Line::Meta(Meta::Bfc(BfcCmd::Certify(Some(Winding::Ccw)))));
        assert_eq!(one("0 BFC INVERTNEXT").0, Line::Meta(Meta::Bfc(BfcCmd::InvertNext)));
        assert_eq!(one("0 !KINEBRICK GROUND p3").0, Line::Meta(Meta::Kinebrick("GROUND p3".into())));
        assert_eq!(
            one("0 !LDCAD SNAP_CYL [gender=F]").0,
            Line::Meta(Meta::Foreign { tool: "LDCAD".into(), rest: "SNAP_CYL [gender=F]".into() })
        );
        assert_eq!(
            one("0 !KEYWORDS gear, technic ,24T").0,
            Line::Meta(Meta::Keywords(vec!["gear".into(), "technic".into(), "24T".into()]))
        );
        assert_eq!(one("0 // just a comment").0, Line::Comment("// just a comment".into()));
        assert_eq!(one("0").0, Line::Comment("".into()));
    }

    #[test]
    fn header_and_category() {
        let src = b"0 Technic Gear 24 Tooth\r\n0 Name: 3648b.dat\r\n0 Author: Someone\r\n0 !LDRAW_ORG Part UPDATE 2004-01\r\n0 BFC CERTIFY CCW\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 s/3648s01.dat\r\n";
        let (doc, d) = parse_document(src);
        assert!(d.is_empty());
        let h = &doc.main().unwrap().header;
        assert_eq!(h.description, "Technic Gear 24 Tooth");
        assert_eq!(h.category.as_deref(), Some("Technic"));
        assert_eq!(h.org_type(), Some("Part"));
        assert_eq!(h.bfc, Some(BfcCmd::Certify(Some(Winding::Ccw))));
        let (doc, _) = parse_document(b"0 ~Moved to 3001\n");
        assert_eq!(doc.main().unwrap().header.moved_to(), Some("3001"));
    }

    #[test]
    fn groups_mpd_files() {
        let src = b"0 FILE main.ldr\n0 Main\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\n0 NOFILE\n0 FILE Sub.ldr\n0 Sub\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n0 NOFILE\n";
        let (doc, d) = parse_document(src);
        assert!(d.is_empty());
        assert!(doc.is_mpd);
        assert_eq!(doc.files.len(), 2);
        assert_eq!(doc.files[1].header.description, "Sub");
        assert!(doc.embedded(&PartName::new("sub.ldr")).is_some());
        assert_eq!(doc.files[0].refs().count(), 1);
    }

    #[test]
    fn line_endings_are_recorded() {
        let (doc, _) = parse_document(b"0 a\r\n0 b\n0 c\r0 d");
        let eols: Vec<_> = doc.files[0].lines.iter().map(|e| e.eol).collect();
        assert_eq!(eols, [Eol::CrLf, Eol::Lf, Eol::Cr, Eol::None]);
    }
}
