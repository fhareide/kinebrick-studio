//! Span-preserving writer: unchanged lines are copied from the source, edited lines are formatted.

use crate::ast::*;
use crate::colour::{ColourDef, EdgeColour, Finish};
use glam::DVec3;
use kb_math::affine_to_ldraw;
use std::fmt::Write as _;

/// Writes the document back. An unmodified document reproduces its source byte-for-byte.
pub fn write_document(doc: &Document) -> Vec<u8> {
    let mut out = Vec::with_capacity(doc.source.len() + 64);
    let lines = doc.preamble.iter().chain(doc.files.iter().flat_map(|f| f.lines.iter()));
    for e in lines {
        match e.span {
            Some((s, end)) => out.extend_from_slice(&doc.source[s as usize..end as usize]),
            None => out.extend_from_slice(format_line(&e.line).as_bytes()),
        }
        out.extend_from_slice(e.eol.as_bytes());
    }
    out
}

/// Formats a line in canonical LDraw syntax.
pub fn format_line(line: &Line) -> String {
    let mut s = String::new();
    match line {
        Line::Empty => {}
        Line::Comment(c) if c.is_empty() => s.push('0'),
        Line::Comment(c) => {
            let _ = write!(s, "0 {c}");
        }
        Line::Raw(r) => s.push_str(r),
        Line::Meta(m) => format_meta(&mut s, m),
        Line::Ref { color, xform, file } => {
            let _ = write!(s, "1 {}", fmt_colour(*color));
            for v in affine_to_ldraw(xform) {
                s.push(' ');
                s.push_str(&fmt_num(v));
            }
            // The LDraw spec writes sub-folders with backslashes (`s\3648s01.dat`).
            let _ = write!(s, " {}", file.as_str().replace('/', "\\"));
        }
        Line::Line { color, v } => fmt_geom(&mut s, 2, *color, v),
        Line::Tri { color, v } => fmt_geom(&mut s, 3, *color, v),
        Line::Quad { color, v } => fmt_geom(&mut s, 4, *color, v),
        Line::CondLine { color, v, ctrl } => fmt_geom(&mut s, 5, *color, &[v[0], v[1], ctrl[0], ctrl[1]]),
    }
    s
}

fn format_meta(s: &mut String, m: &Meta) {
    let _ = match m {
        Meta::File(n) => write!(s, "0 FILE {n}"),
        Meta::NoFile => write!(s, "0 NOFILE"),
        Meta::Step => write!(s, "0 STEP"),
        Meta::RotStep(r) => write!(s, "0 ROTSTEP {r}"),
        Meta::Bfc(b) => write!(s, "0 BFC {}", fmt_bfc(*b)),
        Meta::Name(v) => write!(s, "0 Name: {v}"),
        Meta::Author(v) => write!(s, "0 Author: {v}"),
        Meta::LdrawOrg(v) => write!(s, "0 !LDRAW_ORG {v}"),
        Meta::License(v) => write!(s, "0 !LICENSE {v}"),
        Meta::Category(v) => write!(s, "0 !CATEGORY {v}"),
        Meta::Keywords(k) => write!(s, "0 !KEYWORDS {}", k.join(", ")),
        Meta::History(v) => write!(s, "0 !HISTORY {v}"),
        Meta::Help(v) => write!(s, "0 !HELP {v}"),
        Meta::Colour(c) => write!(s, "0 !COLOUR {}", fmt_colour_def(c)),
        Meta::Data(v) => write!(s, "0 !DATA {v}"),
        Meta::DataLine(v) => write!(s, "0 !: {v}"),
        Meta::TexMap(v) => write!(s, "0 !TEXMAP {v}"),
        Meta::Kinebrick(v) => write!(s, "0 !KINEBRICK {v}"),
        Meta::Foreign { tool, rest } if rest.is_empty() => write!(s, "0 !{tool}"),
        Meta::Foreign { tool, rest } => write!(s, "0 !{tool} {rest}"),
    };
}

fn fmt_bfc(b: BfcCmd) -> String {
    let w = |w: Option<Winding>| match w {
        Some(Winding::Ccw) => " CCW",
        Some(Winding::Cw) => " CW",
        None => "",
    };
    match b {
        BfcCmd::Certify(x) => format!("CERTIFY{}", w(x)),
        BfcCmd::NoCertify => "NOCERTIFY".into(),
        BfcCmd::Winding(x) => w(Some(x)).trim().into(),
        BfcCmd::Clip(x) => format!("CLIP{}", w(x)),
        BfcCmd::NoClip => "NOCLIP".into(),
        BfcCmd::InvertNext => "INVERTNEXT".into(),
    }
}

fn fmt_colour_def(c: &ColourDef) -> String {
    let [r, g, b] = c.value;
    let mut s = format!("{} CODE {} VALUE #{r:02X}{g:02X}{b:02X} EDGE ", c.name, c.code);
    match c.edge {
        EdgeColour::Rgb([r, g, b]) => s += &format!("#{r:02X}{g:02X}{b:02X}"),
        EdgeColour::Code(n) => s += &n.to_string(),
    }
    if c.alpha != 255 {
        s += &format!(" ALPHA {}", c.alpha);
    }
    if c.luminance != 0 {
        s += &format!(" LUMINANCE {}", c.luminance);
    }
    s += match &c.finish {
        Finish::Plain => "",
        Finish::Chrome => " CHROME",
        Finish::Pearlescent => " PEARLESCENT",
        Finish::Rubber => " RUBBER",
        Finish::MatteMetallic => " MATTE_METALLIC",
        Finish::Metal => " METAL",
        Finish::Material(m) => return format!("{s} MATERIAL {m}"),
    };
    s
}

fn fmt_colour(c: ColorCode) -> String {
    if c.direct_rgb().is_some() { format!("0x{:07X}", c.0) } else { c.0.to_string() }
}

fn fmt_geom(s: &mut String, kind: u8, color: ColorCode, pts: &[DVec3]) {
    let _ = write!(s, "{kind} {}", fmt_colour(color));
    for p in pts {
        for v in p.to_array() {
            s.push(' ');
            s.push_str(&fmt_num(v));
        }
    }
}

/// Formats a number compactly: integers without decimals, others with up to 6 decimals.
pub fn fmt_num(v: f64) -> String {
    let r = (v * 1e6).round() / 1e6;
    if r == r.trunc() {
        return format!("{}", r as i64);
    }
    let s = format!("{r:.6}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parse::{parse_document, parse_line};

    #[test]
    fn unchanged_roundtrip_is_byte_identical() {
        let src: &[u8] = b"\xEF\xBB\xBF0 Title\r\n0 Name: x.ldr\r\n1   4  0 0 0  1 0 0 0 1 0 0 0 1   3001.DAT\n\n3 16 0 0 0 1 0 0 0 1 0\r0 FILE a.ldr\n7 garbage\n0 NOFILE";
        let (doc, _) = parse_document(src);
        assert_eq!(write_document(&doc), src);
    }

    #[test]
    fn edited_lines_are_formatted_and_reparse_equal() {
        let (mut doc, _) = parse_document(b"0 T\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n");
        let e = &mut doc.files[0].lines[1];
        let Line::Ref { color, mut xform, file } = e.line.clone() else { panic!() };
        xform.translation.y = -24.5;
        e.set(Line::Ref { color, xform, file });
        let out = String::from_utf8(write_document(&doc)).unwrap();
        assert_eq!(out, "0 T\r\n1 4 0 -24.5 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n");
    }

    #[test]
    fn format_parse_roundtrip_for_all_line_kinds() {
        for text in [
            "0 BFC CERTIFY CW",
            "0 !COLOUR Glow CODE 21 VALUE #E0FFB0 EDGE #A4C374 ALPHA 250 LUMINANCE 15",
            "0 !LDCAD GROUP_DEF [x]",
            "1 0x2FF8000 1.5 -8 0 0 0 1 0 1 0 -1 0 0 s\\3648s01.dat",
            "5 24 0 0 0 0 -4 0 1 0 0 -1 0 0",
            "4 16 0 0 0 1 0 0 1 1 0 0 1 0",
        ] {
            let mut d = Vec::new();
            let l = parse_line(text, 1, &mut d);
            assert!(d.is_empty(), "{text}: {d:?}");
            assert_eq!(format_line(&l), text);
        }
    }

    #[test]
    fn numbers() {
        assert_eq!(fmt_num(1.0), "1");
        assert_eq!(fmt_num(-0.5), "-0.5");
        assert_eq!(fmt_num(0.1 + 0.2), "0.3");
        assert_eq!(fmt_num(0.12345678), "0.123457");
    }
}
