use crate::ast::{ColorCode, Line, Meta};
use crate::parse::parse_document;
use smol_str::SmolStr;
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeColour {
    Rgb([u8; 3]),
    Code(u32),
}

#[derive(Debug, Clone, PartialEq)]
pub enum Finish {
    Plain,
    Chrome,
    Pearlescent,
    Rubber,
    MatteMetallic,
    Metal,
    /// `MATERIAL GLITTER|SPECKLE|FABRIC ...` (kept as text).
    Material(SmolStr),
}

/// One `0 !COLOUR` definition from `LDConfig.ldr` (or a model-local override).
#[derive(Debug, Clone, PartialEq)]
pub struct ColourDef {
    pub name: SmolStr,
    pub code: u32,
    pub value: [u8; 3],
    pub edge: EdgeColour,
    pub alpha: u8,
    pub luminance: u8,
    pub finish: Finish,
}

/// Parses the tokens after `0 !COLOUR`. Returns `None` if CODE or VALUE is missing.
pub fn parse_colour(rest: &str) -> Option<ColourDef> {
    let mut t = rest.split_whitespace();
    let name = SmolStr::new(t.next()?);
    let (mut code, mut value, mut edge) = (None, None, EdgeColour::Code(0));
    let (mut alpha, mut luminance, mut finish) = (255u8, 0u8, Finish::Plain);
    while let Some(k) = t.next() {
        match k.to_ascii_uppercase().as_str() {
            "CODE" => code = t.next()?.parse().ok(),
            "VALUE" => value = parse_hex_rgb(t.next()?),
            "EDGE" => {
                let e = t.next()?;
                edge = match parse_hex_rgb(e) {
                    Some(rgb) => EdgeColour::Rgb(rgb),
                    None => EdgeColour::Code(e.parse().ok()?),
                }
            }
            "ALPHA" => alpha = t.next()?.parse().ok()?,
            "LUMINANCE" => luminance = t.next()?.parse().ok()?,
            "CHROME" => finish = Finish::Chrome,
            "PEARLESCENT" => finish = Finish::Pearlescent,
            "RUBBER" => finish = Finish::Rubber,
            "MATTE_METALLIC" => finish = Finish::MatteMetallic,
            "METAL" => finish = Finish::Metal,
            "MATERIAL" => {
                finish = Finish::Material(SmolStr::new(t.by_ref().collect::<Vec<_>>().join(" ")));
            }
            _ => {}
        }
    }
    Some(ColourDef { name, code: code?, value: value?, edge, alpha, luminance, finish })
}

fn parse_hex_rgb(s: &str) -> Option<[u8; 3]> {
    let h = s.strip_prefix('#').or_else(|| s.strip_prefix("0x2")).or_else(|| s.strip_prefix("0X2"))?;
    if h.len() != 6 {
        return None;
    }
    let v = u32::from_str_radix(h, 16).ok()?;
    Some([(v >> 16) as u8, (v >> 8) as u8, v as u8])
}

/// The colour table: `LDConfig.ldr` definitions, looked up by code.
#[derive(Debug, Clone, Default)]
pub struct ColourTable {
    by_code: HashMap<u32, ColourDef>,
}

impl ColourTable {
    pub fn from_ldconfig(bytes: &[u8]) -> Self {
        let (doc, _) = parse_document(bytes);
        let mut by_code = HashMap::new();
        for f in &doc.files {
            for e in &f.lines {
                if let Line::Meta(Meta::Colour(c)) = &e.line {
                    by_code.insert(c.code, (**c).clone());
                }
            }
        }
        Self { by_code }
    }

    pub fn get(&self, code: ColorCode) -> Option<&ColourDef> {
        self.by_code.get(&code.0)
    }

    /// RGBA for a code, resolving direct colours. `None` for 16/24 and unknown codes.
    pub fn rgba(&self, code: ColorCode) -> Option<[u8; 4]> {
        if let Some([r, g, b]) = code.direct_rgb() {
            return Some([r, g, b, 255]);
        }
        let c = self.get(code)?;
        Some([c.value[0], c.value[1], c.value[2], c.alpha])
    }

    pub fn len(&self) -> usize {
        self.by_code.len()
    }

    pub fn is_empty(&self) -> bool {
        self.by_code.is_empty()
    }

    pub fn iter(&self) -> impl Iterator<Item = &ColourDef> {
        self.by_code.values()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_colour_lines() {
        let c = parse_colour("Trans_Clear CODE 47 VALUE #FCFCFC EDGE #C3C3C3 ALPHA 128").unwrap();
        assert_eq!((c.code, c.value, c.alpha), (47, [0xFC; 3], 128));
        assert_eq!(c.edge, EdgeColour::Rgb([0xC3; 3]));
        let c = parse_colour("Chrome_Gold CODE 334 VALUE #BBA53D EDGE #BBB23D CHROME").unwrap();
        assert_eq!(c.finish, Finish::Chrome);
        let c = parse_colour(
            "Glitter CODE 117 VALUE #FFFFFF EDGE #C3C3C3 ALPHA 16 MATERIAL GLITTER VALUE #FFFFFF FRACTION 0.08 VFRACTION 0.1 SIZE 1",
        )
        .unwrap();
        assert!(matches!(c.finish, Finish::Material(ref m) if m.starts_with("GLITTER")));
        assert!(parse_colour("Broken CODE x").is_none());
    }

    #[test]
    fn table_and_direct_colours() {
        let t = ColourTable::from_ldconfig(b"0 LDraw.org Configuration File\r\n0 !COLOUR Black CODE 0 VALUE #1B2A34 EDGE #808080\r\n");
        assert_eq!(t.len(), 1);
        assert_eq!(t.rgba(ColorCode(0)), Some([0x1B, 0x2A, 0x34, 255]));
        assert_eq!(t.rgba(ColorCode(0x02FF8000)), Some([255, 128, 0, 255]));
        assert_eq!(t.rgba(ColorCode::MAIN), None);
    }
}
