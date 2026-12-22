use serde::{Deserialize, Serialize};
use smol_str::SmolStr;
use std::fmt;

/// A normalized LDraw file reference: lowercase, `/` separators, no leading `parts/` or `p/`.
///
/// `"S\\3648S01.DAT"` and `"s/3648s01.dat"` are the same `PartName`. Library files are keyed
/// relative to their search folder, exactly as type-1 lines reference them (`s/…` for subparts,
/// `48/…` for hi-res primitives).
#[derive(Clone, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub struct PartName(SmolStr);

impl PartName {
    pub fn new(raw: &str) -> Self {
        let s = raw.trim();
        let mut out = String::with_capacity(s.len());
        for c in s.chars() {
            match c {
                '\\' => out.push('/'),
                c => out.extend(c.to_lowercase()),
            }
        }
        Self(SmolStr::new(out))
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// The file name without directories, e.g. `3648s01.dat`.
    pub fn file_name(&self) -> &str {
        self.0.rsplit('/').next().unwrap_or(&self.0)
    }

    /// The part number stem, e.g. `3648b` for `3648b.dat`.
    pub fn stem(&self) -> &str {
        let f = self.file_name();
        f.rsplit_once('.').map_or(f, |(s, _)| s)
    }
}

impl fmt::Debug for PartName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "PartName({})", self.0)
    }
}

impl fmt::Display for PartName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl From<&str> for PartName {
    fn from(s: &str) -> Self {
        Self::new(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalizes() {
        assert_eq!(PartName::new(" S\\3648S01.DAT "), PartName::new("s/3648s01.dat"));
        let p = PartName::new("48/T-Tube.dat");
        assert_eq!(p.as_str(), "48/t-tube.dat");
        assert_eq!(p.file_name(), "t-tube.dat");
        assert_eq!(p.stem(), "t-tube");
    }
}
