//! LDCad path members, read so an LDCad cable can become one of ours: the `0 !LDCAD CONTENT
//! [type=path]` header, its `PATH_POINT`s and `PATH_CAP`s, and the `PATH_SKIN`'s donor. LDCad
//! keeps the shape in these lines and regenerates the plain-LDraw fallback after them (dropped
//! here: we make our own).

use glam::{DAffine3, DMat3, DVec3};

/// A part fixed to one end of the path (a plug, or the device the wire leaves).
#[derive(Debug, Clone, PartialEq)]
pub struct Cap {
    /// At the path's start (`group=start`), else its end.
    pub start: bool,
    /// Its file, lower case (`58124c01.dat`).
    pub part: String,
    pub colour: u32,
    /// Where it is, in the member's frame.
    pub pose: DAffine3,
}

/// A point the path passes through.
#[derive(Debug, Clone, PartialEq)]
pub struct Point {
    pub at: DVec3,
    /// The way the path runs through it: its frame's −Y.
    pub dir: DVec3,
}

/// An LDCad path member's shape.
#[derive(Debug, Clone, PartialEq)]
pub struct LdcadPath {
    pub caps: Vec<Cap>,
    pub points: Vec<Point>,
    /// The skin's donor part, lower case.
    pub donor: String,
}

/// The value of `[key=value]` on a meta line.
fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let pat = format!("[{key}=");
    let i = line.find(&pat)? + pat.len();
    let rest = &line[i..];
    Some(rest[..rest.find(']')?].trim())
}

/// `posOri=x y z a b c d e f g h i`: a position and an LDraw matrix, row by row.
fn pose(v: &str) -> Option<DAffine3> {
    let n: Vec<f64> = v.split_whitespace().map(|x| x.parse().ok()).collect::<Option<_>>()?;
    let [x, y, z, a, b, c, d, e, f, g, h, i] = n[..] else { return None };
    Some(DAffine3::from_mat3_translation(
        DMat3::from_cols(DVec3::new(a, d, g), DVec3::new(b, e, h), DVec3::new(c, f, i)),
        DVec3::new(x, y, z),
    ))
}

/// The LDCad meta's name (`PATH_POINT`), if the line is one.
fn meta(line: &str) -> Option<&str> {
    let mut w = line.split_whitespace();
    (w.next()? == "0" && w.next()? == "!LDCAD").then_some(())?;
    w.next()
}

/// The path a member's lines (after its `0 FILE`) hold, if they are LDCad path content.
pub fn parse<S: AsRef<str>>(lines: &[S]) -> Option<LdcadPath> {
    let mut path: Option<LdcadPath> = None;
    for l in lines {
        let l = l.as_ref();
        match meta(l) {
            Some("CONTENT") if field(l, "type").is_some_and(|t| t.eq_ignore_ascii_case("path")) => {
                path = Some(LdcadPath { caps: Vec::new(), points: Vec::new(), donor: String::new() });
            }
            Some("PATH_POINT") => {
                let p = path.as_mut()?;
                // A circle point (a pulley the path wraps) is not a cable's.
                if field(l, "type").is_some_and(|t| !t.eq_ignore_ascii_case("bezier")) {
                    return None;
                }
                let x = pose(field(l, "posOri")?)?;
                p.points.push(Point { at: x.translation, dir: -x.matrix3.y_axis.normalize_or_zero() });
            }
            Some("PATH_CAP") => {
                let p = path.as_mut()?;
                p.caps.push(Cap {
                    start: field(l, "group").is_some_and(|g| g.eq_ignore_ascii_case("start")),
                    part: field(l, "part")?.to_ascii_lowercase(),
                    colour: field(l, "color").and_then(|c| c.parse().ok()).unwrap_or(16),
                    pose: pose(field(l, "posOri")?)?,
                });
            }
            Some("PATH_SKIN") => {
                if let (Some(p), Some(d)) = (path.as_mut(), field(l, "donPart")) {
                    p.donor = d.to_ascii_lowercase();
                }
            }
            _ => {}
        }
    }
    path
}

#[cfg(test)]
mod tests {
    use super::*;

    // Written by hand in LDCad's syntax: a PF extension wire, plugs at each end.
    const WIRE: &[&str] = &[
        "0 ~a wire",
        "0 !LDCAD CONTENT [type=path] [addFallBack=default] [looped=false]",
        "0 !LDCAD PATH_POINT [type=bezier] [posOri=0 7 30 0 0 1 -1 0 0 0 -1 0] [prevCPDist=25] [nextCPDist=25]",
        "0 !LDCAD PATH_POINT [type=bezier] [posOri=40 7 90 0 0 1 -1 0 0 0 -1 0] [prevCPDist=25] [nextCPDist=25]",
        "0 !LDCAD PATH_SKIN [donCol=16] [donPart=someWireSeg.dat] [donPlace=deform]",
        "0 !LDCAD PATH_CAP [group=start] [color=72] [posOri=0 0 0 0 0 -1 0 1 0 1 0 0] [part=58124C01.dat]",
        "0 !LDCAD PATH_CAP [group=end] [color=72] [posOri=0 0 185 0 0 1 0 1 0 -1 0 0] [part=58124c01.dat]",
        "0 !LDCAD GENERATED [generator=LDCad 1.7]",
        "1 16 0 0 0 1 0 0 0 1 0 0 0 1 someWireSeg.dat",
    ];

    #[test]
    fn a_path_member_reads_its_points_caps_and_donor() {
        let p = parse(WIRE).unwrap();
        assert_eq!(p.donor, "somewireseg.dat");
        assert_eq!(p.points.len(), 2);
        assert_eq!(p.points[0].at, DVec3::new(0.0, 7.0, 30.0));
        // The way along: the frame's −Y (its Y column is 0, 0, −1).
        assert!(p.points[0].dir.distance(DVec3::Z) < 1e-9, "{}", p.points[0].dir);
        assert_eq!(
            p.caps.iter().map(|c| (c.start, c.part.as_str(), c.colour)).collect::<Vec<_>>(),
            [(true, "58124c01.dat", 72), (false, "58124c01.dat", 72)]
        );
        // The start plug turned so its +X (its wire) runs along +Z.
        assert!((p.caps[0].pose.matrix3 * DVec3::X).distance(DVec3::Z) < 1e-9);
        assert_eq!(p.caps[1].pose.translation, DVec3::new(0.0, 0.0, 185.0));
    }

    #[test]
    fn other_members_are_not_paths() {
        assert!(parse(&["0 ~a part", "1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat"]).is_none());
        let circle = ["0 !LDCAD CONTENT [type=path]", "0 !LDCAD PATH_POINT [type=circle] [posOri=0 0 0 1 0 0 0 1 0 0 0 1] [cirR=20]"];
        assert!(parse(&circle).is_none());
    }
}
