use super::*;

fn catalogue() -> FlexCatalogue {
    FlexCatalogue::load(&std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap()
}

fn fam(id: &str) -> PathFamily {
    catalogue().get(id).unwrap().path.clone().unwrap()
}

fn end(on: &str, at: DVec3, axis: DVec3) -> CurveEnd {
    CurveEnd { on: Some(on.into()), at, axis, hole: Hole::Axle, w: 1.0, up: None }
}

fn axle(part: &str, length: f64, ends: [(DVec3, DVec3); 2]) -> Curve {
    Curve {
        family: CurveKind::Axle.family().into(),
        part: part.into(),
        colour: 0,
        size: Size::Length(length),
        file: "kb-c1.dat".into(),
        ends: [end("p0", ends[0].0, ends[0].1), end("p1", ends[1].0, ends[1].1)],
        guides: Vec::new(),
    }
}

fn hose(ends: [(DVec3, DVec3); 2], size: Size) -> Curve {
    let mut c = axle("", 0.0, ends);
    c.family = CurveKind::Hose.family().into();
    c.size = size;
    c.ends.iter_mut().for_each(|e| e.hole = Hole::Round);
    c
}

const AT_REST: [DAffine3; 2] = [DAffine3::IDENTITY; 2];

#[test]
fn the_curve_leaves_both_ends_along_their_axes_and_is_the_part_long() {
    // Two holes side by side, both opening upwards (−Y): the axle makes a U.
    let c = axle("32199", 220.0, [(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)]);
    let path = c.layout(&fam(&c.family), &AT_REST).unwrap();
    assert!((path.length - 220.0).abs() < 0.05, "{}", path.length);
    // Straight through the first hole: the tip 30 behind its centre, the bend 10 out.
    assert!(path.point(0.0).abs_diff_eq(DVec3::new(0.0, 30.0, 0.0), 1e-9));
    let t0 = path.frame(35.0).matrix3.x_axis;
    assert!(t0.abs_diff_eq(-DVec3::Y, 1e-9), "{t0}");
    let t1 = path.frame(path.length - 35.0).matrix3.x_axis;
    assert!(t1.abs_diff_eq(DVec3::Y, 1e-6), "{t1}");
    assert!(path.point(path.length).abs_diff_eq(DVec3::new(60.0, 30.0, 0.0), 1e-6));
}

#[test]
fn straight_ends_facing_give_the_part_as_the_library_draws_it() {
    // Holes 140 apart on X facing each other: the 220 LDU axle runs straight.
    let c = axle("32199", 220.0, [(DVec3::new(-80.0, 0.0, 0.0), DVec3::X), (DVec3::new(80.0, 0.0, 0.0), -DVec3::X)]);
    let f = fam(&c.family);
    let path = c.layout(&f, &AT_REST).unwrap();
    let lines = c.member(&f, &path, None);
    let refs: Vec<&String> = lines.iter().filter(|l| l.starts_with("1 ")).collect();
    let want = f.pieces(220.0, f64::INFINITY);
    assert_eq!(refs.len(), want.len());
    for (line, p) in refs.iter().zip(&want) {
        let expect = format_line(&Line::Ref { color: ColorCode(16), xform: snap(f.placed(220.0, p)), file: PartName::new(&p.file) });
        assert_eq!(**line, expect);
    }
}

#[test]
fn too_short_and_too_long_are_told_apart() {
    let f = fam(CurveKind::Axle.family());
    let far = axle("32580", 140.0, [(DVec3::ZERO, DVec3::X), (DVec3::new(200.0, 0.0, 0.0), -DVec3::X)]);
    let e = far.layout(&f, &AT_REST).unwrap_err();
    assert!(e.contains("too short"), "{e}");
    assert!(!far.reaches(&f, &AT_REST, 140.0));
    assert!(far.reaches(&f, &AT_REST, 280.0));
    let s = far.shortest(&f, &AT_REST).unwrap();
    // Straight between holes 200 apart, 30 behind each centre: 260.
    assert!((s - 260.0).abs() < 0.5, "{s}");
    let near = axle("32235", 380.0, [(DVec3::ZERO, DVec3::X), (DVec3::new(2.0, 0.0, 0.0), -DVec3::X)]);
    assert!(near.layout(&f, &AT_REST).is_err());
}

#[test]
fn guide_points_are_on_the_path_and_the_intent_reads_back() {
    let mut c = axle("32235", 380.0, [(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)]);
    let via = DVec3::new(30.0, -100.0, 20.0);
    c.guides.push(Guide::Point { on: None, at: via, dir: None, w_in: 1.0, w_out: 1.0, up: None });
    let path = c.layout(&fam(&c.family), &AT_REST).unwrap();
    assert!((path.length - 380.0).abs() < 0.05);
    let near = path.points().iter().map(|p| p.distance(via)).fold(f64::MAX, f64::min);
    assert!(near < 1e-9, "{near}");
    c.ends[1].hole = Hole::Round;
    c.ends[1].on = None;
    c.guides.push(Guide::Point { on: Some("p7".into()), at: DVec3::X, dir: Some(DVec3::Z), w_in: 0.5, w_out: 2.0, up: None });
    c.guides.push(Guide::Circle { on: None, at: DVec3::ZERO, axis: DVec3::Y, r: 25.0, wind: Wind::Cw });
    let back = Curve::parse(&c.intent()).unwrap();
    assert_eq!(back, c);
    assert_eq!(back.anchors(), ["p0", "p7"]);
    assert!(!back.couples(&fam(&c.family)));
}

#[test]
fn version_1_lines_read_as_the_same_curve() {
    let lines = [
        "kind=hose part=22463 colour=4 length=150 file=kb-c2.dat",
        "end=p3 at=0,10,0 axis=0,1,0 hole=round",
        "end=p4 at=0,10,0 axis=0,-1,0 hole=round",
        "via=40,-30,0",
    ]
    .map(String::from);
    let c = Curve::parse(&lines).unwrap();
    assert_eq!((c.family.as_str(), c.part.as_str(), c.colour, c.size), ("technic_flex_hose", "22463", 4, Size::Length(150.0)));
    assert_eq!(c.ends.each_ref().map(|e| (e.on.clone(), e.hole)), [(Some("p3".into()), Hole::Round), (Some("p4".into()), Hole::Round)]);
    assert_eq!(c.guides, [Guide::Point { on: None, at: DVec3::new(40.0, -30.0, 0.0), dir: None, w_in: 1.0, w_out: 1.0, up: None }]);
    // Written back as version 2, it reads the same.
    assert!(c.intent()[0].starts_with("family=technic_flex_hose part=22463 colour=4 length=150 "));
    assert_eq!(Curve::parse(&c.intent()).unwrap(), c);
    // A version 1 axle end without `hole` keys the axle, as B5 read it.
    let axle = ["kind=axle part=32199 colour=0 length=220 file=kb-c1.dat", "end=p1 at=0,0,0 axis=1,0,0", "end=p2 at=0,0,0 axis=-1,0,0"];
    let c = Curve::parse(&axle.map(String::from)).unwrap();
    assert!(c.couples(&fam(&c.family)));
}

#[test]
fn the_path_follows_an_end_part_that_moves() {
    // A hose from an arm's hole to a fixed hole; the arm turns 120° about Y at the origin.
    let c = hose([(DVec3::new(0.0, 0.0, 40.0), -DVec3::Y), (DVec3::ZERO, -DVec3::Y)], Size::Length(200.0));
    let fixed = DAffine3::from_translation(DVec3::new(100.0, 0.0, 100.0));
    let arm = DAffine3::from_rotation_y(120f64.to_radians());
    let path = c.layout(&fam(&c.family), &[arm, fixed]).unwrap();
    assert!((path.length - 200.0).abs() < 0.05);
    assert!(path.point(0.0).abs_diff_eq(arm.transform_point3(DVec3::new(0.0, 0.0, 40.0)), 1e-9));
    assert!(path.point(path.length).abs_diff_eq(DVec3::new(100.0, 0.0, 100.0), 1e-6));
}

#[test]
fn a_cut_hose_is_as_long_as_its_shape_and_names_its_stock() {
    let c = hose([(DVec3::ZERO, DVec3::Z), (DVec3::new(0.0, 0.0, 40.0), DVec3::X)], Size::Handle(CUT_HANDLE));
    let f = fam(&c.family);
    let path = c.layout(&f, &AT_REST).unwrap();
    // The far end leaves sideways, 8 from the near end's line: the hose swings out past it and
    // back round, rather than kink there (its handle at that end grows).
    assert!(path.length > 50.0 && path.length < 90.0, "{}", path.length);
    let (_, _, r) = path.tightest(1.0).unwrap();
    assert!(r > 0.8 * f.radius, "kinked: radius {r}");
    // Bigger handles, a longer hose.
    let wide = Curve { size: Size::Handle(1.2), ..c.clone() }.layout(&f, &AT_REST).unwrap();
    assert!(wide.length > path.length + 5.0, "{} {}", wide.length, path.length);
    let g = CurveHelper { curve: c.clone(), family: f.clone(), meshes: None, kept: None }.generate(&AT_REST).unwrap();
    let member = &g.files[0].1;
    assert_eq!(member.iter().filter(|l| l.ends_with("u9053.dat")).count(), 2);
    let stock = Curve::stock(&f, path.length).unwrap();
    assert!(member[0].starts_with(&format!("0 ~{} cut to ", stock.part)), "{}", member[0]);
    // Further apart than the longest Flex-System hose: refused.
    let far = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(2000.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
    let e = far.layout(&f, &AT_REST).unwrap_err();
    assert!(e.contains("longer than the longest stock"), "{e}");
}

#[test]
fn handle_weights_and_directions_shape_the_path() {
    let base = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(100.0, 0.0, 0.0), -DVec3::Y)], Size::Handle(CUT_HANDLE));
    let f = fam(&base.family);
    let plain = base.layout(&f, &AT_REST).unwrap();
    let mut heavy = base.clone();
    heavy.ends[0].w = 3.0;
    let heavy = heavy.layout(&f, &AT_REST).unwrap();
    assert!(heavy.length > plain.length + 5.0);
    // A guide point aimed along +Z: the path passes it going that way.
    let mut aimed = base.clone();
    let at = DVec3::new(50.0, -60.0, 0.0);
    aimed.guides.push(Guide::Point { on: None, at, dir: Some(DVec3::Z), w_in: 1.0, w_out: 1.0, up: None });
    let path = aimed.layout(&f, &AT_REST).unwrap();
    let (k, _) = path.points().iter().enumerate().min_by(|a, b| a.1.distance(at).total_cmp(&b.1.distance(at))).unwrap();
    let t = (path.points()[k + 1] - path.points()[k - 1]).normalize();
    assert!(t.dot(DVec3::Z) > 0.99, "{t}");
}

#[test]
fn a_free_end_sits_in_the_file_frame_and_a_guide_point_follows_its_part() {
    let mut c = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(100.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
    c.ends[1].on = None;
    c.guides.push(Guide::Point { on: Some("arm".into()), at: DVec3::new(0.0, -20.0, 0.0), dir: None, w_in: 1.0, w_out: 1.0, up: None });
    let f = fam(&c.family);
    let arm = DAffine3::from_translation(DVec3::new(50.0, 0.0, 30.0));
    let path = c.layout(&f, &[DAffine3::IDENTITY, arm]).unwrap();
    assert!(path.point(path.length).abs_diff_eq(DVec3::new(100.0, 0.0, 0.0), 1e-6));
    let via = arm.transform_point3(DVec3::new(0.0, -20.0, 0.0));
    let near = path.points().iter().map(|p| p.distance(via)).fold(f64::MAX, f64::min);
    assert!(near < 1e-9, "{near}");
    assert!(c.layout(&f, &[DAffine3::IDENTITY]).is_err(), "a pose for every anchor");
}

#[test]
fn a_circle_point_wraps_the_path_round_it() {
    // Ends left and right of a circle of r 20 at (0, 0, 60), axis Y, wound clockwise: the path
    // goes round its far side (+Z).
    let mut c = hose([(DVec3::new(-60.0, 0.0, 0.0), DVec3::Z), (DVec3::new(60.0, 0.0, 0.0), DVec3::Z)], Size::Handle(CUT_HANDLE));
    let centre = DVec3::new(0.0, 0.0, 60.0);
    c.guides.push(Guide::Circle { on: None, at: centre, axis: DVec3::Y, r: 20.0, wind: Wind::Cw });
    let path = c.layout(&fam(&c.family), &AT_REST).unwrap();
    let on: Vec<&DVec3> = path.points().iter().filter(|p| (p.distance(centre) - 20.0).abs() < 1e-6).collect();
    assert!(on.len() > 10, "{}", on.len());
    assert!(on.iter().any(|p| p.z > 79.0), "round the far side");
    assert!(path.points().iter().all(|p| p.distance(centre) > 20.0 - 1e-6), "never inside");
}

#[test]
fn body_pieces_bend_along_the_path() {
    // A stand-in for the axle's body piece: points on its own Y axis, which the piece runs along
    // (its rows put Y along the run, 4 long). Bent, they must lie on the path's centreline.
    let v = |y: f32| kb_mesh::Vertex { pos: [0.0, y, 0.0], normal: [0.0; 3], color: 0, flags: 0 };
    let mesh = kb_mesh::PartMesh {
        vertices: vec![v(0.0), v(0.5), v(1.0)],
        indices: vec![0, 1, 2],
        edges: vec![v(0.0), v(1.0)],
        ..Default::default()
    };
    let mesh = Arc::new(mesh);
    let meshes = PieceMeshes(Arc::new(move |f: &str| (f == "axlehol8.dat").then(|| mesh.clone())));
    let c = axle("32199", 220.0, [(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)]);
    let f = fam(&c.family);
    let path = c.layout(&f, &AT_REST).unwrap();
    let lines = c.member(&f, &path, Some(&meshes));
    // The ends stay part references; the body is triangles and edges, none of them type 1.
    assert!(!lines.iter().any(|l| l.ends_with("axlehol8.dat")));
    assert!(lines.iter().any(|l| l.ends_with("stud3a.dat")));
    let tris: Vec<&String> = lines.iter().filter(|l| l.starts_with("3 ")).collect();
    assert_eq!(tris.len(), f.pieces(220.0, 4.0).iter().filter(|p| p.len > 0.0).count());
    for l in tris {
        let n: Vec<f64> = l.split_whitespace().skip(2).map(|x| x.parse().unwrap()).collect();
        for q in n.chunks(3) {
            let q = DVec3::new(q[0], q[1], q[2]);
            // Off the path's polyline (not its samples, a few LDU apart on the straight).
            let near = path
                .points()
                .windows(2)
                .map(|w| {
                    let d = w[1] - w[0];
                    let t = if d.length_squared() > 0.0 { ((q - w[0]).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                    (w[0] + d * t).distance(q)
                })
                .fold(f64::MAX, f64::min);
            assert!(near < 0.05, "{q} is {near} off the path");
        }
    }
    // An edge running along the piece stays; one across it at a joint would be left out.
    assert!(lines.iter().any(|l| l.starts_with("2 24 ")));
}

#[test]
fn the_tightest_bend_is_found_and_longer_handles_round_it() {
    // Ends 30 LDU apart, both leaving upwards: a hairpin over the top.
    let base = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(30.0, 0.0, 0.0), -DVec3::Y)], Size::Handle(CUT_HANDLE));
    let f = fam(&base.family);
    let (at, out, r) = base.layout(&f, &AT_REST).unwrap().tightest(5.0).unwrap();
    // Above the ends (where the straight runs turn over), the way out away from the bend's middle.
    assert!(at.y < -5.0 && out.dot(at - DVec3::new(15.0, -15.0, 0.0)) > 0.0 && r < 40.0, "{at} {out} {r}");
    // Heavier handles at both ends: a taller, rounder turn.
    let mut heavy = base.clone();
    heavy.ends.iter_mut().for_each(|e| e.w = 2.0);
    let (_, _, r2) = heavy.layout(&f, &AT_REST).unwrap().tightest(5.0).unwrap();
    assert!(r2 > r, "{r2} > {r}");
    // A straight run has no bend.
    let line = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(100.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
    assert!(line.layout(&f, &AT_REST).unwrap().tightest(5.0).is_none_or(|t| t.2 > 1e3));
}

#[test]
fn a_cable_twists_to_meet_its_far_plug_and_brings_its_donor() {
    let fam = fam("pf_cable");
    // Plugs facing each other along X, the far one rolled a quarter turn about the wire.
    let mut c = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(200.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
    c.family = "pf_cable".into();
    c.ends[0].up = Some(DVec3::Y);
    c.ends[1].up = Some(DVec3::Z);
    let path = c.layout(&fam, &[DAffine3::IDENTITY; 2]).unwrap();
    assert!(path.frame(0.0).matrix3.y_axis.distance(DVec3::Y) < 1e-6);
    let far = path.frame(path.length).matrix3.y_axis;
    assert!(far.distance(DVec3::Z) < 1e-3, "{far}");
    // Halfway, it has rolled half as far.
    let mid = path.frame(path.length / 2.0).matrix3.y_axis;
    assert!((mid.dot(DVec3::Y) - mid.dot(DVec3::Z)).abs() < 1e-3, "{mid}");
    // Our own ribbon goes in with the model, so any program draws it.
    let h = CurveHelper { curve: c, family: fam, meshes: None, kept: None };
    let g = h.generate(&[DAffine3::IDENTITY; 2]).unwrap();
    let names: Vec<&str> = g.files.iter().map(|f| f.0.as_str()).collect();
    assert_eq!(names, ["kb-c1.dat", "kb-pfcable-seg.dat"]);
    assert!(g.files[1].1.iter().any(|l| l.ends_with("4-4cyli.dat")));
}

#[test]
fn a_wire_far_longer_than_its_gap_bows_out_at_its_length() {
    // An 8886 (500 LDU) between plugs 120 LDU apart: too slack to lay straight, so it bows.
    let pf = fam("pf_cable");
    let mut c = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(120.0, 0.0, 0.0), -DVec3::X)], Size::Length(500.0));
    c.family = "pf_cable".into();
    let path = c.layout(&pf, &[DAffine3::IDENTITY; 2]).unwrap();
    assert!((path.length - 500.0).abs() < 1.0, "{}", path.length);
    // The bow point is made each time, not kept.
    assert!(c.guides.is_empty());
    // A hose (not a plugged wire) still says it is too long.
    let h = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(20.0, 0.0, 0.0), -DVec3::Y)], Size::Length(2000.0));
    assert!(h.layout(&fam(CurveKind::Hose.family()), &[DAffine3::IDENTITY; 2]).is_err());
}

#[test]
fn a_9v_cable_has_the_plug_pair_at_each_end_where_the_wire_leaves() {
    let fam = fam("9v_cable");
    assert_eq!(CurveKind::Cable(kb_partdata::schema::PlugSystem::NineV).family(), "9v_cable");
    let mut c = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(200.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
    c.family = "9v_cable".into();
    c.ends[0].up = Some(DVec3::Y);
    c.ends[1].up = Some(DVec3::Y);
    let h = CurveHelper { curve: c, family: fam, meshes: None, kept: None };
    let g = h.generate(&[DAffine3::IDENTITY; 2]).unwrap();
    let names: Vec<&str> = g.files.iter().map(|f| f.0.as_str()).collect();
    assert_eq!(names, ["kb-c1.dat", "kb-9vcable-seg.dat"]);
    // Each end: the 6625c01 top with its wire leaving at (17, 4.5, 0) of it, so it sits 17 back
    // from the path's end, and the 2727ac01 under it, 16 lower.
    let placed = |part: &str| -> Vec<DVec3> {
        g.files[0]
            .1
            .iter()
            .filter(|l| l.to_ascii_lowercase().ends_with(part))
            .map(|l| {
                let w: Vec<f64> = l.split_whitespace().skip(2).take(3).map(|x| x.parse().unwrap()).collect();
                DVec3::new(w[0], w[1], w[2])
            })
            .collect()
    };
    let (tops, bottoms) = (placed("6625c01.dat"), placed("2727ac01.dat"));
    assert_eq!((tops.len(), bottoms.len()), (2, 2));
    for (t, b) in tops.iter().zip(&bottoms) {
        assert!((b - t).distance(DVec3::new(0.0, 16.0, 0.0)) < 1e-6, "{t} {b}");
    }
    assert!(tops.iter().any(|t| t.distance(DVec3::new(-17.0, -4.5, 0.0)) < 1e-6), "{tops:?}");
    assert!(tops.iter().any(|t| t.distance(DVec3::new(217.0, -4.5, 0.0)) < 1e-6), "{tops:?}");
}

#[test]
fn a_device_lead_has_no_plug_at_the_device_and_one_at_the_socket() {
    use kb_partdata::schema::PlugSystem;
    for (sys, family, plug, donor_file) in [
        (PlugSystem::Pf, "pf_lead", "58124c01.dat", "kb-pfcable-seg.dat"),
        (PlugSystem::Pf2, "pup_lead", "23816c01.dat", "kb-pupcable-seg.dat"),
    ] {
        assert_eq!(CurveKind::Lead(sys).family(), family);
        let mut c = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(200.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
        c.family = family.into();
        c.ends[0].up = Some(DVec3::Y);
        c.ends[1].up = Some(DVec3::Y);
        let h = CurveHelper { curve: c, family: fam(family), meshes: None, kept: None };
        let g = h.generate(&[DAffine3::IDENTITY; 2]).unwrap();
        let names: Vec<&str> = g.files.iter().map(|f| f.0.as_str()).collect();
        assert_eq!(names, ["kb-c1.dat", donor_file], "{family}");
        let plugs: Vec<&String> = g.files[0].1.iter().filter(|l| l.to_ascii_lowercase().ends_with(plug)).collect();
        assert_eq!(plugs.len(), 1, "{family}: {plugs:?}");
        // The one plug is at the far end, past x = 100.
        let x: f64 = plugs[0].split_whitespace().nth(2).unwrap().parse().unwrap();
        assert!(x > 100.0, "{family}: {}", plugs[0]);
    }
}

#[test]
fn a_cable_point_with_an_up_twists_the_cable_to_face_it_there() {
    let mut c = hose([(DVec3::ZERO, DVec3::X), (DVec3::new(200.0, 0.0, 0.0), -DVec3::X)], Size::Handle(CUT_HANDLE));
    c.family = "pf_cable".into();
    c.ends[0].up = Some(DVec3::Y);
    c.ends[1].up = Some(DVec3::Y);
    let mid = DVec3::new(100.0, 0.0, 0.0);
    c.guides.push(Guide::Point { on: None, at: mid, dir: None, w_in: 1.0, w_out: 1.0, up: Some(DVec3::Z) });
    let path = c.layout(&fam("pf_cable"), &[DAffine3::IDENTITY; 2]).unwrap();
    let up_at = |s: f64| path.frame(s).matrix3.y_axis;
    let s = path.nearest(mid);
    assert!(up_at(s).dot(DVec3::Z).abs() > 0.999, "{}", up_at(s));
    assert!(up_at(0.0).dot(DVec3::Y) > 0.999, "{}", up_at(0.0));
    assert!(up_at(path.length).dot(DVec3::Y).abs() > 0.999, "{}", up_at(path.length));
    // Half way to the point: half way round.
    assert!((up_at(s / 2.0).dot(DVec3::Y).abs() - std::f64::consts::FRAC_1_SQRT_2).abs() < 0.05, "{}", up_at(s / 2.0));
    // Written and read back.
    assert!(c.intent().iter().any(|l| l.starts_with("point at=100,0,0 up=0,0,1 ")), "{:?}", c.intent());
    assert_eq!(Curve::parse(&c.intent()).unwrap(), c);
    // A tube (no twist) takes no notice of it.
    let mut t = c.clone();
    t.family = "pneumatic_tube".into();
    assert!(t.layout(&fam("pneumatic_tube"), &[DAffine3::IDENTITY; 2]).is_ok());
}

#[test]
fn every_donor_of_ours_is_embedded() {
    let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/donors");
    for f in std::fs::read_dir(dir).unwrap() {
        let name = f.unwrap().file_name().to_string_lossy().into_owned();
        assert!(donor(&name).is_some(), "{name} is not in DONORS");
    }
}

#[test]
fn a_cable_bends_no_tighter_than_its_family_allows() {
    // Two sockets side by side, both facing up, 30 apart: the wire turns over the top; and one
    // facing sideways a little above the other.
    for (b, axis) in [(DVec3::new(30.0, 0.0, 0.0), -DVec3::Y), (DVec3::new(0.0, 0.0, 30.0), DVec3::X)] {
        let mut c = hose([(DVec3::ZERO, -DVec3::Y), (b, axis)], Size::Handle(CUT_HANDLE));
        c.family = "9v_cable".into();
        let f = fam(&c.family);
        let path = c.layout(&f, &AT_REST).unwrap();
        let (_, _, r) = path.tightest(1.0).unwrap();
        assert!(r > 0.85 * f.min_bend, "{b}: radius {r}, family {}", f.min_bend);
    }
}

#[test]
fn a_moving_end_bends_the_hose_smoothly_from_frame_to_frame() {
    // Plan swept-curves.md, phase 1: the arm turns 120° in 1° steps; each frame's length fit
    // starts from the last one's handle scale, so the shape changes a little each step (no jump to
    // another fit), the length is held, and the result is the full search's where that is unique.
    let c = hose([(DVec3::new(0.0, 0.0, 40.0), -DVec3::Y), (DVec3::ZERO, -DVec3::Y)], Size::Length(200.0));
    let f = fam(&c.family);
    let fixed = DAffine3::from_translation(DVec3::new(100.0, 0.0, 100.0));
    let mut near = None;
    let mut last: Option<CurvePath> = None;
    for deg in 0..=120 {
        let arm = DAffine3::from_rotation_y(f64::from(deg).to_radians());
        let (path, k) = c.layout_near(&f, &[arm, fixed], c.size, near).unwrap();
        assert!((path.length - 200.0).abs() < 0.05, "{deg}°: {}", path.length);
        if let Some(prev) = &last {
            // The middle of the hose moves about as far as the arm's hole does in a degree.
            let moved = path.point(100.0).distance(prev.point(100.0));
            assert!(moved < 3.0, "{deg}°: the middle jumped {moved} LDU");
        }
        near = Some(k);
        last = Some(path);
    }
}

/// A plain tube one LDU long along +Y, `sides` round and `r` across, its normals radial (as a
/// baked tube's are), with its lengthwise conditional lines and a ring of edges at each end.
fn tube_mesh(sides: usize, r: f32) -> kb_mesh::PartMesh {
    use kb_mesh::{CondVertex, Vertex};
    let v = |a: f32, y: f32| Vertex { pos: [r * a.cos(), y, r * a.sin()], normal: [a.cos(), 0.0, a.sin()], color: 0, flags: 1 };
    let ang = |k: usize| k as f32 * std::f32::consts::TAU / sides as f32;
    let mut m = kb_mesh::PartMesh::default();
    for k in 0..sides {
        m.vertices.push(v(ang(k), 0.0));
        m.vertices.push(v(ang(k), 1.0));
    }
    for k in 0..sides {
        let (a0, a1, b0, b1) = (2 * k as u32, 2 * k as u32 + 1, 2 * ((k + 1) % sides) as u32, 2 * ((k + 1) % sides) as u32 + 1);
        m.indices.extend([a0, b0, a1, a1, b0, b1]);
        let (p, q) = (v(ang(k), 0.0), v(ang(k), 1.0));
        let (ca, cb) = (v(ang(k + sides - 1), 0.0).pos, v(ang(k + 1), 0.0).pos);
        m.cond_edges.push(CondVertex { pos: p.pos, other: q.pos, ctrl_a: ca, ctrl_b: cb, color: 0, flags: 2 });
        m.cond_edges.push(CondVertex { pos: q.pos, other: p.pos, ctrl_a: ca, ctrl_b: cb, color: 0, flags: 2 });
        for y in [0.0, 1.0] {
            m.edges.push(v(ang(k), y));
            m.edges.push(v(ang(k + 1), y));
        }
    }
    m
}

#[test]
fn a_tube_is_swept_round_its_bend_without_facets() {
    // Plan swept-curves.md, phase 2: a hose bent into a U, its body a tube 2 LDU across bent in
    // pieces RING long, its end caps placed as they are.
    let c = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)], Size::Length(160.0));
    let f = fam(&c.family);
    let path = c.layout(&f, &AT_REST).unwrap();
    let PathBody::Stretch { file: body, .. } = &f.body else { panic!("a hose is stretched") };
    let tube = Arc::new(tube_mesh(12, 2.0));
    let cap = Arc::new(kb_mesh::PartMesh { vertices: tube.vertices[..3].to_vec(), indices: vec![0, 1, 2], ..Default::default() });
    let body = body.clone();
    let meshes = PieceMeshes(Arc::new(move |name: &str| Some(if name == body { tube.clone() } else { cap.clone() })));
    let m = sweep(&f, &path, &meshes).unwrap();
    let pieces = f.pieces(path.length, RING);
    let (bodies, caps) = (pieces.iter().filter(|p| p.len > 0.0).count(), pieces.iter().filter(|p| p.len == 0.0).count());
    assert!(bodies as f64 >= path.length / RING - 2.0);
    assert_eq!(m.indices.len(), bodies * 12 * 6 + caps * 3);
    // No rings where the pieces meet: only the conditional lines along it.
    assert_eq!(m.edges.len(), 0);
    assert_eq!(m.cond_edges.len(), bodies * 12 * 2);
    // The nearest point on the path's polyline (its samples are 8 apart along the end runs).
    let near = |q: DVec3| {
        let c = path
            .points()
            .windows(2)
            .map(|w| {
                let d = w[1] - w[0];
                let t = if d.length_squared() > 0.0 { ((q - w[0]).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                w[0] + d * t
            })
            .min_by(|a, b| a.distance_squared(q).total_cmp(&b.distance_squared(q)))
            .unwrap();
        ((), c)
    };
    let body_verts = &m.vertices[f.start.len() * 3..][..bodies * 24];
    for v in body_verts {
        let (p, n) = (DVec3::from(v.pos.map(f64::from)), DVec3::from(v.normal.map(f64::from)));
        let (_, c) = near(p);
        // Round the path at the tube's radius, its normal facing out.
        assert!((p.distance(c) - 2.0).abs() < 0.2, "{p} is {} off the path", p.distance(c));
        assert!(n.dot((p - c).normalize()) > 0.95, "{p}: normal {n}");
    }
    // Where two pieces meet they share the ring: the same points with the same normals.
    let key = |p: [f32; 3]| p.map(|x| (x * 1000.0).round() as i64);
    let mut seen: std::collections::HashMap<[i64; 3], [f32; 3]> = Default::default();
    let mut shared = 0;
    for v in body_verts {
        if let Some(n) = seen.insert(key(v.pos), v.normal) {
            shared += 1;
            let d = DVec3::from(n.map(f64::from)).dot(DVec3::from(v.normal.map(f64::from)));
            assert!(d > 0.9999, "a facet at {:?}: normals {d} apart", v.pos);
        }
    }
    assert!(shared >= (bodies - 1) * 12, "{shared}");
    // A piece it has no mesh for: no sweep (the member's lines are baked instead).
    let none = PieceMeshes(Arc::new(|_: &str| None));
    assert!(sweep(&f, &path, &none).is_none());
}

#[test]
fn the_saved_member_is_bent_as_the_live_sweep() {
    // Plan swept-curves.md, phase 3: the member file bends its pieces along the same smooth frame
    // as the live sweep, so every corner it writes is on one of the sweep's rings. It is still
    // plain triangles in its own part file, as other programs (LDCad) read it.
    let c = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)], Size::Length(160.0));
    let f = fam(&c.family);
    let path = c.layout(&f, &AT_REST).unwrap();
    let PathBody::Stretch { file: body, .. } = &f.body else { panic!("a hose is stretched") };
    let tube = Arc::new(tube_mesh(12, 2.0));
    let cap = Arc::new(kb_mesh::PartMesh { vertices: tube.vertices[..3].to_vec(), indices: vec![0, 1, 2], ..Default::default() });
    let body = body.clone();
    let meshes = PieceMeshes(Arc::new(move |name: &str| Some(if name == body { tube.clone() } else { cap.clone() })));
    let swept = sweep(&f, &path, &meshes).unwrap();
    let key = |p: DVec3| [p.x, p.y, p.z].map(|x| (x * 100.0).round() as i64);
    let rings: std::collections::HashSet<[i64; 3]> = swept.vertices.iter().map(|v| key(DVec3::from(v.pos.map(f64::from)))).collect();
    let lines = c.member(&f, &path, Some(&meshes));
    let tris: Vec<&String> = lines.iter().filter(|l| l.starts_with("3 ")).collect();
    assert!(tris.len() > 100, "the body is written bent: {} triangles", tris.len());
    let (mut on, mut all) = (0, 0);
    for t in tris {
        let n: Vec<f64> = t.split_whitespace().skip(2).map(|x| x.parse().unwrap()).collect();
        for q in n.chunks(3) {
            all += 1;
            // Rounded to 0.01 LDU either side: the file keeps three decimals.
            let p = DVec3::new(q[0], q[1], q[2]);
            let near = [-1, 0, 1].iter().any(|&dx| {
                [-1, 0, 1].iter().any(|&dy| {
                    [-1, 0, 1].iter().any(|&dz| {
                        rings.contains(&{
                            let k = key(p);
                            [k[0] + dx, k[1] + dy, k[2] + dz]
                        })
                    })
                })
            });
            on += usize::from(near);
        }
    }
    assert_eq!(on, all, "{on} of {all} corners on the sweep's rings");
}

#[test]
fn a_hose_settles_round_through_its_point_at_its_length() {
    // Plan swept-curves.md, "Settling in Drive mode": a U of hose through a point off to the side, its
    // handles there short so the layout turns sharply at it. Settled, it rounds through the point.
    let mut c = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)], Size::Length(200.0));
    let at = DVec3::new(30.0, -60.0, 20.0);
    c.guides.push(Guide::Point { on: None, at, dir: None, w_in: 0.2, w_out: 0.2, up: None });
    let f = fam(&c.family);
    let laid = c.layout(&f, &AT_REST).unwrap();
    let settled = c.settled(&f, &AT_REST).unwrap();
    let sharpest = |p: &CurvePath| {
        let mut most: f64 = 0.0;
        let mut s = 2.0;
        while s + 2.0 <= p.length {
            let (a, b, q) = (p.point(s - 2.0), p.point(s), p.point(s + 2.0));
            most = most.max((b - a).normalize().angle_between((q - b).normalize()).to_degrees());
            s += 0.5;
        }
        most
    };
    assert!(sharpest(&laid) > 2.0 * sharpest(&settled), "rounder: laid {:.1}°, settled {:.1}°", sharpest(&laid), sharpest(&settled));
    assert!((settled.length - 200.0).abs() < 1.0, "its length: {}", settled.length);
    let through = settled.points().windows(2).map(|w| {
        let ab = w[1] - w[0];
        (w[0] + ab * ((at - w[0]).dot(ab) / ab.length_squared()).clamp(0.0, 1.0)).distance(at)
    });
    assert!(through.fold(f64::MAX, f64::min) < 0.01, "through its point");
    // Its ends where the layout has them, leaving straight up.
    assert!(settled.point(0.0).distance(laid.point(0.0)) < 1e-6);
    assert!(settled.point(settled.length).distance(laid.point(laid.length)) < 1e-6);
}

#[test]
fn a_kept_shape_is_generated_while_its_ends_stay() {
    // Keep pose in Drive mode: the hose is saved as it settled there; once an end moves, Build
    // lays it out again.
    let mut c = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)], Size::Length(200.0));
    c.guides.push(Guide::Point { on: None, at: DVec3::new(30.0, -60.0, 20.0), dir: None, w_in: 0.2, w_out: 0.2, up: None });
    let f = fam(&c.family);
    let laid = c.layout(&f, &AT_REST).unwrap();
    let settled = c.settled(&f, &AT_REST).unwrap();
    let mut h = CurveHelper { curve: c, family: f, meshes: None, kept: None };
    let file = h.curve.file.to_string();
    let member = |g: Generated| g.files.into_iter().find(|(n, _)| n.eq_ignore_ascii_case(&file)).map(|(_, l)| l).unwrap();
    assert_eq!(member(h.generate(&AT_REST).unwrap()), h.member(&laid), "Build: its layout");
    h.kept = Some(settled.points().to_vec());
    assert_eq!(member(h.generate(&AT_REST).unwrap()), h.member(&settled), "kept: as it settled");
    let mut moved = AT_REST.to_vec();
    moved[1] = DAffine3::from_translation(DVec3::new(0.0, 0.0, 30.0)) * moved[1];
    assert_eq!(member(h.generate(&moved).unwrap()), h.member(&h.curve.layout(&h.family, &moved).unwrap()), "an end moved: laid out");
}

#[test]
fn a_settled_shape_is_kept_as_guide_points_that_lay_it_out_again() {
    // Relax: a U of hose between two holes 60 apart settles hanging under a heavy weight; the
    // shape is saved as free guide points, and its layout through them runs along it.
    let c = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)], Size::Length(200.0));
    let f = fam(&c.family);
    let laid = c.layout(&f, &AT_REST).unwrap();
    let [(a, da), (b, db)] = c.end_runs(&f, &AT_REST).unwrap();
    let ends = [crate::rod::EndRun { at: a, dir: da }, crate::rod::EndRun { at: b, dir: db }];
    let mut rod = crate::rod::Rod::new(laid.points(), laid.length, f.straight_end, ends);
    rod.sag = DVec3::new(0.3, 0.6, 0.2).normalize() * 0.05;
    rod.settle(400);
    let pts = rod.points().to_vec();
    let kept = c.through_shape(&f, &AT_REST, &pts, 1.0).unwrap();
    assert!(!kept.guides.is_empty() && kept.guides.len() <= 8, "{} points", kept.guides.len());
    assert_eq!(kept.ends, c.ends);
    let path = kept.layout(&f, &AT_REST).unwrap();
    let off = pts.iter().map(|p| path.distance_to(*p)).fold(0.0, f64::max);
    assert!(off < 2.0, "along the settled shape: {off:.2} off");
    assert!((path.length - 200.0).abs() < 0.1, "its length: {}", path.length);
    // The laid-out shape was well off it.
    let before = pts.iter().map(|p| laid.distance_to(*p)).fold(0.0, f64::max);
    assert!(before > 5.0, "{before}");
}

#[test]
fn a_shape_kept_again_keeps_guide_points_in_parts() {
    // A point held in a part stays, at its place among the new free ones.
    let mut c = hose([(DVec3::ZERO, -DVec3::Y), (DVec3::new(120.0, 0.0, 0.0), -DVec3::Y)], Size::Length(320.0));
    c.guides.push(Guide::Point { on: None, at: DVec3::new(20.0, -60.0, 0.0), dir: None, w_in: 1.0, w_out: 1.0, up: None });
    c.guides.push(Guide::Point { on: Some("clip".into()), at: DVec3::new(60.0, -90.0, 0.0), dir: None, w_in: 1.0, w_out: 1.0, up: None });
    let poses = [DAffine3::IDENTITY; 3];
    // (Its point in the clip is the third anchor; its ends are the first two.)
    let f = fam(&c.family);
    let laid = c.layout(&f, &poses).unwrap();
    let kept = c.through_shape(&f, &poses, laid.points(), 1.0).unwrap();
    assert_eq!(kept.guides.iter().filter(|g| g.on().is_some()).count(), 1, "{:?}", kept.guides);
    assert!(
        !kept.guides.iter().any(|g| matches!(g, Guide::Point { on: None, at, .. } if at.distance(DVec3::new(20.0, -60.0, 0.0)) < 1e-9)),
        "the free one made anew"
    );
    let path = kept.layout(&f, &poses).unwrap();
    let off = laid.points().iter().map(|p| path.distance_to(*p)).fold(0.0, f64::max);
    assert!(off < 2.5, "{off}");
}
