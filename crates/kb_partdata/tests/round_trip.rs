//! Every shipped data file survives being written back (as the connector editor saves it).

use kb_partdata::PartData;
use std::path::Path;

#[test]
fn shipped_files_round_trip_through_the_writer() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let mut n = 0;
    for sub in ["p", "parts"] {
        let mut stack = vec![data.join(sub)];
        while let Some(dir) = stack.pop() {
            for e in std::fs::read_dir(&dir).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    stack.push(p);
                    continue;
                }
                if p.extension().is_none_or(|x| x != "ron") {
                    continue;
                }
                let d: PartData = ron::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap();
                let text = d.to_file_text("test").unwrap();
                let back: PartData = ron::from_str(&text).unwrap_or_else(|e| panic!("{}: {e}\n{text}", p.display()));
                assert_eq!(back, d, "{}", p.display());
                n += 1;
            }
        }
    }
    assert!(n > 100, "{n} files");
}
