//! What the Rendered view needs from outside the renderer: its world maps and each colour's finish.

use kb_ldraw::{Finish, Library};
use kb_render::EnvMap;
use std::collections::HashMap;

/// The bundled world maps by the name the View menu shows, the default first. A
/// `static`, not a `const`: a `const` put a copy of all three (18 MB) in the app per place using it.
pub static WORLDS: [(&str, &[u8]); 3] = [
    ("Photo studio", include_bytes!("../assets/hdri/photo_studio_01_2k.hdr")),
    ("Dark studio", include_bytes!("../assets/hdri/monochrome_studio_02_2k.hdr")),
    ("Cyclorama", include_bytes!("../assets/hdri/cyclorama_hard_light_2k.hdr")),
];

/// The widest map the view takes: bigger ones are halved as they are read.
const MAX_WIDTH: usize = 4096;

/// A world by bundled name or `.hdr` file; one that can't be read (a file moved away since, say)
/// gets the default.
pub fn world(name: &str) -> EnvMap {
    world_or_file(name).unwrap_or_else(|_| bundled(WORLDS[0].0))
}

fn bundled(name: &str) -> EnvMap {
    let bytes = WORLDS.iter().find(|w| w.0 == name).unwrap_or(&WORLDS[0]).1;
    EnvMap::from_hdr(bytes).expect("bundled maps read: tested below")
}

/// The bundled world of this name (any case), or else a Radiance `.hdr` file.
pub fn world_or_file(name: &str) -> Result<EnvMap, String> {
    if let Some(w) = WORLDS.iter().find(|w| w.0.eq_ignore_ascii_case(name.trim())) {
        return Ok(bundled(w.0));
    }
    let bytes = std::fs::read(name).map_err(|e| format!("{name}: {e}"))?;
    Ok(EnvMap::from_hdr(&bytes).map_err(|e| format!("{name}: {e}"))?.fit(MAX_WIDTH))
}

/// What the menu calls a world: a bundled one's name, a file's name without its folder.
pub fn world_label(name: &str) -> String {
    if WORLDS.iter().any(|w| w.0 == name) {
        return name.to_string();
    }
    std::path::Path::new(name).file_name().map_or_else(|| name.to_string(), |f| f.to_string_lossy().into_owned())
}

/// Each colour's finish, in the numbering of `finish_params` in `look.wgsl`, for
/// [`kb_render::Renderer::set_finishes`]. A colour shared by two codes takes the lower.
pub fn finishes(lib: &Library) -> HashMap<u32, u32> {
    let mut codes: Vec<_> = lib.colours().iter().collect();
    codes.sort_by_key(|d| std::cmp::Reverse(d.code));
    codes
        .into_iter()
        .map(|d| {
            let [r, g, b] = d.value;
            let finish = match &d.finish {
                Finish::Chrome => 1,
                Finish::Metal => 2,
                Finish::MatteMetallic => 3,
                Finish::Pearlescent => 4,
                Finish::Rubber => 5,
                Finish::Material(m) if m.to_ascii_lowercase().starts_with("speckle") => 6,
                Finish::Material(m) if m.to_ascii_lowercase().starts_with("fabric") => 7,
                _ => 0,
            };
            (u32::from_le_bytes([r, g, b, d.alpha]), finish)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bundled_worlds_read() {
        for (name, _) in WORLDS {
            let env = world(name);
            assert_eq!((env.w, env.h), (2048, 1024), "{name}");
            assert!(env.pixels.iter().all(|p| p[0].is_finite()), "{name}");
        }
    }
}
