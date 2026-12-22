//! The window's look for agents (`set_look`): the Rendered view on or off, its light, floor,
//! backdrop, ground grid and edges, and the build view's background, as the View menu sets them.
//! The colours and the light are saved like a choice in the menu; the switches last the session.

use crate::{App, rendered, settings};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

/// What an agent asks to change; what is left out stays.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LookChange {
    pub rendered: Option<bool>,
    pub light: Option<String>,
    pub floor: Option<String>,
    pub backdrop: Option<String>,
    pub background: Option<String>,
    pub ground: Option<bool>,
    pub edges: Option<bool>,
    pub shadow_catcher: Option<bool>,
}

fn hex(c: [u8; 3]) -> String {
    format!("#{:02x}{:02x}{:02x}", c[0], c[1], c[2])
}

/// A preset's name without its `(default)`, in lower case: `light grey`.
fn plain(name: &str) -> String {
    name.split(" (").next().unwrap_or(name).trim().to_ascii_lowercase()
}

/// `#rrggbb`, `rrggbb`, `r,g,b` (0 to 255), `default` or a preset's name.
pub fn colour(s: &str, presets: &[([u8; 3], &str)]) -> Result<[u8; 3], String> {
    let t = s.trim().to_ascii_lowercase();
    if t == "default" {
        return Ok(presets[0].0);
    }
    if let Some(&(c, _)) = presets.iter().find(|(_, n)| plain(n) == t) {
        return Ok(c);
    }
    let h = t.strip_prefix('#').unwrap_or(&t);
    if h.len() == 6
        && let Ok(v) = u32::from_str_radix(h, 16)
    {
        return Ok([(v >> 16) as u8, (v >> 8) as u8, v as u8]);
    }
    let n: Vec<u8> = t.split(',').filter_map(|x| x.trim().parse().ok()).collect();
    if let [r, g, b] = n[..]
        && t.split(',').count() == 3
    {
        return Ok([r, g, b]);
    }
    let names: Vec<String> = presets.iter().map(|(_, n)| plain(n)).collect();
    Err(format!("colour `{s}`: use #rrggbb, r,g,b (0 to 255), default, or one of: {}", names.join(", ")))
}

impl App {
    /// Changes the look as `c` asks, then answers with the whole look as it now is.
    pub(crate) fn live_look(&mut self, c: &LookChange) -> Result<Value, String> {
        // Everything is read first: a bad value changes nothing.
        let light = match &c.light {
            Some(l) => Some(match rendered::WORLDS.iter().find(|w| w.0.eq_ignore_ascii_case(l.trim())) {
                Some(w) => w.0.to_string(),
                // A file of the agent's choosing: read now, so a bad one changes nothing.
                None if std::path::Path::new(l.trim()).is_absolute() => {
                    rendered::world_or_file(l.trim()).map_err(|e| format!("light: {e}"))?;
                    l.trim().to_string()
                }
                None => {
                    let names: Vec<&str> = rendered::WORLDS.iter().map(|w| w.0).collect();
                    return Err(format!("light `{l}`: use one of {}, or the absolute path of a .hdr file", names.join(", ")));
                }
            }),
            None => None,
        };
        let floor = c.floor.as_deref().map(|s| colour(s, &settings::FLOORS)).transpose()?;
        // `light` behind the model is the light's own map.
        let backdrop_map = c.backdrop.as_deref().map(|s| s.trim().eq_ignore_ascii_case("light"));
        let backdrop = c.backdrop.as_deref().filter(|_| backdrop_map != Some(true)).map(|s| colour(s, &settings::BACKDROPS)).transpose()?;
        let background = c.background.as_deref().map(|s| colour(s, &settings::BACKGROUNDS)).transpose()?;
        let scripted = self.scripted();
        let g = self.gfx.as_mut().ok_or("the window is not drawing")?;
        let r = &mut g.renderer.settings;
        if let Some(on) = c.rendered {
            r.rendered = on;
        }
        if let Some(on) = c.ground {
            r.rendered_ground = on;
        }
        if let Some(on) = c.edges {
            r.rendered_edges = on;
        }
        let saved = light.is_some() || floor.is_some() || backdrop_map.is_some() || background.is_some() || c.shadow_catcher.is_some();
        if let Some(on) = backdrop_map {
            self.settings.backdrop_map = on;
        }
        if let Some(on) = c.shadow_catcher {
            self.settings.shadow_catcher = on;
        }
        if let Some(l) = light {
            self.settings.world = l;
        }
        if let Some(f) = floor {
            self.settings.floor = f;
        }
        if let Some(b) = backdrop {
            self.settings.backdrop = b;
        }
        if let Some(b) = background {
            self.settings.background = b;
        }
        // Now, not on the next frame: a picture asked for straight after shows the new look.
        g.renderer.settings.background = self.settings.background.map(|c| f32::from(c) / 255.0);
        g.renderer.look_options.floor = settings::linear(self.settings.floor);
        g.renderer.look_options.backdrop = settings::linear(self.settings.backdrop);
        g.renderer.look_options.backdrop_map = self.settings.backdrop_map;
        g.renderer.look_options.shadow_catcher = self.settings.shadow_catcher;
        if g.renderer.settings.rendered && self.world_set.as_ref() != Some(&self.settings.world) {
            g.renderer.set_world(rendered::world(&self.settings.world));
            if let Ok(lib) = &self.lib {
                g.renderer.set_finishes(rendered::finishes(lib));
            }
            self.world_set = Some(self.settings.world.clone());
        }
        if saved && !scripted {
            if let Some(d) = &mut self.settings_draft {
                d.keep_live(&self.settings);
            }
            self.settings.save().map_err(|e| format!("the look changed, but the settings could not be saved: {e}"))?;
        }
        g.window.request_redraw();
        let r = &g.renderer.settings;
        let mut a = json!({
            "rendered": r.rendered,
            "light": self.settings.world,
            "floor": hex(self.settings.floor),
            "backdrop": if self.settings.backdrop_map { "light".to_string() } else { hex(self.settings.backdrop) },
            "shadow_catcher": self.settings.shadow_catcher,
            "ground": r.rendered_ground,
            "edges": r.rendered_edges,
            "background": hex(self.settings.background),
            "lights": rendered::WORLDS.iter().map(|w| w.0).collect::<Vec<_>>(),
            "floors": settings::FLOORS.iter().map(|(c, n)| json!({"name": plain(n), "colour": hex(*c)})).collect::<Vec<_>>(),
            "backdrops": settings::BACKDROPS.iter().map(|(c, n)| json!({"name": plain(n), "colour": hex(*c)})).collect::<Vec<_>>(),
        });
        if r.xray {
            a["note"] = "X-ray is on, so the view shows the build look until the builder turns it off".into();
        } else if !r.rendered {
            a["note"] =
                "the Rendered view is off: light, floor, backdrop, ground and edges show once it is on; background is the build view's"
                    .into();
        }
        Ok(a)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colours_are_read_as_hex_numbers_or_names() {
        let f = &settings::FLOORS;
        assert_eq!(colour("#8C8E92", f), Ok([140, 142, 146]));
        assert_eq!(colour("ff0000", f), Ok([255, 0, 0]));
        assert_eq!(colour("10, 20,30", f), Ok([10, 20, 30]));
        assert_eq!(colour("Wood", f), Ok([150, 110, 72]));
        assert_eq!(colour("light grey", f), Ok(settings::DEFAULT_FLOOR));
        assert_eq!(colour("default", &settings::BACKDROPS), Ok(settings::DEFAULT_BACKDROP));
        let e = colour("teal", f).unwrap_err();
        assert!(e.contains("wood") && e.contains("#rrggbb"), "{e}");
        assert!(colour("300,0,0", f).is_err());
        assert!(colour("1,2", f).is_err());
    }
}
