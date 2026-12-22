//! Ball setups (S08 §6): where balls enter (sources) and where they are counted out (sinks), the
//! GBC standard they follow, and the sidecar file that holds setups for models that must not be
//! edited. Positions are model LDU (LDraw axes, −Y up).

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// The GBC standard (`data/gbc_standard.ron`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GbcStandard {
    pub bin_outside_studs: f64,
    pub bin_opening_studs: f64,
    pub bin_height_bricks: f64,
    pub input_max_from_back_studs: f64,
    pub balls_per_second: f64,
    pub batch_max: usize,
}

impl Default for GbcStandard {
    fn default() -> Self {
        Self {
            bin_outside_studs: 10.0,
            bin_opening_studs: 8.0,
            bin_height_bricks: 10.0,
            input_max_from_back_studs: 32.0,
            balls_per_second: 1.0,
            batch_max: 30,
        }
    }
}

impl GbcStandard {
    /// Reads `dir/gbc_standard.ron`, or the built-in values if it is missing.
    pub fn load(dir: &std::path::Path) -> Result<Self, String> {
        let path = dir.join("gbc_standard.ron");
        match std::fs::read_to_string(&path) {
            Ok(text) => ron::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{}: {e}", path.display())),
            Err(_) => Ok(Self::default()),
        }
    }
}

/// An axis-aligned box in model LDU.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Zone {
    pub lo: [f64; 3],
    pub hi: [f64; 3],
}

impl Zone {
    /// A box from its centre and size.
    pub fn around(center: [f64; 3], size: [f64; 3]) -> Self {
        Self { lo: [0, 1, 2].map(|k| center[k] - size[k] * 0.5), hi: [0, 1, 2].map(|k| center[k] + size[k] * 0.5) }
    }

    pub fn contains(&self, p: [f64; 3]) -> bool {
        (0..3).all(|k| p[k] >= self.lo[k] && p[k] <= self.hi[k])
    }

    pub fn center(&self) -> [f64; 3] {
        [0, 1, 2].map(|k| (self.lo[k] + self.hi[k]) * 0.5)
    }
}

fn one() -> f64 {
    1.0
}

/// Where balls are dropped in.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Source {
    /// The middle of the drop area (model LDU).
    pub at: [f64; 3],
    /// Balls are spread over a square this far (LDU) either side of `at`, in X and Z.
    #[serde(default)]
    pub spread: f64,
    /// Average balls per second.
    #[serde(default = "one")]
    pub rate: f64,
    /// Balls in all (in loop mode: balls in circulation); `None` keeps feeding.
    #[serde(default)]
    pub count: Option<usize>,
    /// Drop this many at once, every `batch / rate` seconds, instead of one at a time.
    #[serde(default)]
    pub batch: Option<usize>,
}

/// How a setup was found.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SetupOrigin {
    /// From bin detection (GBC standard).
    #[default]
    Detected,
    /// From `0 !KINEBRICK BALLSOURCE` / `BALLSINK` lines in the model.
    Model,
    /// From the sidecar (`bench/ball-setups.ron`).
    Sidecar,
}

/// Sources and sinks of one model.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct BallSetup {
    pub sources: Vec<Source>,
    /// A ball inside a sink is counted as delivered and taken out (in loop mode: back to the
    /// source).
    pub sinks: Vec<Zone>,
    /// Bins where balls wait without counting as jammed (the input).
    #[serde(default)]
    pub bins: Vec<Zone>,
    #[serde(default)]
    pub origin: SetupOrigin,
    /// The bin the sink is shown as, if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bin: Option<SinkBin>,
}

/// A bin model the sink is shown as: it stands with its inside floor at the sink's floor, under
/// the sink's middle.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SinkBin {
    /// The bin's model file; `None` is the standard bin that comes with the app.
    #[serde(default)]
    pub file: Option<String>,
    /// The sink box takes the size of the bin's inside.
    #[serde(default = "on")]
    pub fit: bool,
}

fn on() -> bool {
    true
}

/// `bench/ball-setups.ron`: setups by model path. A key matches a model whose path ends with it
/// (slashes either way, any case), so keys can be relative to any folder.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Sidecar {
    pub setups: BTreeMap<String, BallSetup>,
}

impl Sidecar {
    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        match std::fs::read_to_string(path) {
            Ok(text) => ron::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{}: {e}", path.display())),
            Err(_) => Ok(Self::default()),
        }
    }

    /// The setup for a model file, if any key matches its path (the longest key wins).
    pub fn find(&self, model: &std::path::Path) -> Option<BallSetup> {
        let norm = |s: &str| s.replace('\\', "/").to_lowercase();
        let path = norm(&model.to_string_lossy());
        self.setups
            .iter()
            .filter(|(k, _)| {
                let k = norm(k);
                path.ends_with(&k) && (path.len() == k.len() || path[..path.len() - k.len()].ends_with('/'))
            })
            .max_by_key(|(k, _)| k.len())
            .map(|(_, s)| BallSetup { origin: SetupOrigin::Sidecar, ..s.clone() })
    }
}
