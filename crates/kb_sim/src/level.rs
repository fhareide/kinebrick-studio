//! Levels (plan engine-split E5, D7/D8): a model whose main file says what to build and when it is
//! solved. The level is an ordinary model with these lines in its main file:
//!
//! ```text
//! 0 !KINEBRICK LEVEL name="Over the wall" balls=3 time=30 hint="Build a ramp over the wall"
//! 0 !KINEBRICK BALLSOURCE at=-200,-160,0 count=3      (where balls come in)
//! 0 !KINEBRICK BALLSINK at=200,-20,0 size=60,40,60    (the goal zone)
//! 0 !KINEBRICK RULE parts=3001.dat:6,3647.dat budget=12 motors=0
//! 0 !KINEBRICK LOCKED BEGIN
//! 1 71 ...                                               (scenery the player cannot move)
//! 0 !KINEBRICK LOCKED END
//! ```
//!
//! `parts` lists the parts the player may use, each with how many (`:6`) or any number; `budget`
//! limits them all together.
//! `balls` (default 1) must reach a sink within `time` seconds (default 60) of the balls starting.
//! The player's parts are every part outside the `LOCKED` blocks; the rules limit them. A solution
//! is the level with the player's parts added, so a level and its solutions are plain models.

use crate::conn_view::ConnView;
use kb_ldraw::{Line, Meta};
use kb_mech::Mechanism;
use kb_mesh::{MeshKey, Scene};
use kb_physics::Meters;
use std::ops::Range;

/// Seconds a level gives when its `LEVEL` line names no `time`.
pub const DEFAULT_TIME: f64 = 60.0;

/// What a level asks for.
#[derive(Debug, Clone, PartialEq)]
pub struct Level {
    pub name: String,
    /// A line for the player: what to do, or a clue.
    pub hint: String,
    /// Balls that must reach a sink.
    pub balls: usize,
    /// Seconds from the start of the ball run.
    pub time: f64,
    pub rules: Rules,
    /// Main-file line ranges inside `LOCKED BEGIN`/`END` (the markers excluded).
    pub locked: Vec<Range<u32>>,
}

/// Limits on the player's parts; `None` is no limit.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Rules {
    /// Allowed part files, lower case (`3001.dat`).
    pub parts: Option<Vec<String>>,
    /// How many of a part the player may use (`parts=3001.dat:6`); parts not listed here have no
    /// limit of their own.
    pub counts: Vec<(String, usize)>,
    /// Most parts the player may add.
    pub budget: Option<usize>,
    /// Most motors among them.
    pub motors: Option<usize>,
}

/// Where a level run stands.
#[derive(Debug, Clone, PartialEq)]
pub enum LevelState {
    Running,
    /// Enough balls arrived; `at` is when the last one needed did (ball-run seconds).
    Solved {
        at: f64,
    },
    Failed(String),
}

/// `key=value` words of a `!KINEBRICK` line, with `"…"` values that may hold spaces.
fn args(text: &str) -> Vec<(String, String)> {
    let mut words = vec![String::new()];
    let mut quoted = false;
    for c in text.chars() {
        match c {
            '"' => quoted = !quoted,
            c if c.is_whitespace() && !quoted => words.push(String::new()),
            c => words.last_mut().expect("never empty").push(c),
        }
    }
    words.iter().filter_map(|w| w.split_once('=')).map(|(k, v)| (k.to_ascii_lowercase(), v.to_string())).collect()
}

/// The level in the main file of `scene`'s first document, if it has a `LEVEL` line, and a message
/// for each level line that could not be read.
pub fn parse(scene: &Scene) -> (Option<Level>, Vec<String>) {
    let mut warnings = Vec::new();
    let Some(file) = scene.docs.first().and_then(|d| d.main()) else { return (None, warnings) };
    let mut level: Option<Level> = None;
    let mut rules = Rules::default();
    let mut locked = Vec::new();
    let mut open: Option<u32> = None;
    for (i, e) in file.lines.iter().enumerate() {
        let Line::Meta(Meta::Kinebrick(text)) = &e.line else { continue };
        let (cmd, rest) = text.trim().split_once(char::is_whitespace).unwrap_or((text.trim(), ""));
        let i = i as u32;
        match cmd.to_ascii_uppercase().as_str() {
            "LEVEL" => {
                let mut l = Level {
                    name: String::new(),
                    hint: String::new(),
                    balls: 1,
                    time: DEFAULT_TIME,
                    rules: Rules::default(),
                    locked: Vec::new(),
                };
                for (k, v) in args(rest) {
                    match k.as_str() {
                        "name" => l.name = v,
                        "hint" => l.hint = v,
                        "balls" => match v.parse() {
                            Ok(n) if n > 0 => l.balls = n,
                            _ => warnings.push(format!("LEVEL balls= needs a whole number above 0: `{text}`")),
                        },
                        "time" => match v.parse::<f64>() {
                            Ok(t) if t > 0.0 => l.time = t,
                            _ => warnings.push(format!("LEVEL time= needs seconds above 0: `{text}`")),
                        },
                        _ => warnings.push(format!("LEVEL does not know {k}=: `{text}`")),
                    }
                }
                level = Some(l);
            }
            "RULE" => {
                for (k, v) in args(rest) {
                    let count = || v.parse::<usize>().map_err(|_| format!("RULE {k}= needs a whole number: `{text}`"));
                    match k.as_str() {
                        "parts" => {
                            let mut names = Vec::new();
                            for item in v.split(',').map(|p| p.trim().to_ascii_lowercase()).filter(|p| !p.is_empty()) {
                                match item.split_once(':') {
                                    Some((name, n)) => match n.parse::<usize>() {
                                        Ok(n) => {
                                            rules.counts.push((name.to_string(), n));
                                            names.push(name.to_string());
                                        }
                                        Err(_) => warnings.push(format!("RULE parts= needs part:count with a whole number: `{item}`")),
                                    },
                                    None => names.push(item),
                                }
                            }
                            rules.parts = Some(names);
                        }
                        "budget" => match count() {
                            Ok(n) => rules.budget = Some(n),
                            Err(w) => warnings.push(w),
                        },
                        "motors" => match count() {
                            Ok(n) => rules.motors = Some(n),
                            Err(w) => warnings.push(w),
                        },
                        _ => warnings.push(format!("RULE does not know {k}=: `{text}`")),
                    }
                }
            }
            "LOCKED" => match (rest.trim().to_ascii_uppercase().as_str(), open) {
                ("BEGIN", None) => open = Some(i + 1),
                ("END", Some(from)) => {
                    locked.push(from..i);
                    open = None;
                }
                _ => warnings.push(format!("LOCKED needs BEGIN, then END: `{text}` (line {})", i + 1)),
            },
            _ => {}
        }
    }
    if let Some(from) = open {
        warnings.push("LOCKED BEGIN has no END; it locks to the end of the file".into());
        locked.push(from..file.lines.len() as u32);
    }
    let Some(mut level) = level else {
        if rules != Rules::default() || !locked.is_empty() {
            warnings.push("RULE and LOCKED lines need a LEVEL line".into());
        }
        return (None, warnings);
    };
    level.rules = rules;
    level.locked = locked;
    (Some(level), warnings)
}

impl Level {
    /// Whether scene instance `inst` is scenery (placed by a main-file line inside a `LOCKED`
    /// block, or part of a submodel placed by one).
    pub fn is_locked(&self, scene: &Scene, inst: usize) -> bool {
        let (doc, file, line) = kb_editor::ops::unit_line(scene, inst);
        doc == 0 && file == 0 && self.locked.iter().any(|r| r.contains(&line))
    }

    /// The player's parts: every instance that is not locked.
    pub fn player_parts(&self, scene: &Scene) -> Vec<usize> {
        (0..scene.instances.len()).filter(|&i| !self.is_locked(scene, i)).collect()
    }

    /// How many of `part` the player may use (`None`: no limit of its own).
    pub fn limit(&self, part: &str) -> Option<usize> {
        self.rules.counts.iter().find(|(p, _)| p.eq_ignore_ascii_case(part)).map(|&(_, n)| n)
    }

    /// How many of each library part the player has placed (lower-case file names), sorted.
    pub fn player_counts(&self, scene: &Scene) -> Vec<(String, usize)> {
        let mut counts: std::collections::BTreeMap<String, usize> = Default::default();
        for i in self.player_parts(scene) {
            if let MeshKey::Library(n) = &scene.instances[i].mesh {
                *counts.entry(n.as_str().to_ascii_lowercase()).or_default() += 1;
            }
        }
        counts.into_iter().collect()
    }

    /// Why a part file may not be added (`None`: it may), given the player has `placed` parts,
    /// `placed_this` of them this part.
    pub fn refuse_part(&self, part: &str, placed: usize, placed_this: usize) -> Option<String> {
        if let Some(allowed) = &self.rules.parts
            && !allowed.iter().any(|p| p.eq_ignore_ascii_case(part))
        {
            return Some(format!("{part} is not one of this level's parts"));
        }
        if let Some(n) = self.limit(part)
            && placed_this >= n
        {
            return Some(format!("the level allows {n} of {part}"));
        }
        match self.rules.budget {
            Some(b) if placed >= b => Some(format!("the level allows {b} parts")),
            _ => None,
        }
    }

    /// How the model breaks the rules (empty: it keeps them). `motors` are the scene instances
    /// that are motors ([`motor_instances`]).
    pub fn rule_breaks(&self, scene: &Scene, motors: &[usize]) -> Vec<String> {
        let mine = self.player_parts(scene);
        let mut out = Vec::new();
        if let Some(b) = self.rules.budget
            && mine.len() > b
        {
            out.push(format!("{} parts added; the level allows {b}", mine.len()));
        }
        if let Some(allowed) = &self.rules.parts {
            let mut wrong: Vec<String> = mine
                .iter()
                .filter_map(|&i| match &scene.instances[i].mesh {
                    MeshKey::Library(n) if !allowed.iter().any(|p| p.eq_ignore_ascii_case(n.as_str())) => {
                        Some(n.as_str().to_ascii_lowercase())
                    }
                    _ => None,
                })
                .collect();
            wrong.sort();
            wrong.dedup();
            if !wrong.is_empty() {
                out.push(format!("not this level's parts: {}", wrong.join(", ")));
            }
        }
        for (part, n) in self.player_counts(scene) {
            if let Some(max) = self.limit(&part)
                && n > max
            {
                out.push(format!("{n} of {part} added; the level allows {max}"));
            }
        }
        if let Some(m) = self.rules.motors {
            let n = motors.iter().filter(|&&i| !self.is_locked(scene, i)).count();
            if n > m {
                out.push(format!("{n} motors added; the level allows {m}"));
            }
        }
        out
    }

    /// The run's state after `t` seconds of balls, from the feeder's meters. `total` is how many
    /// balls the sources drop in all (`None`: they keep feeding). A run that breaks the rules
    /// cannot be solved.
    pub fn judge(&self, t: f64, meters: &Meters, total: Option<usize>, breaks: &[String]) -> LevelState {
        if !breaks.is_empty() {
            return LevelState::Failed(format!("Rules broken: {}", breaks.join("; ")));
        }
        let mut times: Vec<f64> = meters.delivered.iter().flatten().copied().collect();
        times.sort_by(f64::total_cmp);
        if let Some(&at) = times.get(self.balls - 1)
            && at <= self.time
        {
            return LevelState::Solved { at };
        }
        if t > self.time {
            return LevelState::Failed(format!("Time is up: {} of {} balls arrived in {} s", times.len(), self.balls, self.time));
        }
        let lost = meters.escaped.len();
        if let Some(total) = total
            && total.saturating_sub(lost) < self.balls
        {
            return LevelState::Failed(format!("{lost} of {total} balls were lost, so {} can no longer arrive", self.balls));
        }
        LevelState::Running
    }
}

/// Balls the sources drop in all, if there are sources and every one has a `count`.
pub fn total_balls(setup: &kb_physics::BallSetup) -> Option<usize> {
    if setup.sources.is_empty() {
        return None;
    }
    setup.sources.iter().map(|s| s.count).sum()
}

/// The scene instances that are motors (connected or not).
pub fn motor_instances(conn: &ConnView, mech: &Mechanism) -> Vec<usize> {
    let parts = mech.motors.iter().map(|m| m.part).chain(mech.unconnected_motors.iter().map(|m| m.part));
    parts.filter_map(|p| conn.inst_of.get(p as usize).map(|&i| i as usize)).collect()
}
