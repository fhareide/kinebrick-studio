//! Tutorials (`docs/plans/tutorials.md`): one recipe per tutorial in `data/tutorials/<id>.ron`,
//! recorded as a YouTube video with its description, and run in the app as a guided tour.
//!
//! A recipe names a model under `data/help/models/` (as the help clips do) and its steps. Each
//! step has a title, its text, an optional caption for the video, the UI actions that do it (the
//! `--ui-actions` vocabulary plus the clip recorder's `wait:`, `caption:`, `camera:`, `point:`)
//! and the `expect` checks the tour waits for.
//!
//! Text and captions name keys by command, never by hand: `{key:grab}` is the command's key as
//! the default keymap has it (`G`), `{cmd:grab}` its label and key ("Move freely (G)"). The keys
//! outside the keymap (X Y Z in a G, Tab, Enter, Esc, …) have fixed names: `{key:y}`, `{key:esc}`.
//!
//! `--check-tutorials` reads every recipe and lists what is wrong; `cargo test` does the same
//! and also checks every action verb against the ones the app takes.

use crate::keymap::{Cmd, Keymap};
use serde::Deserialize;
use std::path::{Path, PathBuf};

/// A tutorial.
#[derive(Debug, Clone, Deserialize)]
pub struct Recipe {
    /// The video's title (YouTube takes 100 characters).
    pub title: String,
    /// One or two sentences: what the viewer will have done.
    pub summary: String,
    /// Under `data/help/models/`.
    pub model: String,
    /// `yaw;pitch;zoom` for the start, as the clips' `camera:`.
    #[serde(default)]
    pub camera: Option<String>,
    /// Open in Simulate.
    #[serde(default)]
    pub simulate: bool,
    /// The step whose still is the thumbnail (1-based; default the last).
    #[serde(default)]
    pub thumbnail: Option<usize>,
    pub steps: Vec<Step>,
}

/// One step: a chapter of the video, a paragraph of the description, a card of the tour.
#[derive(Debug, Clone, Deserialize)]
pub struct Step {
    pub title: String,
    pub text: String,
    /// The video's lower third (short); the title when none.
    #[serde(default)]
    pub caption: Option<String>,
    pub actions: Vec<String>,
    /// The written tutorial gets a still of the window at the end of the step.
    #[serde(default = "yes")]
    pub still: bool,
    /// What the user must do in the tour (each an [`Expect`]); none: a Next button.
    #[serde(default)]
    pub expect: Vec<String>,
}

fn yes() -> bool {
    true
}

/// A check the guided tour waits for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Expect {
    /// `cmd:<id>`: that keymap command's key was pressed (a menu item or button does not count).
    Cmd(Cmd),
    /// `selected:N` or `selected:N,M`: exactly these parts are selected.
    Selected(Vec<usize>),
    /// `selected-none`.
    SelectedNone,
    /// `moved:N`: part N's position changed since the step began.
    Moved(usize),
    /// `turned:N`: part N's orientation changed since the step began.
    Turned(usize),
    /// `mode:build` (false) or `mode:simulate` (true).
    Simulate(bool),
    /// `pane:<title>`: that pane is open.
    Pane(String),
    /// `playing`.
    Playing,
    /// `added:<part>`: a part with that LDraw id (`3648b`, `.dat` optional) is in the model.
    Added(String),
}

impl Expect {
    pub fn parse(s: &str) -> Result<Self, String> {
        let s = s.trim();
        let index = |v: &str| v.trim().parse::<usize>().map_err(|_| format!("{s}: not a part number"));
        let (verb, arg) = s.split_once(':').unwrap_or((s, ""));
        Ok(match (verb, arg) {
            ("cmd", id) => Expect::Cmd(Cmd::from_id(id.trim()).ok_or_else(|| format!("{s}: no command {id}"))?),
            ("selected", list) if !list.is_empty() => Expect::Selected(list.split(',').map(index).collect::<Result<_, _>>()?),
            ("selected-none", "") => Expect::SelectedNone,
            ("moved", n) => Expect::Moved(index(n)?),
            ("turned", n) => Expect::Turned(index(n)?),
            ("mode", "build") => Expect::Simulate(false),
            ("mode", "simulate") => Expect::Simulate(true),
            ("pane", t) if !t.trim().is_empty() => Expect::Pane(t.trim().to_string()),
            ("playing", "") => Expect::Playing,
            ("added", p) if !p.trim().is_empty() => Expect::Added(p.trim().trim_end_matches(".dat").to_ascii_lowercase()),
            _ => return Err(format!("{s}: no such check")),
        })
    }
}

/// A piece of expanded text: words, or a key to show as a keycap.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Span {
    Text(String),
    Key(String),
}

/// The keys outside the keymap, by the name a placeholder uses.
const FIXED_KEYS: &[(&str, &str)] = &[
    ("x", "X"),
    ("y", "Y"),
    ("z", "Z"),
    ("c", "C"),
    ("p", "P"),
    ("[", "["),
    ("]", "]"),
    ("tab", "Tab"),
    ("enter", "Enter"),
    ("esc", "Esc"),
    ("shift", "Shift"),
    ("ctrl", "Ctrl"),
    ("alt", "Alt"),
    ("left", "←"),
    ("right", "→"),
    ("up", "↑"),
    ("down", "↓"),
    ("click", "Click"),
    ("double-click", "Double-click"),
    ("right-click", "Right-click"),
    ("drag", "Drag"),
    ("scroll", "Scroll"),
];

/// `text` with its `{key:…}` and `{cmd:…}` placeholders filled in from `keys` (the default
/// keymap for videos, the user's own in the tour).
pub fn expand(text: &str, keys: &Keymap) -> Result<Vec<Span>, String> {
    let mut out: Vec<Span> = Vec::new();
    let push_text = |out: &mut Vec<Span>, t: &str| {
        if t.is_empty() {
            return;
        }
        match out.last_mut() {
            Some(Span::Text(s)) => s.push_str(t),
            _ => out.push(Span::Text(t.to_string())),
        }
    };
    let mut rest = text;
    while let Some(i) = rest.find('{') {
        push_text(&mut out, &rest[..i]);
        let after = &rest[i + 1..];
        let j = after.find('}').ok_or_else(|| format!("unclosed {{ in {text:?}"))?;
        let inner = &after[..j];
        match inner.split_once(':') {
            Some(("key", name)) => out.push(Span::Key(key_name(name.trim(), keys)?)),
            Some(("cmd", id)) => {
                let cmd = Cmd::from_id(id.trim()).ok_or_else(|| format!("{{{inner}}}: no command {id}"))?;
                // Some labels carry their key already ("Move freely (G)"): show it once.
                let label = match cmd.label().rfind(" (") {
                    Some(k) if cmd.label().ends_with(')') => &cmd.label()[..k],
                    _ => cmd.label(),
                };
                push_text(&mut out, label);
                if let Some(k) = keys.label(cmd) {
                    push_text(&mut out, " (");
                    out.push(Span::Key(k));
                    push_text(&mut out, ")");
                }
            }
            _ => return Err(format!("{{{inner}}}: not a placeholder (use {{key:…}} or {{cmd:…}})")),
        }
        rest = &after[j + 1..];
    }
    push_text(&mut out, rest);
    Ok(out)
}

/// A placeholder key: a command's first key, or a fixed key.
fn key_name(name: &str, keys: &Keymap) -> Result<String, String> {
    if let Some(cmd) = Cmd::from_id(name) {
        return keys.label(cmd).ok_or_else(|| format!("{{key:{name}}}: {name} has no key (use {{cmd:{name}}})"));
    }
    FIXED_KEYS
        .iter()
        .find(|(n, _)| *n == name)
        .map(|(_, k)| k.to_string())
        .ok_or_else(|| format!("{{key:{name}}}: no command or key {name}"))
}

/// Expanded text as plain words, keys by name ("press G, then Y").
pub fn plain(spans: &[Span]) -> String {
    spans
        .iter()
        .map(|s| match s {
            Span::Text(t) | Span::Key(t) => t.as_str(),
        })
        .collect()
}

/// Expanded text as Markdown, keys as `<kbd>`.
pub fn markdown(spans: &[Span]) -> String {
    spans
        .iter()
        .map(|s| match s {
            Span::Text(t) => t.clone(),
            Span::Key(k) => format!("<kbd>{k}</kbd>"),
        })
        .collect()
}

/// `data/tutorials`, beside `data/help`.
pub fn dir() -> Option<PathBuf> {
    crate::help::dir().and_then(|d| d.parent().map(|p| p.join("tutorials")))
}

/// `--record-tutorial`'s argument as a recipe file and its id: a tutorial's id
/// (`data/tutorials/<id>.ron`), or the path of a recipe kept elsewhere (`….ron`, its id the file's
/// name).
pub fn recipe_path(which: &str) -> Result<(PathBuf, String), String> {
    let given = Path::new(which);
    if given.extension().is_some_and(|x| x == "ron") {
        let id = given.file_stem().ok_or_else(|| format!("{which}: no file name"))?.to_string_lossy().into_owned();
        return Ok((given.to_path_buf(), id));
    }
    Ok((dir().ok_or("no data folder")?.join(format!("{which}.ron")), which.to_string()))
}

/// The folder a recipe's `model` is under: the recipe's own folder if the model is there, then
/// `data/help/models/` (the tutorials'), then `data/` (`examples/Cam.ldr`).
pub fn models_for(path: &Path, recipe: &Recipe) -> Result<PathBuf, String> {
    let help_dir = crate::help::dir().ok_or("no data folder")?;
    let own = path.parent().map(Path::to_path_buf);
    let help = help_dir.join("models");
    let candidates = own.into_iter().chain([help.clone()]).chain(help_dir.parent().map(Path::to_path_buf));
    Ok(candidates.into_iter().find(|d| d.join(&recipe.model).is_file()).unwrap_or(help))
}

/// One recipe file.
pub fn load(path: &Path) -> Result<Recipe, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    read(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// A recipe from its text.
pub fn read(text: &str) -> Result<Recipe, String> {
    // Optional fields are written bare (`camera: "…"`, not `Some("…")`).
    let opts = ron::Options::default().with_default_extension(ron::extensions::Extensions::IMPLICIT_SOME);
    opts.from_str::<Recipe>(text).map_err(|e| e.to_string())
}

/// The recipe as one list of recorder actions: the camera and the title card, then each step as
/// `step:N`, its caption (the default keymap's keys) and its actions; then the end card.
pub fn actions(r: &Recipe) -> Result<Vec<String>, String> {
    let keys = Keymap::default();
    let mut out = Vec::new();
    if let Some(c) = &r.camera {
        out.push(format!("camera:{c}"));
    }
    out.push("card:start".into());
    for (i, s) in r.steps.iter().enumerate() {
        out.push(format!("step:{i}"));
        let caption = plain(&expand(s.caption.as_deref().unwrap_or(&s.title), &keys)?);
        out.push(format!("caption:{caption}"));
        out.extend(s.actions.iter().cloned());
    }
    out.push("step:end".into());
    out.push("caption:".into());
    out.push("card:end".into());
    Ok(out)
}

/// A recipe as RON, laid out as the hand-written ones are (a header comment, the fields in their
/// order, each step's actions on one line), so a saved recipe reads and diffs like them.
pub fn to_ron(r: &Recipe, header: &str) -> String {
    use std::fmt::Write;
    let q = |s: &str| format!("{s:?}");
    let list = |v: &[String]| format!("[{}]", v.iter().map(|a| q(a)).collect::<Vec<_>>().join(", "));
    let mut o = String::new();
    for line in header.lines() {
        let _ = writeln!(o, "// {line}");
    }
    let _ = writeln!(o, "(");
    let _ = writeln!(o, "    title: {},", q(&r.title));
    let _ = writeln!(o, "    summary: {},", q(&r.summary));
    let _ = writeln!(o, "    model: {},", q(&r.model));
    if let Some(c) = &r.camera {
        let _ = writeln!(o, "    camera: {},", q(c));
    }
    if r.simulate {
        let _ = writeln!(o, "    simulate: true,");
    }
    if let Some(t) = r.thumbnail {
        let _ = writeln!(o, "    thumbnail: {t},");
    }
    let _ = writeln!(o, "    steps: [");
    for s in &r.steps {
        let _ = writeln!(o, "        (");
        let _ = writeln!(o, "            title: {},", q(&s.title));
        let _ = writeln!(o, "            text: {},", q(&s.text));
        if let Some(c) = &s.caption {
            let _ = writeln!(o, "            caption: {},", q(c));
        }
        let _ = writeln!(o, "            actions: {},", list(&s.actions));
        if !s.still {
            let _ = writeln!(o, "            still: false,");
        }
        if !s.expect.is_empty() {
            let _ = writeln!(o, "            expect: {},", list(&s.expect));
        }
        let _ = writeln!(o, "        ),");
    }
    let _ = writeln!(o, "    ],");
    let _ = writeln!(o, ")");
    o
}

/// Every recipe in `dir`, by id (the file name), sorted; a file that does not read is an error.
pub fn load_all(dir: &Path) -> Vec<(String, Result<Recipe, String>)> {
    let Ok(entries) = std::fs::read_dir(dir) else { return Vec::new() };
    let mut out: Vec<(String, Result<Recipe, String>)> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "ron"))
        .filter_map(|p| {
            let id = p.file_stem()?.to_str()?.to_string();
            Some((id, load(&p)))
        })
        .collect();
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// YouTube's limits on a title and on a description (characters).
pub const TITLE_MAX: usize = 100;
pub const DESCRIPTION_MAX: usize = 5000;

/// The commands a text names in its placeholders, in order, each once.
pub fn commands_in(text: &str) -> Vec<Cmd> {
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(i) = rest.find('{') {
        let after = &rest[i + 1..];
        let Some(j) = after.find('}') else { break };
        if let Some((_, id)) = after[..j].split_once(':')
            && let Some(c) = Cmd::from_id(id.trim())
            && !out.contains(&c)
        {
            out.push(c);
        }
        rest = &after[j + 1..];
    }
    out
}

/// A command's label without the key some carry ("Move freely (G)" → "Move freely").
fn bare_label(cmd: Cmd) -> &'static str {
    match cmd.label().rfind(" (") {
        Some(k) if cmd.label().ends_with(')') => &cmd.label()[..k],
        _ => cmd.label(),
    }
}

/// Seconds as YouTube writes a time: `1:05`, `1:02:03`.
pub fn clock(secs: f64) -> String {
    let t = secs.max(0.0).floor() as u64;
    let (h, m, s) = (t / 3600, t / 60 % 60, t % 60);
    if h > 0 { format!("{h}:{m:02}:{s:02}") } else { format!("{m}:{s:02}") }
}

/// The written tutorial: the video's title and description, and a Markdown page.
#[derive(Debug, Clone, PartialEq)]
pub struct Written {
    pub title: String,
    pub description: String,
    pub markdown: String,
    /// What YouTube would refuse (too long, angle brackets).
    pub problems: Vec<String>,
    /// Worth knowing but not refused (too short for chapters).
    pub warnings: Vec<String>,
}

/// YouTube's rules for chapters in a description: the first at 0:00, at least three, each at
/// least ten seconds long.
pub const CHAPTER_MIN_SECS: f64 = 10.0;
pub const CHAPTERS_MIN: usize = 3;

/// The chapters YouTube is given: the title card and the steps (`spans`, each step's start and
/// end in the video), a step shorter than ten seconds joined to the next (the last to the one
/// before), the first at 0:00. Each is (start, title). With a warning when there are too few
/// for YouTube to show them.
pub fn chapters(r: &Recipe, spans: &[(f64, f64)]) -> (Vec<(f64, String)>, Option<String>) {
    // (start, end, title): the title card first, as "Intro".
    let mut parts: Vec<(f64, f64, Option<&str>)> = vec![(0.0, spans.first().map_or(0.0, |s| s.0), None)];
    parts.extend(r.steps.iter().zip(spans).map(|(s, &(a, b))| (a, b, Some(s.title.as_str()))));
    let mut groups: Vec<(f64, f64, Vec<&str>)> = Vec::new();
    let mut open: Option<(f64, f64, Vec<&str>)> = None;
    for (a, b, title) in parts {
        let g = open.get_or_insert((a, b, Vec::new()));
        g.1 = b;
        g.2.extend(title);
        if g.1 - g.0 >= CHAPTER_MIN_SECS {
            groups.extend(open.take());
        }
    }
    if let Some(rest) = open {
        match groups.last_mut() {
            Some(last) => {
                last.1 = rest.1;
                last.2.extend(rest.2);
            }
            None => groups.push(rest),
        }
    }
    let out: Vec<(f64, String)> = groups
        .into_iter()
        .enumerate()
        .map(|(i, (a, _, titles))| (if i == 0 { 0.0 } else { a }, if titles.is_empty() { "Intro".to_string() } else { titles.join(" · ") }))
        .collect();
    let warn = (out.len() < CHAPTERS_MIN).then(|| {
        format!("too short for YouTube chapters ({} of at least {CHAPTER_MIN_SECS:.0} s; YouTube needs {CHAPTERS_MIN}): the description lists the steps' times instead", out.len())
    });
    (out, warn)
}

/// Seconds as WebVTT and FFmpeg's metadata write them: `00:01:02.500`.
fn vtt_time(secs: f64) -> String {
    let ms = (secs.max(0.0) * 1000.0).round() as u64;
    format!("{:02}:{:02}:{:02}.{:03}", ms / 3_600_000, ms / 60_000 % 60, ms / 1000 % 60, ms % 1000)
}

/// Text cut into cues of at most `max` characters, at sentence ends where it can, else at a
/// space.
fn cues(text: &str, max: usize) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for sentence in text.split_inclusive(". ").map(str::trim).filter(|t| !t.is_empty()) {
        match out.last_mut() {
            Some(last) if last.chars().count() + 1 + sentence.chars().count() <= max => {
                last.push(' ');
                last.push_str(sentence);
            }
            _ => out.push(sentence.to_string()),
        }
    }
    // A sentence longer than a cue: cut at spaces.
    out.into_iter()
        .flat_map(|c| {
            let mut parts = vec![String::new()];
            for w in c.split(' ') {
                let last = parts.last_mut().unwrap();
                if !last.is_empty() && last.chars().count() + 1 + w.chars().count() > max {
                    parts.push(w.to_string());
                } else {
                    if !last.is_empty() {
                        last.push(' ');
                    }
                    last.push_str(w);
                }
            }
            parts
        })
        .collect()
}

/// The longest subtitle cue (two lines of about 42 characters, as broadcasters keep them).
const CUE_MAX: usize = 84;

/// `subtitles.vtt`: the summary over the title card, then each step's whole text over its span
/// (keys by name), a long text cut into cues timed by their length.
pub fn subtitles(r: &Recipe, spans: &[(f64, f64)]) -> Result<String, String> {
    let keys = Keymap::default();
    let mut v = String::from("WEBVTT\n");
    let mut n = 0;
    let mut block = |v: &mut String, a: f64, b: f64, text: &str| {
        let parts = cues(text, CUE_MAX);
        let total: usize = parts.iter().map(|p| p.chars().count().max(1)).sum();
        let mut t = a;
        for p in parts {
            let len = (b - a) * p.chars().count().max(1) as f64 / total.max(1) as f64;
            n += 1;
            v.push_str(&format!("\n{n}\n{} --> {}\n{p}\n", vtt_time(t), vtt_time(t + len)));
            t += len;
        }
    };
    if let Some(&(first, _)) = spans.first()
        && first > 0.2
    {
        block(&mut v, 0.0, first, &plain(&expand(&r.summary, &keys)?));
    }
    for (s, &(a, b)) in r.steps.iter().zip(spans) {
        block(&mut v, a, b, &plain(&expand(&s.text, &keys)?));
    }
    Ok(v)
}

/// The MP4's own chapters (FFmpeg's metadata file): the title card and every step, so a player
/// can jump to any step (YouTube reads the description instead).
pub fn ffmetadata(r: &Recipe, spans: &[(f64, f64)], duration: f64) -> String {
    let esc = |t: &str| t.chars().flat_map(|c| if "=;#\\\n".contains(c) { vec!['\\', c] } else { vec![c] }).collect::<String>();
    let mut m = format!(";FFMETADATA1\ntitle={}\n", esc(&r.title));
    let mut marks: Vec<(f64, f64, String)> = Vec::new();
    if let Some(&(first, _)) = spans.first()
        && first > 0.0
    {
        marks.push((0.0, first, "Intro".into()));
    }
    for (i, (s, &(a, b))) in r.steps.iter().zip(spans).enumerate() {
        // The last runs to the end of the video (its end card).
        let end = if i + 1 == spans.len().min(r.steps.len()) { duration.max(b) } else { b };
        marks.push((a, end, format!("{}. {}", i + 1, s.title)));
    }
    for (a, b, title) in marks {
        m.push_str(&format!(
            "\n[CHAPTER]\nTIMEBASE=1/1000\nSTART={}\nEND={}\ntitle={}\n",
            (a * 1000.0).round() as u64,
            (b * 1000.0).round() as u64,
            esc(&title)
        ));
    }
    m
}

/// The written tutorial for `r`, recorded: `spans` holds each step's start and end in the video
/// (seconds), `stills` each step's picture (a path relative to the Markdown page).
pub fn written(r: &Recipe, spans: &[(f64, f64)], stills: &[Option<String>]) -> Result<Written, String> {
    let keys = Keymap::default();
    let text = |t: &str| expand(t, &keys);
    let summary = text(&r.summary)?;
    let mut d = format!("{}\n\n", plain(&summary));
    let mut md = format!("# {}\n\n{}\n", r.title, markdown(&summary));
    let mut cmds: Vec<Cmd> = commands_in(&r.summary);
    let (chapters, warning) = if spans.is_empty() { (Vec::new(), None) } else { chapters(r, spans) };
    // Chapters when YouTube will show them; else each step keeps its time.
    let with_chapters = !spans.is_empty() && warning.is_none();
    if with_chapters {
        d.push_str(&format!(
            "Chapters\n{}\n\nSteps\n",
            chapters.iter().map(|(t, title)| format!("{} {title}", clock(*t))).collect::<Vec<_>>().join("\n")
        ));
    }
    for (i, s) in r.steps.iter().enumerate() {
        let body = text(&s.text)?;
        let at = spans.get(i).filter(|_| !with_chapters).map(|t| format!("{}  ", clock(t.0))).unwrap_or_default();
        d.push_str(&format!("{at}{}. {}: {}\n", i + 1, s.title, plain(&body)));
        md.push_str(&format!("\n## {}. {}\n\n{}\n", i + 1, s.title, markdown(&body)));
        if let Some(Some(img)) = stills.get(i) {
            md.push_str(&format!("\n![{}]({img})\n", s.title));
        }
        for c in commands_in(&s.text).into_iter().chain(s.caption.as_deref().map(commands_in).unwrap_or_default()) {
            if !cmds.contains(&c) {
                cmds.push(c);
            }
        }
    }
    let used: Vec<String> = cmds.iter().filter_map(|&c| Some(format!("{}  {}", keys.label(c)?, bare_label(c)))).collect();
    if !used.is_empty() {
        d.push_str(&format!("\nShortcuts used\n{}\n", used.join("\n")));
        md.push_str(&format!(
            "\n## Shortcuts used\n\n{}\n",
            cmds.iter().filter_map(|&c| Some(format!("- <kbd>{}</kbd> {}", keys.label(c)?, bare_label(c)))).collect::<Vec<_>>().join("\n")
        ));
    }
    // The same steps as a guided tour in the app.
    let tour = format!("Try it in the app: Help › Tutorials › {}", crate::tour::name(&r.title));
    d.push_str(&format!("\n{tour}\n\nMade with Kinebrick Studio.\n"));
    md.push_str(&format!("\n{tour}.\n"));
    let mut problems = Vec::new();
    let n = d.chars().count();
    if n > DESCRIPTION_MAX {
        problems.push(format!("the description is {n} characters; YouTube takes {DESCRIPTION_MAX}"));
    }
    for (what, t) in [("title", r.title.as_str()), ("description", d.as_str())] {
        if t.contains(['<', '>']) {
            problems.push(format!("the {what} has < or >, which YouTube refuses"));
        }
    }
    Ok(Written { title: r.title.clone(), description: d, markdown: md, problems, warnings: warning.into_iter().collect() })
}

impl Recipe {
    /// What is wrong with the recipe (empty: nothing): its model under `models`, its
    /// placeholders against the default keymap, its checks, its numbers. Action verbs are
    /// checked by the tests, against the app's source.
    pub fn problems(&self, models: &Path) -> Vec<String> {
        let keys = Keymap::default();
        let mut p = Vec::new();
        if self.title.trim().is_empty() {
            p.push("no title".into());
        }
        if self.title.chars().count() > TITLE_MAX {
            p.push(format!("the title is {} characters; YouTube takes {TITLE_MAX}", self.title.chars().count()));
        }
        if !models.join(&self.model).is_file() {
            p.push(format!("no model {} in {}", self.model, models.display()));
        }
        if let Some(c) = &self.camera
            && c.split(';').filter(|x| x.trim().parse::<f32>().is_ok()).count() != 3
        {
            p.push(format!("camera {c:?} is not yaw;pitch;zoom"));
        }
        if self.steps.is_empty() {
            p.push("no steps".into());
        }
        if let Some(t) = self.thumbnail
            && (t == 0 || t > self.steps.len())
        {
            p.push(format!("thumbnail {t}: there are {} steps (1-based)", self.steps.len()));
        }
        if let Err(e) = expand(&self.summary, &keys) {
            p.push(format!("summary: {e}"));
        }
        for (i, s) in self.steps.iter().enumerate() {
            let at = format!("step {} ({})", i + 1, s.title);
            if s.title.trim().is_empty() {
                p.push(format!("step {}: no title", i + 1));
            }
            for (what, text) in [("text", Some(&s.text)), ("caption", s.caption.as_ref())] {
                if let Some(t) = text
                    && let Err(e) = expand(t, &keys)
                {
                    p.push(format!("{at}: {what}: {e}"));
                }
            }
            if s.actions.is_empty() {
                p.push(format!("{at}: no actions"));
            }
            // What recording a step could not write as an action (`# not recorded: …`).
            for a in s.actions.iter().filter(|a| a.starts_with('#')) {
                p.push(format!("{at}: {}", a.trim_start_matches('#').trim()));
            }
            for e in &s.expect {
                if let Err(e) = Expect::parse(e) {
                    p.push(format!("{at}: expect {e}"));
                }
            }
        }
        p
    }
}

/// `--check-tutorials`: every recipe and its problems; Err when any has one.
pub fn check_all() -> Result<(), String> {
    let dir = dir().ok_or("no data folder")?;
    let models = crate::help::dir().ok_or("no data folder")?.join("models");
    let all = load_all(&dir);
    if all.is_empty() {
        return Err(format!("no tutorials in {}", dir.display()));
    }
    let mut bad = 0;
    for (id, r) in &all {
        let problems = match r {
            Ok(r) => r.problems(&models),
            Err(e) => vec![e.clone()],
        };
        if problems.is_empty() {
            println!("{id}: ok");
        } else {
            bad += 1;
            for p in problems {
                println!("{id}: {p}");
            }
        }
    }
    if bad == 0 { Ok(()) } else { Err(format!("{bad} of {} tutorials have problems", all.len())) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// The action verbs the app takes, read from its source: bare ones (`"none" =>`, `| "hide"`)
    /// and those with an argument (`starts_with("select:")`, `strip_prefix("wait:")`, and the
    /// lists of `"pointer:"`-style prefixes). Generous (any matched string literal of that shape
    /// counts), so it catches a misspelt verb, not every wrong one.
    fn verbs() -> (BTreeSet<String>, BTreeSet<String>) {
        let src = std::fs::read_to_string(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("src/main.rs")).unwrap();
        let verb = |s: &str| !s.is_empty() && s.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' || c == ':');
        let (mut bare, mut prefixed) = (BTreeSet::new(), BTreeSet::new());
        let lits: Vec<(usize, &str)> = {
            let mut v = Vec::new();
            let b = src.as_bytes();
            let mut i = 0;
            while let Some(o) = src[i..].find('"') {
                let start = i + o + 1;
                let Some(len) = src[start..].find('"') else { break };
                v.push((start, &src[start..start + len]));
                i = start + len + 1;
                if i >= b.len() {
                    break;
                }
            }
            v
        };
        for (start, lit) in lits {
            if !verb(lit) {
                continue;
            }
            let before = src[..start - 1].trim_end();
            let after = src[start + lit.len() + 1..].trim_start();
            if lit.ends_with(':') {
                prefixed.insert(lit.to_string());
            } else if before.ends_with("Some((") && after.starts_with(',') {
                // `match s.split_once(':') { Some(("chainpick", k)) => … }`
                prefixed.insert(format!("{lit}:"));
            } else if after.starts_with("=>") || after.starts_with('|') || before.ends_with('|') {
                bare.insert(lit.to_string());
            }
        }
        (bare, prefixed)
    }

    fn unknown_verbs(actions: &[String], bare: &BTreeSet<String>, prefixed: &BTreeSet<String>) -> Vec<String> {
        actions
            .iter()
            .filter(|a| {
                let known = match a.split_once(':') {
                    Some((v, _)) => prefixed.contains(&format!("{v}:")) || bare.contains(a.as_str()),
                    None => bare.contains(a.as_str()),
                };
                !known
            })
            .cloned()
            .collect()
    }

    #[test]
    fn the_shipped_tutorials_read_and_check_out() {
        let all = load_all(&data().join("tutorials"));
        assert!(!all.is_empty(), "no tutorials in data/tutorials");
        let (bare, prefixed) = verbs();
        for (id, r) in all {
            let r = r.unwrap_or_else(|e| panic!("{id}: {e}"));
            let problems = r.problems(&data().join("help/models"));
            assert!(problems.is_empty(), "{id}: {problems:#?}");
            for (i, s) in r.steps.iter().enumerate() {
                let bad = unknown_verbs(&s.actions, &bare, &prefixed);
                assert!(bad.is_empty(), "{id} step {}: unknown actions {bad:?}", i + 1);
            }
        }
    }

    /// The video's shot recipes (`docs/video/<version>/`), recorded by path: each reads, finds its
    /// model and uses only known actions.
    #[test]
    fn the_video_shots_read_and_check_out() {
        let (bare, prefixed) = verbs();
        let videos = data().join("../docs/video");
        let Ok(versions) = std::fs::read_dir(&videos) else { return };
        let mut seen = 0;
        for v in versions.flatten().filter(|e| e.path().is_dir()) {
            for (id, r) in load_all(&v.path()) {
                let path = v.path().join(format!("{id}.ron"));
                let r = r.unwrap_or_else(|e| panic!("{id}: {e}"));
                let problems = r.problems(&models_for(&path, &r).unwrap());
                assert!(problems.is_empty(), "{id}: {problems:#?}");
                for (i, s) in r.steps.iter().enumerate() {
                    let bad = unknown_verbs(&s.actions, &bare, &prefixed);
                    assert!(bad.is_empty(), "{id} step {}: unknown actions {bad:?}", i + 1);
                    for a in s.actions.iter().filter(|a| a.starts_with("camera-to:") || a.starts_with("orbit:")) {
                        assert!(crate::clip_record::camera_move_secs(a).is_some(), "{id} step {}: {a} reads as no move", i + 1);
                    }
                }
                seen += 1;
            }
        }
        assert!(seen > 0, "no shot recipes under {}", videos.display());
    }

    #[test]
    fn camera_moves_read() {
        use crate::clip_record::camera_move_secs as m;
        assert_eq!(m("camera-to:1.2;0.6;0.55;6"), Some((6.0, true)));
        assert_eq!(m("orbit:90;8"), Some((8.0, false)));
        assert_eq!(m("orbit:-45;4;smooth"), Some((4.0, true)));
        assert_eq!(m("camera-to:1;2;3"), None);
        assert_eq!(m("orbit:x;4"), None);
        assert_eq!(m("camera:1;2;3"), None);
    }

    #[test]
    fn the_help_clips_use_known_actions() {
        let clips = crate::help::clip_specs_in(&data().join("help")).unwrap();
        let (bare, prefixed) = verbs();
        for c in clips {
            let bad = unknown_verbs(&c.actions, &bare, &prefixed);
            assert!(bad.is_empty(), "clip {}: unknown actions {bad:?}", c.id);
        }
    }

    #[test]
    fn a_recipe_writes_out_as_it_reads() {
        for (id, r) in load_all(&data().join("tutorials")) {
            let r = r.unwrap();
            let once = to_ron(&r, "A header.");
            let again = read(&once).unwrap_or_else(|e| panic!("{id}: {e}\n{once}"));
            assert_eq!(to_ron(&again, "A header."), once, "{id}");
            assert!(once.starts_with("// A header.\n("), "{id}");
        }
    }

    #[test]
    fn placeholders_take_keys_from_the_keymap() {
        let k = Keymap::default();
        let s = expand("Press {key:grab}, then {key:y}.", &k).unwrap();
        assert_eq!(
            s,
            vec![
                Span::Text("Press ".into()),
                Span::Key("G".into()),
                Span::Text(", then ".into()),
                Span::Key("Y".into()),
                Span::Text(".".into())
            ]
        );
        assert_eq!(plain(&expand("{cmd:grab}", &k).unwrap()), "Move freely (G)");
        assert_eq!(plain(&expand("{cmd:make_submodel}", &k).unwrap()), "Make submodel (Ctrl+G)");
        assert_eq!(markdown(&expand("{key:select_none}", &k).unwrap()), "<kbd>Esc</kbd>");
        assert!(expand("{key:nope}", &k).is_err());
        assert!(expand("{key:tool_swing}", &k).is_err(), "an unbound command has no key to show");
        assert!(expand("{key:grab", &k).is_err());
        assert!(expand("{grab}", &k).is_err());
        // A rebound key follows.
        let mut mine = Keymap::default();
        mine.set(Cmd::Grab, vec![crate::keymap::Chord::shift(egui::Key::M)]);
        assert_eq!(plain(&expand("{key:grab}", &mine).unwrap()), "Shift+M");
    }

    #[test]
    fn the_written_tutorial_reads() {
        let r = load(&data().join("tutorials/first-steps.ron")).unwrap();
        // Long steps: every one a chapter.
        let spans: Vec<(f64, f64)> = (0..r.steps.len()).map(|i| (2.6 + i as f64 * 61.5, 2.6 + (i + 1) as f64 * 61.5)).collect();
        let stills: Vec<Option<String>> = (0..r.steps.len()).map(|i| (i != 1).then(|| format!("img/{:02}.png", i + 1))).collect();
        let w = written(&r, &spans, &stills).unwrap();
        assert!(w.problems.is_empty() && w.warnings.is_empty(), "{:?} {:?}", w.problems, w.warnings);
        assert!(w.description.starts_with("Select a gear"), "{}", w.description);
        assert!(w.description.contains("Chapters\n0:00 Select a part\n1:04 Move it with the keyboard\n"), "{}", w.description);
        assert!(w.description.contains("\nSteps\n1. Select a part: Click a part"), "{}", w.description);
        assert!(w.description.contains("2. Move it with the keyboard: Press G to move the selection, Y"), "{}", w.description);
        // Short steps: no chapters, the steps keep their times.
        let short: Vec<(f64, f64)> = (0..r.steps.len()).map(|i| (2.6 + i as f64 * 2.0, 4.6 + i as f64 * 2.0)).collect();
        let w = written(&r, &short, &stills).unwrap();
        assert_eq!(w.warnings.len(), 1, "{:?}", w.warnings);
        assert!(!w.description.contains("Chapters"), "{}", w.description);
        assert!(w.description.contains("0:04  2. Move it with the keyboard"), "{}", w.description);
        assert!(w.description.contains("Shortcuts used\nG  Move freely\n"), "{}", w.description);
        assert!(!w.description.contains('{'), "every placeholder filled: {}", w.description);
        assert!(w.markdown.contains("Press <kbd>G</kbd>"), "{}", w.markdown);
        assert!(w.markdown.contains("![Select a part](img/01.png)"));
        assert!(!w.markdown.contains("img/02.png"), "a step with no still has no picture");
        assert_eq!(clock(3725.4), "1:02:05");
        assert_eq!(clock(65.0), "1:05");
    }

    #[test]
    fn youtube_limits_are_checked() {
        let mut r = load(&data().join("tutorials/first-steps.ron")).unwrap();
        r.steps[0].text = "x".repeat(DESCRIPTION_MAX);
        r.title = "a <b> c".into();
        let w = written(&r, &[], &[]).unwrap();
        let has = |p: &str| w.problems.iter().any(|x| x.contains(p));
        // The title is in the description too (the line on the tour), so both refuse the `<`.
        assert!(has("the description is") && has("the title has <") && has("the description has <"), "{:?}", w.problems);
        assert!(w.description.contains("Try it in the app: Help › Tutorials › A <b> c"), "{}", w.description);
    }

    fn recipe(steps: &[&str]) -> Recipe {
        Recipe {
            title: "T".into(),
            summary: "Sum.".into(),
            model: "gears.ldr".into(),
            camera: None,
            simulate: false,
            thumbnail: None,
            steps: steps
                .iter()
                .map(|t| Step {
                    title: t.to_string(),
                    text: format!("{t} text."),
                    caption: None,
                    actions: vec!["none".into()],
                    still: true,
                    expect: vec![],
                })
                .collect(),
        }
    }

    #[test]
    fn short_steps_join_into_chapters() {
        let r = recipe(&["A", "B", "C", "D", "E"]);
        // Intro 0–2, A 2–6, B 6–14, C 14–30, D 30–33, E 33–36.
        let spans = [(2.0, 6.0), (6.0, 14.0), (14.0, 30.0), (30.0, 33.0), (33.0, 36.0)];
        let (c, warn) = chapters(&r, &spans);
        assert_eq!(c, vec![(0.0, "A · B".to_string()), (14.0, "C · D · E".to_string())], "D and E are short and last: they join C");
        assert!(warn.is_some(), "two chapters are too few");
        let spans = [(2.0, 12.0), (12.0, 24.0), (24.0, 40.0), (40.0, 42.0), (42.0, 55.0)];
        let (c, warn) = chapters(&r, &spans);
        assert_eq!(c, vec![(0.0, "A".to_string()), (12.0, "B".to_string()), (24.0, "C".to_string()), (40.0, "D · E".to_string())]);
        assert!(warn.is_none());
    }

    #[test]
    fn subtitles_and_metadata_are_timed() {
        let mut r = recipe(&["A", "B"]);
        r.steps[1].text =
            format!("{} Then the second sentence, which is long enough to need a cue of its own here.", "First sentence is short.");
        let spans = [(2.5, 4.0), (4.0, 10.0)];
        let v = subtitles(&r, &spans).unwrap();
        assert!(v.starts_with("WEBVTT\n\n1\n00:00:00.000 --> 00:00:02.500\nSum.\n"), "{v}");
        assert!(v.contains("00:00:02.500 --> 00:00:04.000\nA text.\n"), "{v}");
        assert_eq!(v.matches(" --> ").count(), 4, "the long text is two cues: {v}");
        assert!(
            v.trim_end().ends_with("--> 00:00:10.000\nThen the second sentence, which is long enough to need a cue of its own here."),
            "{v}"
        );
        let m = ffmetadata(&r, &spans, 13.0);
        assert!(m.starts_with(";FFMETADATA1\ntitle=T\n"));
        assert!(m.contains("START=0\nEND=2500\ntitle=Intro"));
        assert!(m.contains("START=4000\nEND=13000\ntitle=2. B"), "the last runs to the end: {m}");
        assert_eq!(cues("one two three", 7), vec!["one two".to_string(), "three".to_string()]);
    }

    #[test]
    fn checks_parse() {
        assert_eq!(Expect::parse("cmd:grab"), Ok(Expect::Cmd(Cmd::Grab)));
        assert_eq!(Expect::parse("selected:2,3"), Ok(Expect::Selected(vec![2, 3])));
        assert_eq!(Expect::parse("selected-none"), Ok(Expect::SelectedNone));
        assert_eq!(Expect::parse("moved:5"), Ok(Expect::Moved(5)));
        assert_eq!(Expect::parse("mode:simulate"), Ok(Expect::Simulate(true)));
        assert_eq!(Expect::parse("added:3648b.dat"), Ok(Expect::Added("3648b".into())));
        assert_eq!(Expect::parse("pane:Play"), Ok(Expect::Pane("Play".into())));
        for bad in ["cmd:nope", "selected:", "moved:x", "mode:other", "dance"] {
            assert!(Expect::parse(bad).is_err(), "{bad}");
        }
    }
}
