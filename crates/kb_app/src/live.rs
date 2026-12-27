//! The live link: `--mcp` reaches the open window, off unless the user turns it on
//! (`docs/research/mcp.md`). The app listens on `127.0.0.1` at a random port; the port and a token
//! are in a file in the user's config folder. One JSON message a line. Requests reach the frame
//! loop as winit user events, so they also arrive when a covered window has stopped drawing.
//!
//! Reading is here; changes are in `live_edit`, each one undo step, and none saves: opening and
//! saving, after the builder agreed, are in `live_file`. Parts are
//! named by [`kb_sim::handles`].

use egui_winit::winit::event_loop::EventLoopProxy;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{IpAddr, Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The longest line either side takes (a picture is base64 in the reply, which is not limited).
const MAX_REQUEST: u64 = 64 * 1024;
/// How long a connection may wait to give its token.
const AUTH_WAIT: Duration = Duration::from_secs(5);
/// How long `--mcp` waits for an answer: the frame loop may be held by a file dialog.
const ANSWER_WAIT: Duration = Duration::from_secs(180);

/// What an agent can ask of the window.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Op {
    Status,
    Check,
    Parts {
        text: Option<String>,
        parts: Vec<String>,
        connectors: bool,
        limit: usize,
    },
    Picture(crate::live_picture::Picture),
    Edit(kb_sim::agent_edit::Change),
    Undo {
        redo: bool,
    },
    Simulate {
        seconds: f64,
        /// As fast as it computes; `None`: for a long run only.
        #[serde(default)]
        fast: Option<bool>,
        pictures: usize,
        picture: crate::live_picture::Picture,
        #[serde(default)]
        valves: Vec<(String, i8)>,
        /// Parts to explain as the run ends: what holds and pushes them.
        #[serde(default)]
        explain: Vec<String>,
    },
    PartConnectors {
        part: String,
    },
    Balls(kb_sim::ball_check::BallCheck),
    Helper {
        kind: String,
        parts: Vec<String>,
        resize: i32,
    },
    FindCams,
    Look(crate::live_look::LookChange),
    Select {
        parts: Vec<String>,
    },
    Submodel {
        parts: Vec<String>,
        name: Option<String>,
        release: bool,
    },
    Controller {
        part: Option<String>,
        setting: Option<i32>,
    },
    Hub(crate::live_edit::HubRequest),
    /// *Real motors* on or off: motors slow under load, from their power.
    RealMotors(bool),
    /// Build, Simulate, or stop what plays (a play, a play in Build, a ball run).
    Mode {
        mode: String,
    },
    Camera(crate::live_view::CameraRequest),
    Hide(crate::live_view::HideRequest),
    Render(crate::live_view::RenderRequest),
    ExplainPart {
        part: String,
    },
    ExplainLink {
        a: String,
        b: String,
    },
    // Opens a model file; `discard`: dropping the open model's unsaved changes.
    Open {
        file: String,
        discard: bool,
    },
    // Saves the model: in place, or as `file`; `replace`: over a file already there.
    Save {
        file: Option<String>,
        replace: bool,
    },
    /// Profiling the play worker on or off (`None`: as it is), and the latest `seconds` of it.
    Profile {
        on: Option<bool>,
        seconds: usize,
    },
}

/// One request an agent sent, for the status bar's list.
#[derive(Debug, Clone)]
pub struct Logged {
    id: u64,
    pub at: Instant,
    /// The tool and what it was asked, in a line.
    pub what: String,
    /// How it ended: `None` while the window is still working on it.
    pub done: Option<Result<(), String>>,
    /// How long the answer took.
    pub took: Duration,
}

/// The requests agents sent since the app started, the latest last (at most [`LOG_MAX`]). It
/// outlives the link, so the list is still there after agents are shut out.
pub type Log = Arc<Mutex<std::collections::VecDeque<Logged>>>;
const LOG_MAX: usize = 200;

/// Lists a request as under way. Returns its number, for [`log_done`].
fn log_start(log: &Log, what: String) -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    let id = NEXT.fetch_add(1, Ordering::Relaxed);
    if let Ok(mut l) = log.lock() {
        if l.len() >= LOG_MAX {
            l.pop_front();
        }
        l.push_back(Logged { id, at: Instant::now(), what, done: None, took: Duration::ZERO });
    }
    id
}

fn log_done(log: &Log, id: u64, answer: &Result<Value, String>) {
    if let Ok(mut l) = log.lock()
        && let Some(e) = l.iter_mut().rev().find(|e| e.id == id)
    {
        e.took = e.at.elapsed();
        e.done = Some(answer.as_ref().map(|_| ()).map_err(Clone::clone));
    }
}

impl Op {
    /// The tool an agent called and what it asked, in a line.
    pub fn label(&self) -> String {
        let list = |v: &[String]| v.join(", ");
        match self {
            Op::Status => "live_status".into(),
            Op::Check => "live_check".into(),
            Op::Parts { text, parts, .. } => match (text, parts.is_empty()) {
                (Some(t), _) => format!("live_parts \"{t}\""),
                (None, false) => format!("live_parts {}", list(parts)),
                (None, true) => "live_parts".into(),
            },
            Op::Picture(p) if p.views.is_empty() => "live_render".into(),
            Op::Picture(p) => format!("live_render {}", list(&p.views)),
            Op::Edit(c) => {
                // The change's name, then its arguments as `key=value`.
                let v = serde_json::to_value(c).unwrap_or_default();
                let mut s = v["change"].as_str().unwrap_or("change").to_string();
                for (k, x) in v.as_object().into_iter().flatten() {
                    if k != "change" && !x.is_null() {
                        let x = x.as_str().map_or_else(|| x.to_string(), str::to_string);
                        s.push_str(&format!(" {k}={x}"));
                    }
                }
                s
            }
            Op::Undo { redo: false } => "undo".into(),
            Op::Undo { redo: true } => "redo".into(),
            Op::Simulate { seconds, pictures: 0, .. } => format!("simulate {seconds} s"),
            Op::Simulate { seconds, pictures, .. } => format!("simulate {seconds} s, {pictures} pictures"),
            Op::PartConnectors { part } => format!("part_connectors {part}"),
            Op::Balls(q) => match q.at {
                Some(at) => format!("drop_balls {} s at {at:?}", q.seconds),
                None => format!("drop_balls {} s", q.seconds),
            },
            Op::Helper { kind, parts, .. } => format!("add_helper {kind} on {}", list(parts)),
            Op::FindCams => "find_cams".into(),
            Op::Look(c) => {
                let v = serde_json::to_value(c).unwrap_or_default();
                let mut s = "set_look".to_string();
                for (k, x) in v.as_object().into_iter().flatten() {
                    if !x.is_null() {
                        let x = x.as_str().map_or_else(|| x.to_string(), str::to_string);
                        s.push_str(&format!(" {k}={x}"));
                    }
                }
                s
            }
            Op::Select { parts } if parts.is_empty() => "select none".into(),
            Op::Select { parts } => format!("select {}", list(parts)),
            Op::Submodel { parts, release: true, .. } => format!("release_submodel {}", list(parts)),
            Op::Submodel { parts, name: Some(n), .. } => format!("make_submodel {n} of {}", list(parts)),
            Op::Submodel { parts, .. } => format!("make_submodel {}", list(parts)),
            Op::Controller { part: Some(p), setting: Some(s) } => format!("set_controller {p} {s}"),
            Op::Controller { .. } => "set_controller".into(),
            Op::RealMotors(on) => format!("set_simulation real_motors {}", if *on { "on" } else { "off" }),
            Op::Mode { mode } => format!("set_mode {mode}"),
            Op::Camera(q) => format!("set_camera {} {}", q.view.as_deref().unwrap_or(""), list(&q.focus)),
            Op::Hide(q) => format!("hide_parts {} {}", q.how, list(&q.parts)),
            Op::ExplainPart { part } => format!("explain_part {part}"),
            Op::ExplainLink { a, b } => format!("explain_link {a}–{b}"),
            Op::Render(q) => match &q.file {
                Some(f) => format!("render_final {f}"),
                None if q.cancel => "render_final cancel".into(),
                None => "render_final".into(),
            },
            Op::Hub(q) => match (&q.hub, q.program.is_some()) {
                (Some(h), true) => format!("hub_program {h}, new program"),
                (Some(h), false) => format!("hub_program {h}"),
                (None, _) => "hub_program".into(),
            },
            Op::Open { file, discard } => format!("open_model {file}{}", if *discard { " (dropping changes)" } else { "" }),
            Op::Save { file: Some(f), .. } => format!("save_model as {f}"),
            Op::Save { file: None, .. } => "save_model".into(),
            Op::Profile { on: Some(true), .. } => "live_profile on".into(),
            Op::Profile { on: Some(false), .. } => "live_profile off".into(),
            Op::Profile { on: None, .. } => "live_profile".into(),
        }
    }
}

/// A request on its way to the frame loop.
#[derive(Debug)]
pub struct Request {
    /// The connection it came by.
    peer: u64,
    op: Op,
    reply: Sender<Result<Value, String>>,
}

#[derive(Serialize, Deserialize)]
struct Address {
    port: u16,
    token: String,
    /// The window's id (`w1`, `w2`…); empty from an app before windows had ids.
    #[serde(default)]
    window: String,
}

/// The command that adds this app's MCP server to Claude Code, for every folder.
pub(crate) fn agent_command() -> String {
    let exe = std::env::current_exe().map_or_else(|_| "kinebrick-studio".to_string(), |p| p.display().to_string());
    format!("claude mcp add kinebrick --scope user -- \"{exe}\" --mcp")
}

/// The file with the port and token. `KB_LIVE_FILE` moves it (tests).
fn address_file() -> PathBuf {
    std::env::var_os("KB_LIVE_FILE").map_or_else(|| kb_sim::paths::config_dir().join("live.json"), PathBuf::from)
}

/// The folder where every window with agents let in leaves its own address file, `<id>.json`:
/// beside the address file, so `KB_LIVE_FILE` moves it too.
fn windows_dir() -> PathBuf {
    let file = address_file();
    let stem = file.file_stem().map_or_else(|| "live".into(), |s| s.to_string_lossy().into_owned());
    file.with_file_name(format!("{stem}-windows"))
}

/// The address in `file`, if a window is listening at it.
fn listening(file: &std::path::Path) -> Option<Address> {
    let a: Address = serde_json::from_str(&std::fs::read_to_string(file).ok()?).ok()?;
    TcpStream::connect_timeout(&SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), a.port), Duration::from_millis(300)).is_ok().then_some(a)
}

/// Takes the lowest free id (`w1`, `w2`…) for a window: its file is made new, so two windows
/// starting at once cannot both take one. A file left by a window that is gone is taken over.
/// Returns the id and the address text, with the id in it.
fn claim_window(port: u16, token: &str) -> io::Result<(String, PathBuf, String)> {
    let dir = windows_dir();
    std::fs::create_dir_all(&dir)?;
    for n in 1..1000 {
        let id = format!("w{n}");
        let path = dir.join(format!("{id}.json"));
        let text = serde_json::to_string(&Address { port, token: token.to_string(), window: id.clone() }).map_err(io::Error::other)?;
        for _ in 0..2 {
            let mut o = std::fs::OpenOptions::new();
            o.write(true).create_new(true);
            #[cfg(unix)]
            std::os::unix::fs::OpenOptionsExt::mode(&mut o, 0o600);
            match o.open(&path) {
                Ok(mut f) => {
                    f.write_all(text.as_bytes())?;
                    return Ok((id, path, text));
                }
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => {
                    // Another window's, or one being written right now: the next id.
                    if listening(&path).is_some() || std::fs::metadata(&path).is_ok_and(|m| m.len() == 0) {
                        break;
                    }
                    let _ = std::fs::remove_file(&path);
                }
                Err(e) => return Err(e),
            }
        }
    }
    Err(io::Error::other("no free window id"))
}

/// Readable by this user alone: `%APPDATA%` is on Windows, and the mode sees to it elsewhere.
fn write_private(path: &std::path::Path, text: &str) -> io::Result<()> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let _ = std::fs::remove_file(path);
    let mut o = std::fs::OpenOptions::new();
    o.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut o, 0o600);
    o.open(path)?.write_all(text.as_bytes())
}

fn new_token() -> io::Result<String> {
    let mut bytes = [0u8; 32];
    getrandom::fill(&mut bytes).map_err(|e| io::Error::other(e.to_string()))?;
    Ok(bytes.iter().map(|b| format!("{b:02x}")).collect())
}

/// The listening side, in the app. Dropping it closes every connection.
#[derive(Debug)]
pub struct Live {
    addr: SocketAddr,
    file: PathBuf,
    stop: Arc<AtomicBool>,
    peers: Arc<Mutex<Vec<TcpStream>>>,
    connected: Arc<AtomicUsize>,
    /// What this window writes in the address file.
    text: String,
    /// Whether the shared address file is this window's: agents that pick no window, and apps
    /// from before windows had ids, reach the window that has it. With another window open that
    /// has it, this one takes the file when that one closes.
    holds: Arc<AtomicBool>,
    /// The window's id for agents (`w1`, `w2`…), and its own address file.
    id: String,
    window_file: PathBuf,
}

/// Whether the address file names a window that is listening (not this one's `ours`).
fn held_by_other(file: &std::path::Path, ours: &str) -> bool {
    std::fs::read_to_string(file).is_ok_and(|t| t != ours) && listening(file).is_some()
}

impl Live {
    pub fn start(proxy: EventLoopProxy<Request>, log: Log) -> io::Result<Self> {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))?;
        let addr = listener.local_addr()?;
        let token = new_token()?;
        let file = address_file();
        let (id, window_file, text) = claim_window(addr.port(), &token)?;
        // A second window leaves the link with the first (overwriting the file moved the agents
        // to it, and closing either window took the file away from both), and takes it when the
        // first closes.
        let (holds, stop) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
        if held_by_other(&file, &text) {
            let (file, text, holds, stop) = (file.clone(), text.clone(), holds.clone(), stop.clone());
            std::thread::spawn(move || {
                while !holds.load(Ordering::Relaxed) && !stop.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_secs(1));
                    if !stop.load(Ordering::Relaxed) && !held_by_other(&file, &text) && write_private(&file, &text).is_ok() {
                        holds.store(true, Ordering::Relaxed);
                    }
                }
            });
        } else {
            write_private(&file, &text)?;
            holds.store(true, Ordering::Relaxed);
        }
        let live = Self { addr, file, stop, peers: Arc::default(), connected: Arc::default(), text, holds, id, window_file };
        let (stop, peers, connected) = (live.stop.clone(), live.peers.clone(), live.connected.clone());
        std::thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                if stop.load(Ordering::Relaxed) {
                    break;
                }
                let (token, proxy, peers, connected, log) = (token.clone(), proxy.clone(), peers.clone(), connected.clone(), log.clone());
                std::thread::spawn(move || {
                    if let Err(e) = serve(stream, &token, &proxy, &peers, &connected, &log) {
                        eprintln!("live link: {e}");
                    }
                });
            }
        });
        Ok(live)
    }

    /// Agents connected now.
    pub fn connected(&self) -> usize {
        self.connected.load(Ordering::Relaxed)
    }

    /// Whether agents that pick no window reach this one (false while another open window was
    /// there first).
    pub fn holds_link(&self) -> bool {
        self.holds.load(Ordering::Relaxed)
    }

    /// The window's id for agents (`w1`, `w2`…).
    pub fn id(&self) -> &str {
        &self.id
    }
}

impl Drop for Live {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        // Wakes the thread waiting in `accept`.
        let _ = TcpStream::connect_timeout(&self.addr, Duration::from_millis(200));
        if let Ok(peers) = self.peers.lock() {
            for p in peers.iter() {
                let _ = p.shutdown(Shutdown::Both);
            }
        }
        // Only its own: the file may be another window's by now.
        for f in [&self.file, &self.window_file] {
            if std::fs::read_to_string(f).is_ok_and(|t| t == self.text) {
                let _ = std::fs::remove_file(f);
            }
        }
    }
}

/// One line, at most [`MAX_REQUEST`] long; `None` at the end of the stream or past the limit.
fn read_request(reader: &mut BufReader<TcpStream>) -> io::Result<Option<String>> {
    let mut line = String::new();
    reader.by_ref().take(MAX_REQUEST).read_line(&mut line)?;
    Ok(line.ends_with('\n').then_some(line))
}

fn serve(
    stream: TcpStream,
    token: &str,
    proxy: &EventLoopProxy<Request>,
    peers: &Mutex<Vec<TcpStream>>,
    connected: &AtomicUsize,
    log: &Log,
) -> io::Result<()> {
    stream.set_read_timeout(Some(AUTH_WAIT))?;
    let mut writer = stream.try_clone()?;
    let mut reader = BufReader::new(stream.try_clone()?);
    let Some(line) = read_request(&mut reader)? else { return Ok(()) };
    if serde_json::from_str::<Value>(&line).ok().as_ref().and_then(|v| v["token"].as_str()) != Some(token) {
        return Ok(());
    }
    // On every handle: on Windows a clone keeps the timeout it was made with, and an idle agent
    // was dropped after it.
    stream.set_read_timeout(None)?;
    reader.get_ref().set_read_timeout(None)?;
    if let Ok(mut p) = peers.lock() {
        p.push(stream);
    }
    writeln!(writer, "{}", json!({"ok": true}))?;
    connected.fetch_add(1, Ordering::Relaxed);
    let served = answer_requests(&mut reader, &mut writer, proxy, log);
    connected.fetch_sub(1, Ordering::Relaxed);
    served
}

fn answer_requests(
    reader: &mut BufReader<TcpStream>,
    writer: &mut TcpStream,
    proxy: &EventLoopProxy<Request>,
    log: &Log,
) -> io::Result<()> {
    static PEERS: AtomicU64 = AtomicU64::new(0);
    let peer = PEERS.fetch_add(1, Ordering::Relaxed);
    while let Some(line) = read_request(reader)? {
        let answer = match serde_json::from_str::<Op>(&line) {
            Err(e) => {
                let answer = Err(format!("bad request: {e}"));
                log_done(log, log_start(log, "a request the app could not read".into()), &answer);
                answer
            }
            Ok(op) => {
                let id = log_start(log, op.label());
                let (reply, rx) = channel();
                let answer = if proxy.send_event(Request { peer, op, reply }).is_err() {
                    Err("the window is closing".to_string())
                } else {
                    rx.recv().unwrap_or_else(|_| Err("the window dropped the request".into()))
                };
                log_done(log, id, &answer);
                answer
            }
        };
        let line = match answer {
            Ok(v) => json!({"ok": v}),
            Err(e) => json!({"error": e}),
        };
        writeln!(writer, "{line}")?;
    }
    Ok(())
}

/// The other side, in `--mcp`.
#[derive(Debug)]
pub struct Client {
    writer: TcpStream,
    reader: BufReader<TcpStream>,
}

const CLOSED: &str = "Kinebrick Studio is not open with agents allowed. Open it and turn on Settings > Agents (developer mode).";

/// The windows agents can reach now, by id.
fn open_windows() -> Vec<Address> {
    let Ok(dir) = std::fs::read_dir(windows_dir()) else { return Vec::new() };
    let mut v: Vec<Address> =
        dir.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|x| x == "json")).filter_map(|p| listening(&p)).collect();
    v.sort_by_key(|a| a.window.trim_start_matches('w').parse::<u32>().unwrap_or(u32::MAX));
    v
}

/// What each open window holds, for `live_windows`: its id, model, parts, mode and unsaved files.
pub fn windows() -> Vec<Value> {
    open_windows()
        .iter()
        .map(|a| {
            let status = Client::connect_at(a).and_then(|mut c| c.call(&Op::Status).map_err(|e| e.to_string())?);
            match status {
                Ok(s) => json!({
                    "window": a.window,
                    "model": s["model"],
                    "parts": s["parts"],
                    "mode": s["mode"],
                    "files_with_unsaved_changes": s["files_with_unsaved_changes"],
                }),
                Err(e) => json!({"window": a.window, "error": e}),
            }
        })
        .collect()
}

impl Client {
    /// Connects to window `window` (`w2`), or with none chosen to the one window open; with
    /// several open and none chosen, the error lists them. Returns the id of the window reached
    /// (empty for an app from before windows had ids).
    pub fn connect(window: Option<&str>) -> Result<(Self, String), String> {
        let open = open_windows();
        let a = match window {
            Some(w) => open
                .into_iter()
                .find(|a| a.window.eq_ignore_ascii_case(w.trim()))
                .ok_or_else(|| format!("window {w} is not open (or does not let agents in); live_windows lists the open ones"))?,
            None if open.len() > 1 => {
                let list: Vec<String> = windows()
                    .iter()
                    .map(|w| format!("{} ({})", w["window"].as_str().unwrap_or("?"), w["model"].as_str().unwrap_or("no model")))
                    .collect();
                return Err(format!("{} Kinebrick windows are open: {}. Pick one with use_window first.", list.len(), list.join(", ")));
            }
            None => match open.into_iter().next() {
                Some(a) => a,
                // An app from before windows had ids writes only the shared file.
                None => serde_json::from_str(&std::fs::read_to_string(address_file()).map_err(|_| CLOSED)?).map_err(|_| CLOSED)?,
            },
        };
        let id = a.window.clone();
        Ok((Self::connect_at(&a)?, id))
    }

    fn connect_at(a: &Address) -> Result<Self, String> {
        let at = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), a.port);
        let stream = TcpStream::connect_timeout(&at, Duration::from_secs(2)).map_err(|_| CLOSED)?;
        stream.set_read_timeout(Some(ANSWER_WAIT)).map_err(|e| e.to_string())?;
        let mut c = Self { writer: stream.try_clone().map_err(|e| e.to_string())?, reader: BufReader::new(stream) };
        writeln!(c.writer, "{}", json!({"token": a.token})).map_err(|e| e.to_string())?;
        c.read().map_err(|_| "the window refused the token in its own file".to_string())?;
        Ok(c)
    }

    fn read(&mut self) -> io::Result<Value> {
        let mut line = String::new();
        if self.reader.read_line(&mut line)? == 0 {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
        serde_json::from_str(&line).map_err(io::Error::other)
    }

    /// The window's answer. The outer error means the connection is gone.
    pub fn call(&mut self, op: &Op) -> io::Result<Result<Value, String>> {
        // A ball run may be let compute longer than the usual wait.
        let wait = match op {
            Op::Balls(q) => ANSWER_WAIT.max(q.wall_limit() + Duration::from_secs(60)),
            _ => ANSWER_WAIT,
        };
        self.reader.get_ref().set_read_timeout(Some(wait))?;
        writeln!(self.writer, "{}", serde_json::to_string(op).map_err(io::Error::other)?)?;
        let mut v = self.read()?;
        Ok(match v["error"].as_str() {
            Some(e) => Err(e.to_string()),
            None => Ok(v["ok"].take()),
        })
    }
}

impl crate::App {
    /// Turns the link on or off to match.
    pub(crate) fn set_live(&mut self, on: bool) {
        if !on {
            self.live = None;
        } else if self.live.is_none()
            && let Some(proxy) = self.live_proxy.clone()
        {
            match Live::start(proxy, self.live_log.clone()) {
                Ok(l) => {
                    if !l.holds_link() {
                        self.message =
                            Some(format!("Another Kinebrick window is open: agents reach this one as {} (use_window {}).", l.id(), l.id()));
                    }
                    self.live = Some(l);
                }
                Err(e) => self.message = Some(format!("Could not let agents in: {e}")),
            }
        }
    }

    /// Lets agents in, or shuts them out: the status bar's switch and its key. It is the
    /// setting (**Agents › Let agents reach this window**), saved; a scripted run leaves the
    /// user's settings alone and turns only its own link on or off.
    pub(crate) fn toggle_agents(&mut self) {
        let on = self.live.is_none();
        if self.scripted() {
            self.args.allow_agents = on;
        } else {
            self.args.allow_agents &= on;
            self.settings.agents = on;
            // An open Settings window shows it, and does not put the old value back.
            if let Some(d) = &mut self.settings_draft {
                d.agents = on;
            }
            if let Err(e) = self.settings.save() {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        self.set_live(self.args.allow_agents || (self.settings.agents && !self.scripted()));
        if self.live.is_some() == on {
            self.message = Some(if on { "Agents can reach this window" } else { "Agents are shut out of this window" }.into());
        }
    }

    /// Whether an agent's request may go to the model in front: not once the builder went to
    /// another tab than the agent knows of. Its handles mean other parts there, so it has to look
    /// (`live_status`) before it goes on.
    fn agent_follows(&mut self, r: &Request) -> Result<(), String> {
        let front = self.front_tab();
        match r.op {
            // What tells it which model is in front, and what is not about a model.
            Op::Status => drop(self.agent_tabs.insert(r.peer, front)),
            Op::Open { .. } | Op::Profile { .. } | Op::PartConnectors { .. } => {}
            _ => {
                if *self.agent_tabs.entry(r.peer).or_insert(front) != front {
                    let name = self.tab_list().into_iter().find(|t| t.front).map(|t| t.name).unwrap_or_default();
                    return Err(format!(
                        "the builder has another tab in front now ({name}): nothing was done. Call live_status, and use the handles of that model, or ask the builder to go back to the other tab"
                    ));
                }
            }
        }
        Ok(())
    }

    pub(crate) fn live_request(&mut self, r: Request) {
        if let Err(e) = self.agent_follows(&r) {
            let _ = r.reply.send(Err(e));
            return;
        }
        match r.op {
            Op::Status => drop(r.reply.send(Ok(self.live_status()))),
            Op::Check => self.live_check(r.reply),
            Op::Parts { text, parts, connectors, limit } => {
                let q = kb_sim::agent::PartsQuery { text, handles: parts, connectors, limit };
                drop(r.reply.send(self.live_parts(&q)))
            }
            Op::Picture(p) => drop(r.reply.send(self.live_picture(&p))),
            Op::Edit(c) => self.live_edit(&c, r.reply),
            Op::Undo { redo } => self.live_undo(redo, r.reply),
            Op::Simulate { seconds, fast, pictures, picture, valves, explain } => {
                self.live_simulate(seconds, fast, pictures, picture, &valves, &explain, r.reply)
            }
            Op::Balls(q) => self.live_balls(q, r.reply),
            Op::Helper { kind, parts, resize } => self.live_helper(&kind, &parts, resize, r.reply),
            Op::FindCams => self.live_find_cams(r.reply),
            Op::Look(c) => drop(r.reply.send(self.live_look(&c))),
            Op::Select { parts } => drop(r.reply.send(self.live_select(&parts))),
            Op::Submodel { parts, name, release } => self.live_submodel(&parts, name.as_deref(), release, r.reply),
            Op::Controller { part, setting } => drop(r.reply.send(self.live_controller(part.as_deref(), setting))),
            Op::Hub(q) => self.live_hub(q, r.reply),
            Op::RealMotors(on) => drop(r.reply.send(self.live_real_motors(on))),
            Op::Mode { mode } => drop(r.reply.send(self.live_mode(&mode))),
            Op::Camera(q) => drop(r.reply.send(self.live_camera(&q))),
            Op::Hide(q) => drop(r.reply.send(self.live_hide(&q))),
            Op::Render(q) => drop(r.reply.send(self.live_render_final(&q))),
            Op::ExplainPart { part } => drop(r.reply.send(self.live_explain_part(&part))),
            Op::ExplainLink { a, b } => drop(r.reply.send(self.live_explain_link(&a, &b))),
            Op::Open { file, discard } => {
                if self.live_open(&file, discard, r.reply) {
                    self.agent_tabs.insert(r.peer, self.front_tab());
                }
            }
            Op::Save { file, replace } => drop(r.reply.send(self.live_save(file.as_deref(), replace))),
            Op::Profile { on, seconds } => drop(r.reply.send(Ok(self.live_profile(on, seconds)))),
            Op::PartConnectors { part } => {
                let answer = match &self.lib {
                    Ok(lib) => kb_sim::agent_edit::part_connectors(
                        kb_sim::agent_edit::Libs { lib, store: &self.store, cache: &self.cache, collide: None },
                        &part,
                    ),
                    Err(e) => Err(format!("the parts library is not open: {e}")),
                };
                drop(r.reply.send(answer))
            }
        }
    }

    fn live_status(&self) -> Value {
        let window = self.live.as_ref().map(|l| l.id().to_string());
        let Some(m) = &self.model else { return json!({"window": window, "model": null, "ready": false, "tabs": self.live_tabs()}) };
        let mut v = json!({
            "window": window,
            "tabs": self.live_tabs(),
            "model": m.model.loaded.path,
            "untitled": m.model.untitled,
            "files_with_unsaved_changes": m.model.edited().len(),
            "parts": m.model.loaded.scene.instances.len(),
            "mode": if m.build { "build" } else { "simulate" },
            "playing": m.model.playing || m.build_play,
            "ball_run": m.model.balls.is_some() || m.model.ball_prep.is_some(),
            "ready": m.all_ready(),
            "tool_in_progress": m.tool_in_progress(),
            "editing_submodel": m.within().is_some(),
            "hidden_count": m.hidden.len(),
            "render_running": self.render_job.as_ref().is_some_and(crate::render::RenderJob::running),
        });
        if let Value::Object(o) = Self::selection_handles(m) {
            for (k, x) in o {
                v[k] = x;
            }
        }
        v
    }

    /// The window's tabs: agents reach the model in front only.
    fn live_tabs(&self) -> Value {
        let row = self.tab_list().into_iter();
        row.map(|t| json!({"name": t.name, "file": t.path, "in_front": t.front, "unsaved_changes": t.unsaved})).collect()
    }

    /// Profiling the play worker ([`kb_sim::play_run::profile`]): switched as asked, then the
    /// latest `seconds` of samples and what they add up to.
    fn live_profile(&self, on: Option<bool>, seconds: usize) -> Value {
        use kb_sim::play_run::profile;
        if let Some(on) = on {
            profile::set(on);
        }
        let samples = profile::latest(seconds.clamp(1, profile::KEEP));
        let playing = self.model.as_ref().is_some_and(|m| m.model.playing || m.build_play);
        let computes_ahead = self.model.as_ref().is_some_and(|m| m.model.computes_ahead());
        let mut v = json!({
            "profiling": profile::is_on(),
            "playing": playing,
            "computes_ahead": computes_ahead,
            "summary": profile::summary(&samples),
            "samples": samples,
        });
        let note = if !profile::is_on() && samples.is_empty() {
            Some("profiling is off: call with on: true, then play the model (simulate, or the builder's Space)")
        } else if profile::is_on() && !playing {
            Some("nothing plays now: samples come once a second while the model plays (simulate plays it)")
        } else if profile::is_on() && !computes_ahead {
            Some(
                "the model plays on the window's own thread (a part dragged, a ball run, or the worker turned off): only the play worker is profiled",
            )
        } else if samples.is_empty() {
            Some("no sample yet: the first comes a second after the worker starts measuring")
        } else {
            None
        };
        if let Some(n) = note {
            v["note"] = n.into();
        }
        v
    }

    /// The window's model, ready to be read: loaded, with connectivity and the mechanism.
    fn live_model(&self) -> Result<&crate::view::ModelView, String> {
        let m = self.model.as_ref().ok_or("no model is open")?;
        if !m.all_ready() || m.model.conn_busy() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        Ok(m)
    }

    /// A ball run on a copy of the window's mechanism, on a worker: nothing is drawn and nothing
    /// in the window changes. The answer comes when the run is done.
    fn live_balls(&self, q: kb_sim::ball_check::BallCheck, reply: Sender<Result<Value, String>>) {
        let start = || {
            let m = self.live_model()?;
            if !m.can_run_balls() {
                return Err("the model's parts are still loading (or two models are being compared); ask again in a moment".to_string());
            }
            let lib = self.lib.as_ref().map_err(|e| format!("the parts library is not open: {e}"))?;
            let (input, _, _) = m.model.ball_input(lib, &self.cache, &self.store).ok_or("the mechanism is not built yet")?;
            Ok((input, m.model.timeline.clone(), kb_sim::ball_check::part_boxes(&m.model)))
        };
        match start() {
            Ok((input, timeline, parts)) => {
                std::thread::spawn(move || drop(reply.send(kb_sim::ball_check::run(input, Some(timeline), &parts, &q))));
            }
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// The window model's parts, by handle.
    fn live_parts(&self, q: &kb_sim::agent::PartsQuery) -> Result<Value, String> {
        kb_sim::agent::parts(&self.live_model()?.model, self.lib.as_ref().ok().map(|l| &**l), q)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The status bar's list names the tool an agent called, with what it asked.
    #[test]
    fn requests_are_listed_by_tool() {
        let edit: kb_sim::agent_edit::Change =
            serde_json::from_value(json!({"change": "set_stop", "a": "p1", "b": "p2", "on": true})).expect("a change");
        assert_eq!(Op::Edit(edit).label(), "set_stop a=p1 b=p2 on=true");
        assert_eq!(Op::Undo { redo: true }.label(), "redo");
        let parts = Op::Parts { text: Some("gear".into()), parts: Vec::new(), connectors: false, limit: 10 };
        assert_eq!(parts.label(), "live_parts \"gear\"");
        let helper = Op::Helper { kind: "chain".into(), parts: vec!["p1".into(), "p2".into()], resize: 0 };
        assert_eq!(helper.label(), "add_helper chain on p1, p2");
        let look = crate::live_look::LookChange { rendered: Some(true), floor: Some("wood".into()), ..Default::default() };
        assert_eq!(Op::Look(look).label(), "set_look floor=wood rendered=true");
        assert_eq!(Op::Look(Default::default()).label(), "set_look");

        // A request is listed as under way, then with how it ended; the list keeps the latest.
        let log = Log::default();
        let id = log_start(&log, "live_check".into());
        assert!(log.lock().unwrap()[0].done.is_none());
        log_done(&log, id, &Err("no model is open".into()));
        assert_eq!(log.lock().unwrap()[0].done, Some(Err("no model is open".to_string())));
        for k in 0..LOG_MAX + 5 {
            log_start(&log, format!("request {k}"));
        }
        let l = log.lock().unwrap();
        assert_eq!(l.len(), LOG_MAX);
        assert_eq!(l.back().unwrap().what, format!("request {}", LOG_MAX + 4));
    }
}
