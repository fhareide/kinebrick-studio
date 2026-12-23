//! `--mcp` over real pipes, as an old client (`initialize`) and a new one (`server/discover`, the
//! protocol version on each request). The tests on the real library are ignored, as elsewhere:
//! `cargo test -p kb_app --test mcp -- --ignored`.

use serde_json::{Value, json};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::time::{Duration, Instant};

struct Client {
    child: Child,
    stdin: Option<ChildStdin>,
    stdout: BufReader<ChildStdout>,
    next_id: u64,
    /// `_meta` for each request: a new client's. An old client sends none.
    meta: Option<Value>,
}

impl Client {
    fn start(meta: Option<Value>) -> Self {
        Self::start_at(meta, &std::env::temp_dir().join(format!("kb-no-window-{}.json", std::process::id())))
    }

    /// `live`: where the window's address is looked for.
    fn start_at(meta: Option<Value>, live: &Path) -> Self {
        let mut child = Command::new(env!("CARGO_BIN_EXE_kinebrick-studio"))
            .arg("--mcp")
            .env("KB_LIVE_FILE", live)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .expect("start the server");
        let stdin = child.stdin.take();
        let stdout = BufReader::new(child.stdout.take().expect("stdout"));
        Self { child, stdin, stdout, next_id: 1, meta }
    }

    fn old() -> Self {
        let mut c = Self::start(None);
        let r = c.call(
            "initialize",
            json!({"protocolVersion": "2025-11-25", "capabilities": {}, "clientInfo": {"name": "test", "version": "0"}}),
        );
        assert_eq!(r["result"]["serverInfo"]["name"], "kinebrick-studio");
        c.send(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"}));
        c
    }

    fn new() -> Self {
        Self::new_at(&std::env::temp_dir().join(format!("kb-no-window-{}.json", std::process::id())))
    }

    fn new_at(live: &Path) -> Self {
        let meta = json!({
            "io.modelcontextprotocol/protocolVersion": "2026-07-28",
            "io.modelcontextprotocol/clientInfo": {"name": "test", "version": "0"},
            "io.modelcontextprotocol/clientCapabilities": {},
        });
        let mut c = Self::start_at(Some(meta), live);
        let r = c.call("server/discover", json!({}));
        assert!(r["result"]["supportedVersions"].as_array().expect("versions").contains(&json!("2026-07-28")), "{r}");
        c
    }

    fn send(&mut self, msg: &Value) {
        let stdin = self.stdin.as_mut().expect("stdin open");
        writeln!(stdin, "{msg}").expect("write");
        stdin.flush().expect("flush");
    }

    fn call(&mut self, method: &str, mut params: Value) -> Value {
        if let Some(meta) = &self.meta {
            params["_meta"] = meta.clone();
        }
        let id = self.next_id;
        self.next_id += 1;
        self.send(&json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params}));
        let mut line = String::new();
        self.stdout.read_line(&mut line).expect("read");
        let reply: Value = serde_json::from_str(&line).unwrap_or_else(|e| panic!("not one JSON message ({e}): {line}"));
        assert_eq!(reply["id"], id, "{reply}");
        reply
    }

    fn tool(&mut self, name: &str, arguments: Value) -> Value {
        self.call("tools/call", json!({"name": name, "arguments": arguments}))["result"].clone()
    }

    /// Closes stdin and waits: the server must leave by itself.
    fn close(mut self) {
        self.stdin = None;
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(5) {
            if let Some(s) = self.child.try_wait().expect("wait") {
                assert!(s.success(), "{s}");
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        let _ = self.child.kill();
        panic!("still running 5 s after stdin closed");
    }
}

fn example(name: &str) -> String {
    example_in("dev", name)
}

fn example_in(folder: &str, name: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/examples").join(folder).join(name);
    p.canonicalize().expect("example model").to_string_lossy().trim_start_matches(r"\\?\").to_string()
}

fn list_and_refuse(mut c: Client) {
    let r = c.call("tools/list", json!({}));
    let tools = r["result"]["tools"].as_array().expect("tools");
    let names: Vec<&str> = tools.iter().filter_map(|t| t["name"].as_str()).collect();
    let reads = [
        "guide",
        "check_model",
        "render_still",
        "search_parts",
        "diff_models",
        "live_status",
        "live_windows",
        "use_window",
        "live_check",
        "live_parts",
        "live_render",
        "live_profile",
        "part_connectors",
        "drop_balls",
        "explain_part",
        "explain_link",
    ];
    let changes = [
        "apply_fix",
        "set_joint",
        "set_mesh",
        "set_ratio",
        "set_limit",
        "slide_along",
        "set_frame",
        "set_collide",
        "set_simulation",
        "set_mode",
        "set_weight",
        "set_rest",
        "set_ball_run",
        "set_level",
        "set_camera",
        "hide_parts",
        "render_final",
        "seat_part",
        "close_loop",
        "set_motor",
        "turn_to_mesh",
        "add_part",
        "move_parts",
        "turn_parts",
        "remove_parts",
        "set_colour",
        "add_helper",
        "remove_helper",
        "set_stop",
        "find_cams",
        "set_look",
        "duplicate_parts",
        "replace_parts",
        "make_submodel",
        "release_submodel",
        "select",
        "set_controller",
        "hub_program",
        "simulate",
        "undo",
        "redo",
    ];
    // Files, written or opened after the builder agreed: no undo step.
    let files = ["open_model", "save_model"];
    assert_eq!(names.len(), reads.len() + changes.len() + files.len(), "{names:?}");
    for t in tools {
        let name = t["name"].as_str().expect("name");
        let read = reads.contains(&name);
        let file = files.contains(&name);
        assert!(read || file || changes.contains(&name), "{name} is listed here");
        assert_eq!(t["annotations"]["readOnlyHint"], read, "{t}");
        // Every change is one undo step.
        assert_eq!(t["annotations"]["destructiveHint"] == true, file, "{t}");
    }
    // The guides: a tool, resources and a prompt.
    let r = c.tool("guide", json!({"topic": "workflow"}));
    assert!(r["content"][0]["text"].as_str().expect("text").contains("handle"), "{r}");
    let r = c.call("resources/list", json!({}));
    let uris: Vec<&str> = r["result"]["resources"].as_array().expect("resources").iter().filter_map(|x| x["uri"].as_str()).collect();
    assert!(uris.contains(&"kinebrick://guide/mechanisms"), "{r}");
    let r = c.call("resources/read", json!({"uri": "kinebrick://guide/mechanisms"}));
    assert!(r["result"]["contents"][0]["text"].as_str().expect("text").contains("Wrap a chain"), "{r}");
    let r = c.call("prompts/get", json!({"name": "set_up_mechanism", "arguments": {"goal": "the crank turns the wheel"}}));
    let text = r["result"]["messages"][0]["content"]["text"].as_str().expect("prompt");
    assert!(text.contains("live_check") && text.contains("the crank turns the wheel"), "{r}");
    let r = c.call("prompts/get", json!({"name": "make_it_work", "arguments": {"symptom": "the wheel stands still"}}));
    let text = r["result"]["messages"][0]["content"]["text"].as_str().expect("prompt");
    assert!(text.contains("explain_part") && text.contains("the wheel stands still"), "{r}");
    // Refused before anything runs, as a result the agent can read.
    let r = c.tool("check_model", json!({"path": "relative.ldr"}));
    assert_eq!(r["isError"], true, "{r}");
    assert!(r["content"][0]["text"].as_str().expect("text").contains("absolute"), "{r}");
    // With no window, a live tool says what to do.
    let r = c.tool("live_status", json!({}));
    assert_eq!(r["isError"], true, "{r}");
    assert!(r["content"][0]["text"].as_str().expect("text").contains("agents allowed"), "{r}");
    c.close();
}

#[test]
fn an_old_client_lists_tools_and_is_refused_a_bad_path() {
    list_and_refuse(Client::old());
}

#[test]
fn a_new_client_lists_tools_and_is_refused_a_bad_path() {
    list_and_refuse(Client::new());
}

#[test]
#[ignore = "needs the LDraw library"]
fn the_tools_work_on_an_example() {
    let model = example("Helper playground.ldr");
    let mut c = Client::new();

    let r = c.tool("check_model", json!({"path": model, "seconds": 1}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"]["parts"].as_u64().expect("parts") > 0, "{r}");

    let r = c.tool("render_still", json!({"path": model, "width": 320, "height": 200, "yaw_degrees": 30}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["content"][0]["type"], "image", "{r}");
    assert!(r["content"][0]["data"].as_str().expect("data").starts_with("iVBOR"), "a PNG: {r}");

    let r = c.tool("search_parts", json!({"text": "axle 8", "limit": 5}));
    assert_ne!(r["isError"], true, "{r}");
    let parts = r["structuredContent"]["parts"].as_array().expect("parts");
    assert!(!parts.is_empty() && parts.len() <= 5, "{r}");

    let r = c.tool("diff_models", json!({"before": model, "after": model}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["content"][0]["text"].as_str().expect("text").contains("A:"), "{r}");
    c.close();
}

/// A window, killed when the test ends.
struct Window(Child);

impl Drop for Window {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// A window on `model` with agents allowed, and a client once its model is checked. `--ui-actions`
/// keeps the run from touching the user's recent files and layouts.
fn window_on(model: &str, dir: &Path) -> (Window, Client) {
    let file = dir.join("live.json");
    let window = Window(
        Command::new(env!("CARGO_BIN_EXE_kinebrick-studio"))
            .args([model, "--allow-agents", "--ui-actions", "none"])
            .env("KB_LIVE_FILE", &file)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("start the window"),
    );
    let mut c = Client::new_at(&file);
    let t = Instant::now();
    loop {
        let r = c.tool("live_check", json!({}));
        if r["isError"] != true {
            break;
        }
        assert!(t.elapsed() < Duration::from_secs(180), "never ready: {r}");
        std::thread::sleep(Duration::from_millis(250));
    }
    (window, c)
}

/// Two windows: each has its own id, the live tools ask which one until `use_window` picks it,
/// and then reach that one; when it closes, the other is the only one again.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn agents_pick_one_of_two_windows() {
    let dir = tempfile::tempdir().expect("folder");
    let (first_model, second_model) = (example_in("wip", "Spur gears.ldr"), example("Helper playground.ldr"));
    let (first, mut c) = window_on(&first_model, dir.path());
    assert_eq!(c.tool("live_status", json!({}))["structuredContent"]["window"], "w1");
    let (second, mut c2) = window_on_beside(&second_model, dir.path());

    // The first client stays with the window it reached; a new one must pick.
    assert_eq!(c.tool("live_status", json!({}))["structuredContent"]["window"], "w1");
    let r = c2.tool("live_status", json!({}));
    assert_eq!(r["isError"], true, "{r}");
    assert!(r["content"][0]["text"].as_str().expect("text").contains("use_window"), "{r}");
    let r = c2.tool("live_windows", json!({}))["structuredContent"].clone();
    let list = r["windows"].as_array().expect("windows");
    assert_eq!(list.len(), 2, "{r}");
    assert_eq!((list[0]["window"].as_str(), list[1]["window"].as_str()), (Some("w1"), Some("w2")), "{r}");
    assert!(list[1]["model"].as_str().expect("model").ends_with("Helper playground.ldr"), "{r}");
    let r = c2.tool("use_window", json!({"window": "w2"}));
    assert_eq!(r["structuredContent"]["window"], "w2", "{r}");
    assert_eq!(c2.tool("live_status", json!({}))["structuredContent"]["window"], "w2");
    assert_eq!(c2.tool("live_windows", json!({}))["structuredContent"]["windows"][1]["current"], true);
    assert_eq!(c2.tool("use_window", json!({"window": "w9"}))["isError"], true);

    // w2 closes: the client that picked it is told; the one window left is reached again.
    drop(second);
    std::thread::sleep(Duration::from_millis(500));
    let r = c2.tool("live_status", json!({}));
    assert_eq!(r["isError"], true, "{r}");
    assert_eq!(c2.tool("use_window", json!({"window": "w1"}))["structuredContent"]["window"], "w1");
    let mut c3 = Client::new_at(&dir.path().join("live.json"));
    assert_eq!(c3.tool("live_status", json!({}))["structuredContent"]["window"], "w1");
    drop(first);
    for c in [c, c2, c3] {
        c.close();
    }
}

/// A long run plays faster than real time, and follows what moves as closely as one at real
/// speed: a rocker's swing is the same, and the pictures come at their times.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn a_long_run_is_faster_than_real_time() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("", "Crank and rocker.ldr"), dir.path());
    let swings = |r: &Value| -> Vec<(String, Value)> {
        let moved = r["structuredContent"]["moved"].as_array().expect("moved");
        moved.iter().filter(|m| m["swing_degrees"].is_array()).map(|m| (m["parts"].to_string(), m["swing_degrees"].clone())).collect()
    };
    let real = c.tool("simulate", json!({"seconds": 8}));
    assert_ne!(real["isError"], true, "{real}");
    let t = Instant::now();
    let long = c.tool("simulate", json!({"seconds": 90, "pictures": 2}));
    let took = t.elapsed().as_secs_f64();
    assert_ne!(long["isError"], true, "{long}");
    let ran = long["structuredContent"]["ran_seconds"].as_f64().expect("ran");
    assert!((90.0..90.1).contains(&ran), "{ran}");
    assert!(took < 45.0, "{took:.1} s for 90 s");
    println!("90 s of the model in {took:.1} s");
    let (a, b) = (swings(&real), swings(&long));
    assert!(!a.is_empty(), "{real}");
    for (parts, swing) in &a {
        let (_, other) = b.iter().find(|x| &x.0 == parts).expect("the same parts swing");
        for i in 0..2 {
            assert!((swing[i].as_f64().expect("n") - other[i].as_f64().expect("n")).abs() < 1.5, "{parts}: {swing} {other}");
        }
    }
    let texts = long["content"].to_string();
    assert!(texts.contains("45"), "the first picture is at 45 s");
    assert_eq!(c.tool("simulate", json!({"seconds": 301}))["isError"], true, "over the most");
    c.close();
}

/// A second window beside [`window_on`]'s, with a client that must pick one.
fn window_on_beside(model: &str, dir: &Path) -> (Window, Client) {
    let file = dir.join("live.json");
    let window = Window(
        Command::new(env!("CARGO_BIN_EXE_kinebrick-studio"))
            .args([model, "--allow-agents", "--ui-actions", "none"])
            .env("KB_LIVE_FILE", &file)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("start the window"),
    );
    let mut c = Client::new_at(&file);
    let t = Instant::now();
    loop {
        let r = c.tool("live_windows", json!({}))["structuredContent"].clone();
        if r["windows"].as_array().is_some_and(|w| w.len() == 2 && w[1]["model"].is_string()) {
            break;
        }
        assert!(t.elapsed() < Duration::from_secs(180), "never ready: {r}");
        std::thread::sleep(Duration::from_millis(250));
    }
    (window, c)
}

/// The part tools on the spur gear example: a gear fits on an axle where it cuts into nothing,
/// a second one says what it cuts into, and moving, turning, colouring and removing each undo.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_part_tools_change_the_window_model() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Spur gears.ldr"), dir.path());
    let r = c.tool("live_parts", json!({"text": "axle"}));
    let axle = r["structuredContent"]["parts"][0]["part"].as_str().expect("an axle").to_string();

    let r = c.tool("part_connectors", json!({"part": "3647.dat"}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(!r["structuredContent"]["connectors"].as_array().expect("connectors").is_empty(), "{r}");
    let r = c.tool("part_connectors", json!({"part": "no-such-part.dat"}));
    assert_eq!(r["isError"], true, "{r}");

    let r = c.tool("add_part", json!({"part": "3647.dat", "colour": "Red", "on": {"part": axle, "connector": 0}}));
    assert_ne!(r["isError"], true, "{r}");
    let a = &r["structuredContent"];
    let gear = a["added"][0].as_str().expect("added").to_string();
    assert!(a["choices"][0].get("cuts_into").is_none(), "the first choice is clear: {a}");
    assert!(a.get("warning").is_none() && a.get("note").is_none(), "{a}");
    let at = a["choices"][0]["at"].clone();

    // The same place again cuts into the first gear: it goes after the clear ones.
    let r = c.tool("add_part", json!({"part": "3647.dat", "colour": 1, "on": {"part": axle, "connector": 0}}));
    let a = &r["structuredContent"];
    let cut = a["choices"].as_array().expect("choices").iter().find(|x| x["at"] == at).expect("the first gear's place").clone();
    assert!(cut["cuts_into"].as_array().expect("cuts").iter().any(|h| h == gear.as_str()), "{a}");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);

    let r = c.tool("add_part", json!({"part": "3647.dat", "colour": "Red", "on": {"part": axle, "connector": 99}}));
    assert_eq!(r["isError"], true, "{r}");
    let r = c.tool("add_part", json!({"part": "3647.dat", "colour": "Nothing", "at": [0, 0, 0]}));
    assert_eq!(r["isError"], true, "{r}");

    let place = |c: &mut Client| c.tool("live_parts", json!({"parts": [gear]}))["structuredContent"]["parts"][0].clone();
    let before = place(&mut c);
    let r = c.tool("move_parts", json!({"parts": [gear], "by": [0, -20, 0]}));
    assert_ne!(r["isError"], true, "{r}");
    let y = |p: &Value| p["at"][1].as_f64().expect("y");
    assert!((y(&place(&mut c)) - y(&before) + 20.0).abs() < 1e-6);
    let r = c.tool("turn_parts", json!({"parts": [gear], "dir": [1, 0, 0], "degrees": 90}));
    assert_ne!(r["isError"], true, "{r}");
    let r = c.tool("set_colour", json!({"parts": [gear], "colour": "Yellow"}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(place(&mut c)["colour"], 14);
    for _ in 0..3 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    assert_eq!(place(&mut c), before, "back where it was");

    let r = c.tool("remove_parts", json!({"parts": [gear]}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(c.tool("live_parts", json!({"parts": [gear]}))["isError"], true, "gone");
    let r = c.tool("undo", json!({}));
    assert_eq!(r["structuredContent"]["added"][0], gear.as_str(), "{r}");
    c.close();
}

/// Power on the battery box example: its controller is listed with the motor wired to it, its
/// switch turns the motor in a run, and its cable comes out and goes back in as `add_helper`.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn controllers_and_cables_in_the_window_model() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("", "Battery box and motor.ldr"), dir.path());
    let r = c.tool("set_controller", json!({}));
    assert_ne!(r["isError"], true, "{r}");
    let list = r["structuredContent"]["controllers"].clone();
    assert_eq!(list[0]["part"], "p2", "{list}");
    assert_eq!(list[0]["setting"], 0, "{list}");
    assert_eq!(list[0]["motors"], json!(["p1"]), "{list}");
    assert_eq!(c.tool("set_controller", json!({"part": "p2", "setting": 9}))["isError"], true, "past its travel");

    let rpm = |c: &mut Client| {
        let r = c.tool("simulate", json!({"seconds": 1}));
        assert_ne!(r["isError"], true, "{r}");
        r["structuredContent"]["motors"][0]["rpm_now"].as_f64().unwrap_or(0.0)
    };
    assert!(rpm(&mut c).abs() < 1.0, "off: the motor stands");
    // Named by its motor, as the builder might.
    let r = c.tool("set_controller", json!({"part": "p1", "setting": 1}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["controllers"][0]["setting"], 1, "{r}");
    assert!(rpm(&mut c).abs() > 10.0, "on: the motor turns");
    assert_ne!(c.tool("set_controller", json!({"part": "p2", "setting": 0}))["isError"], true);

    // The cable out, and a new one between the box and the motor.
    assert_ne!(c.tool("remove_helper", json!({"helper": "c1"}))["isError"], true);
    let r = c.tool("set_controller", json!({}));
    assert_eq!(r["structuredContent"]["controllers"][0]["motors"], json!([]), "no wire, no motor: {r}");
    let r = c.tool("add_helper", json!({"kind": "cable", "parts": ["p2", "p1"]}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"]["undo_label"].as_str().expect("label").starts_with("Agent: add cable"), "{r}");
    let r = c.tool("set_controller", json!({}));
    assert_eq!(r["structuredContent"]["controllers"][0]["motors"], json!(["p1"]), "wired again: {r}");
    for _ in 0..2 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    c.close();
}

/// The simulation switches on a model with a motor and no wheels: the floor is refused, real
/// motors go on and off; then a ball run and a level are written into it, read back by
/// live_check, and taken out again.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn switches_ball_runs_and_levels() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("", "Two cranks from one motor.ldr"), dir.path());
    let check = |c: &mut Client| c.tool("live_check", json!({}))["structuredContent"].clone();
    let r = c.tool("set_simulation", json!({"floor": true}));
    assert_eq!(r["isError"], true, "no wheels: {r}");
    assert_eq!(c.tool("set_simulation", json!({}))["isError"], true, "no switch named");

    let r = c.tool("set_simulation", json!({"real_motors": true}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"]["real_motors"]["did"].is_string(), "{r}");
    assert!(r["structuredContent"].get("undo_label").is_none(), "not an undo step: {r}");
    assert_eq!(check(&mut c)["simulation"]["real_motors"], true);
    let r = c.tool("simulate", json!({"seconds": 0.5}));
    assert_ne!(r["isError"], true, "{r}");
    // With a switch of the model's too: one undo step, and real motors off.
    let r = c.tool("set_simulation", json!({"interference_check": true, "real_motors": false}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"]["undo_label"].is_string(), "{r}");
    let s = check(&mut c)["simulation"].clone();
    assert_eq!((s["real_motors"].clone(), s["interference_check"].clone()), (json!(false), json!(true)), "{s}");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);

    let r = c.tool(
        "set_ball_run",
        json!({"inputs": [{"at": [0, -200, 0], "rate": 2, "count": 5}], "exits": [{"at": [100, 0, 0], "size": [60, 40, 60]}]}),
    );
    assert_ne!(r["isError"], true, "{r}");
    let b = check(&mut c)["ball_run"].clone();
    assert_eq!(b["inputs"][0]["at"], json!([0.0, -200.0, 0.0]), "{b}");
    assert_eq!(b["inputs"][0]["count"], 5, "{b}");
    assert_eq!(b["exits"][0]["size"], json!([60.0, 40.0, 60.0]), "{b}");
    let r = c.tool("set_ball_run", json!({"exits": [{"at": [0, 0, 0], "size": [0, 1, 1]}]}));
    assert_eq!(r["isError"], true, "a flat exit: {r}");

    let parts = check(&mut c)["parts"].as_u64().expect("parts");
    let r = c.tool(
        "set_level",
        json!({"name": "Two cranks", "hint": "Get a ball across", "balls": 2, "time": 20, "parts": ["3001.dat:6", "3647.dat"], "budget": 10, "lock": true}),
    );
    assert_ne!(r["isError"], true, "{r}");
    let l = check(&mut c)["level"].clone();
    assert_eq!(l["name"], "Two cranks", "{l}");
    assert_eq!(l["balls"], 2, "{l}");
    assert_eq!(l["budget"], 10, "{l}");
    assert_eq!(l["counts"], json!([["3001.dat", 6]]), "{l}");
    assert_eq!(l["locked_parts"].as_u64(), Some(parts), "every part is scenery: {l}");
    assert_eq!(c.tool("set_level", json!({"parts": ["no-such-part.dat"]}))["isError"], true);
    assert_eq!(c.tool("set_level", json!({"name": "a \"quote\""}))["isError"], true);
    // Unlocked, the rules stay as given again.
    assert_ne!(c.tool("set_level", json!({"name": "Two cranks", "lock": false}))["isError"], true);
    assert_eq!(check(&mut c)["level"]["locked_parts"], 0);
    assert_ne!(c.tool("set_level", json!({"remove": true}))["isError"], true);
    assert!(check(&mut c).get("level").is_none());
    assert_ne!(c.tool("set_ball_run", json!({}))["isError"], true);
    assert!(check(&mut c).get("ball_run").is_none());
    for _ in 0..5 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    assert!(check(&mut c).get("level").is_none(), "all undone");
    c.close();
}

/// Weight on the pendulum (its bob always has it) and rest on the plate on rollers.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn weight_and_rest() {
    let dir = tempfile::tempdir().expect("folder");
    let (window, mut c) = window_on(&example_in("", "Pendulum.ldr"), dir.path());
    let check = |c: &mut Client| c.tool("live_check", json!({}))["structuredContent"].clone();
    assert_eq!(check(&mut c)["weight"]["always"], json!(["p2"]));
    assert_eq!(c.tool("set_weight", json!({"parts": ["p2"], "weight": "always"}))["isError"], true, "already");
    assert_eq!(c.tool("set_weight", json!({"parts": ["p2"], "weight": "heavy"}))["isError"], true);
    assert_eq!(c.tool("set_weight", json!({"parts": ["p1"], "weight": "never"}))["isError"], true, "the frame");
    let r = c.tool("set_weight", json!({"parts": ["p2"], "weight": "never"}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(check(&mut c)["weight"]["never"], json!(["p2"]));
    assert_ne!(c.tool("set_weight", json!({"parts": ["p2"], "weight": "auto"}))["isError"], true);
    assert!(check(&mut c).get("weight").is_none());
    assert_eq!(c.tool("set_rest", json!({"part": "p2", "on": true}))["isError"], true, "hung on the frame");
    for _ in 0..2 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    assert_eq!(check(&mut c)["weight"]["always"], json!(["p2"]));
    c.close();
    drop(window);

    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Plate on rollers.ldr"), dir.path());
    let check = |c: &mut Client| c.tool("live_check", json!({}))["structuredContent"].clone();
    assert_eq!(check(&mut c)["resting"], json!(["r1"]));
    assert_eq!(c.tool("set_rest", json!({"part": "r1", "on": true}))["isError"], true, "already");
    let r = c.tool("set_rest", json!({"part": "r1", "on": false}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(check(&mut c).get("resting").is_none());
    assert_ne!(c.tool("set_rest", json!({"part": "r1", "on": true}))["isError"], true);
    assert!(check(&mut c)["resting"].as_array().is_some_and(|a| a.len() == 1));
    assert_eq!(c.tool("set_rest", json!({"part": "p1", "on": true}))["isError"], true, "the frame");
    c.close();
}

/// The builder's view on a copy of the spur gear example: the camera turns to a side framed on
/// a part, parts hide and show as undo steps, and a small Fast render is written beside it.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_view_hiding_and_a_render() {
    let dir = tempfile::tempdir().expect("folder");
    let model = dir.path().join("Spur gears.ldr");
    std::fs::copy(example_in("wip", "Spur gears.ldr"), &model).expect("copy");
    let (_window, mut c) = window_on(&model.to_string_lossy(), dir.path());
    let r = c.tool("live_parts", json!({"text": "axle"}));
    let axle = r["structuredContent"]["parts"][0]["part"].as_str().expect("an axle").to_string();

    let r = c.tool("set_camera", json!({}));
    assert!(r["structuredContent"]["camera"]["distance"].is_number(), "{r}");
    let r = c.tool("set_camera", json!({"view": "top", "focus": [axle]}));
    assert_ne!(r["isError"], true, "{r}");
    let pitch = r["structuredContent"]["camera"]["pitch_degrees"].as_f64().expect("pitch");
    assert!((pitch - 85.9).abs() < 0.5, "{r}");
    assert_eq!(c.tool("set_camera", json!({"view": "sideways"}))["isError"], true);

    let status = |c: &mut Client| c.tool("live_status", json!({}))["structuredContent"].clone();
    let r = c.tool("hide_parts", json!({"parts": [axle]}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["hidden"], json!([axle]), "{r}");
    assert_eq!(status(&mut c)["hidden_count"], 1);
    assert_eq!(c.tool("hide_parts", json!({"parts": [axle]}))["isError"], true, "hidden already");
    let r = c.tool("hide_parts", json!({"parts": [axle], "how": "only"}));
    assert_ne!(r["isError"], true, "{r}");
    let parts = status(&mut c)["parts"].as_u64().expect("parts");
    assert_eq!(status(&mut c)["hidden_count"].as_u64(), Some(parts - 1));
    assert_ne!(c.tool("undo", json!({}))["isError"], true, "a hide undoes");
    assert_eq!(status(&mut c)["hidden_count"], 1);
    assert_ne!(c.tool("hide_parts", json!({"how": "show_all"}))["isError"], true);
    assert_eq!(status(&mut c)["hidden_count"], 0);

    assert_eq!(c.tool("render_final", json!({}))["isError"], true, "no render yet");
    assert_eq!(c.tool("render_final", json!({"file": "../out.png"}))["isError"], true, "beside the model only");
    assert_eq!(c.tool("render_final", json!({"file": "out.mp4", "output": "still"}))["isError"], true, "a still is a .png");
    let r = c.tool(
        "render_final",
        json!({"file": "out.png", "engine": "fast", "output": "still", "view": "three-quarter", "width": 320, "height": 200, "quality": 1}),
    );
    assert_ne!(r["isError"], true, "{r}");
    let t = Instant::now();
    loop {
        let s = c.tool("render_final", json!({}))["structuredContent"].clone();
        assert!(s.get("error").is_none(), "{s}");
        if s["done"] == true {
            break;
        }
        assert!(t.elapsed() < Duration::from_secs(120), "never finished: {s}");
        std::thread::sleep(Duration::from_millis(250));
    }
    assert!(dir.path().join("out.png").metadata().expect("written").len() > 1000);
    let r = c.tool("render_final", json!({"file": "out.png", "width": 320, "height": 200}));
    assert_eq!(r["isError"], true, "there already: {r}");
    c.close();
}

/// Saving in place and as a new file, never over another file or over unsaved changes unless
/// asked, and opening another model.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_model_is_saved_and_another_opened() {
    let dir = tempfile::tempdir().expect("folder");
    let model = dir.path().join("Spur gears.ldr");
    std::fs::copy(example_in("wip", "Spur gears.ldr"), &model).expect("copy");
    let (_window, mut c) = window_on(&model.to_string_lossy(), dir.path());
    let r = c.tool("save_model", json!({}));
    assert_eq!(r["structuredContent"]["saved"], false, "nothing to save: {r}");

    let r = c.tool("live_parts", json!({"text": "axle"}));
    let axle = r["structuredContent"]["parts"][0]["part"].as_str().expect("an axle").to_string();
    assert_ne!(c.tool("set_colour", json!({"parts": [axle], "colour": "Yellow"}))["isError"], true);
    let other = dir.path().join("other.ldr");
    std::fs::write(&other, "0 another\n").expect("write");
    let r = c.tool("open_model", json!({"file": "other.ldr"}));
    assert_eq!(r["isError"], true, "unsaved changes: {r}");
    assert!(r["content"][0]["text"].as_str().expect("text").contains("unsaved"), "{r}");
    let r = c.tool("save_model", json!({"file": "other.ldr"}));
    assert_eq!(r["isError"], true, "there already: {r}");
    assert_eq!(c.tool("save_model", json!({"file": "copy.txt"}))["isError"], true, "not a model file");

    let before = std::fs::read_to_string(&model).expect("read");
    let r = c.tool("save_model", json!({}));
    assert_eq!(r["structuredContent"]["saved"], true, "{r}");
    assert_eq!(r["structuredContent"]["files_with_unsaved_changes"], 0, "{r}");
    assert_ne!(std::fs::read_to_string(&model).expect("read"), before, "written in place");

    assert_ne!(c.tool("set_colour", json!({"parts": [axle], "colour": "Red"}))["isError"], true);
    let r = c.tool("save_model", json!({"file": "Spur gears 2.ldr"}));
    assert_eq!(r["structuredContent"]["saved"], true, "{r}");
    let copy = dir.path().join("Spur gears 2.ldr");
    assert!(copy.is_file(), "saved as");
    assert_eq!(c.tool("live_status", json!({}))["structuredContent"]["model"], json!(copy), "the window works on the copy");

    let r = c.tool("open_model", json!({"file": model.to_string_lossy()}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["opened"], json!(model), "{r}");
    let s = c.tool("live_status", json!({}))["structuredContent"].clone();
    assert_eq!(s["ready"], true, "{s}");
    assert_eq!(c.tool("open_model", json!({"file": "missing.ldr"}))["isError"], true);
    c.close();
}

/// A crank-rocker built from one beam: each pose says where the part reaches, a gear slides
/// along its axle, the rocker and rod turn to meet, the closing pin's first choice joins both,
/// and a run gives the crank's turn against the frame, the rocker's swing and the rod's travel.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn a_linkage_loop_is_built_and_swings() {
    let dir = tempfile::tempdir().expect("folder");
    let model = dir.path().join("Linkage.ldr");
    std::fs::write(&model, "0 Linkage\n0 Name: Linkage.ldr\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 32278.dat\n").expect("model");
    let (_window, mut c) = window_on(model.to_str().expect("path"), dir.path());
    let frame = c.tool("live_parts", json!({}))["structuredContent"]["parts"][0].clone();
    assert!(frame["box"]["min"].is_array(), "{frame}");
    let frame = frame["part"].as_str().expect("frame").to_string();
    let add = |c: &mut Client, args: Value| -> (String, Value) {
        let r = c.tool("add_part", args);
        assert_ne!(r["isError"], true, "{r}");
        let s = r["structuredContent"].clone();
        (s["added"][0].as_str().expect("added").to_string(), s)
    };

    // An axle through the middle hole: each choice says where it reaches along the hole.
    let (axle, a) = add(&mut c, json!({"part": "4519.dat", "colour": 0, "on": {"part": frame, "connector": 7}}));
    assert_eq!(a["target"]["length"], 20.0, "{a}");
    assert!(a["choices"].as_array().expect("choices").iter().all(|ch| ch["reach"].is_array() && ch["box"]["max"].is_array()), "{a}");
    // A gear slid 40 down the axle, below the frame.
    let (_, g) = add(&mut c, json!({"part": "3648a.dat", "colour": 71, "on": {"part": axle, "connector": 0, "slide": -40}}));
    assert_eq!(g["slid_ldu"], -40.0, "{g}");
    assert!(g["placed"]["box"]["min"][1].as_f64().expect("y") > 9.0, "the gear is under the frame: {g}");

    // The crank, turned to point along X, its pin, the rocker's pin on the frame.
    let (crank, _) = add(&mut c, json!({"part": "60483.dat", "colour": 4, "on": {"part": axle, "connector": 0}}));
    assert_ne!(c.tool("turn_parts", json!({"parts": [crank], "dir": [0, 1, 0], "degrees": 90, "at": [0, 0, 0]}))["isError"], true);
    let (crank_pin, _) = add(&mut c, json!({"part": "3673.dat", "colour": 71, "on": {"part": crank, "connector": 1, "choice": 1}}));
    let (pivot, _) = add(&mut c, json!({"part": "3673.dat", "colour": 71, "on": {"part": frame, "connector": 13, "choice": 1}}));
    let (rocker, _) = add(&mut c, json!({"part": "32316.dat", "colour": 14, "on": {"part": pivot, "connector": 0, "new_connector": 0}}));
    let (rod, _) = add(&mut c, json!({"part": "32524.dat", "colour": 1, "on": {"part": crank_pin, "connector": 0, "new_connector": 5}}));

    // Too short a reach can't close (20 + 80 round pivots 122 apart): it says by how much.
    let r = c.tool("close_loop", json!({"a": {"part": rocker, "pivot": 0, "reach": 1}, "b": {"part": rod, "pivot": 5, "reach": 1}}));
    assert_eq!(r["isError"], true, "{r}");
    assert!(r["content"][0]["text"].as_str().expect("text").contains("short"), "{r}");
    let r = c.tool("close_loop", json!({"a": {"part": rocker, "pivot": 0, "reach": 4}, "b": {"part": rod, "pivot": 5, "reach": 6}}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["ways"], 2, "{r}");
    // The closing pin: the first choice goes through both.
    let (_, p) = add(&mut c, json!({"part": "3673.dat", "colour": 71, "on": {"part": rocker, "connector": 4}}));
    let joins = p["choices"][0]["joins"].as_array().expect("joins");
    assert!(joins.iter().any(|j| j == rod.as_str()) && joins.iter().any(|j| j == rocker.as_str()), "{p}");
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    assert_eq!(check["groups"][0]["linkage_loops"], 1, "{check}");

    // Driven by the 24 tooth gear's axle: the crank turns on the frame, the rocker swings.
    assert_ne!(c.tool("set_motor", json!({"part": axle, "speed": 30}))["isError"], true);
    let r = c.tool("simulate", json!({"seconds": 4, "explain": [rocker]}));
    assert_ne!(r["isError"], true, "{r}");
    let s = &r["structuredContent"];
    let moved = s["moved"].as_array().expect("moved");
    let of = |h: &str| moved.iter().find(|m| m["parts"]["parts"].as_array().is_some_and(|p| p.iter().any(|x| x == h))).cloned();
    let crank_moved = of(&crank).expect("the crank moved");
    assert_eq!(crank_moved["axis"]["at"], json!([0.0, 0.0, 0.0]), "against the frame: {crank_moved}");
    assert!(crank_moved.get("mounted_on").is_none(), "{crank_moved}");
    let rocker_moved = of(&rocker).expect("the rocker is listed though it ends near where it began");
    let swing = rocker_moved["swing_degrees"].as_array().expect("swing");
    assert!(swing[1].as_f64().expect("hi") - swing[0].as_f64().expect("lo") > 10.0, "{rocker_moved}");
    assert!(of(&rod).expect("the rod moved")["centre_travel"]["max"].is_array());
    let pushed = s["why"][0]["pushed_by"].as_array().expect("pushed");
    assert!(pushed.iter().any(|p| p.as_str().is_some_and(|t| t.contains("from"))), "{s}");
    c.close();
}

/// A beam on a hand-made slide joint, driven along it by a track: straight after the edits the
/// check shows its group driven, and the run reports how far it slid, not a turn.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn a_part_on_a_slide_joint_is_driven_and_slides() {
    let dir = tempfile::tempdir().expect("folder");
    let model = dir.path().join("Slide.ldr");
    std::fs::write(
        &model,
        "0 Slide
0 Name: Slide.ldr
1 0 0 0 0 1 0 0 0 1 0 0 0 1 32278.dat
1 4 0 -60 0 1 0 0 0 1 0 0 0 1 32524.dat
",
    )
    .expect("model");
    let (_window, mut c) = window_on(model.to_str().expect("path"), dir.path());
    let handle = |c: &mut Client, file: &str| {
        let parts = c.tool("live_parts", json!({}))["structuredContent"]["parts"].clone();
        parts.as_array().expect("parts").iter().find(|p| p["file"] == file).and_then(|p| p["part"].as_str()).expect(file).to_string()
    };
    let (frame, beam) = (handle(&mut c, "32278.dat"), handle(&mut c, "32524.dat"));
    let r = c.tool("set_joint", json!({"a": frame, "b": beam, "kind": "slide", "axis": {"at": [0, -60, 0], "dir": [0, 1, 0]}}));
    assert_ne!(r["isError"], true, "{r}");
    // The joint gave the beam an ID line: its handle is new.
    let beam = handle(&mut c, "32524.dat");
    let r = c.tool("set_motor", json!({"part": beam, "speed": 10}));
    assert_ne!(r["isError"], true, "{r}");
    // An edit after the track rebuilds the mechanism (the joint along a line a little off).
    let r = c.tool("set_joint", json!({"a": frame, "b": beam, "kind": "slide", "axis": {"at": [10, -60, 0], "dir": [0, 1, 0]}}));
    assert_ne!(r["isError"], true, "{r}");

    // Straight after the edit, before any play: the track drives the beam's group.
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    let groups = check["groups"].as_array().expect("groups");
    let group = groups
        .iter()
        .find(|g| g["moving"]["parts"].as_array().is_some_and(|p| p.iter().any(|x| x == beam.as_str())))
        .unwrap_or_else(|| panic!("the beam's group: {check}"));
    assert_eq!(group["driven"], true, "{group}");
    assert_eq!(group["state"], "moving", "{group}");
    assert_eq!(check["timeline"]["tracks"][0]["drives"], "part, LDU/s", "{check}");

    // A second of the track at 10 LDU/s: it slid 10 along Y, and did not turn.
    let r = c.tool("simulate", json!({"seconds": 1}));
    assert_ne!(r["isError"], true, "{r}");
    let moved = r["structuredContent"]["moved"].as_array().expect("moved").clone();
    let slid = moved
        .iter()
        .find(|m| m["parts"]["parts"].as_array().is_some_and(|p| p.iter().any(|x| x == beam.as_str())))
        .unwrap_or_else(|| panic!("the beam moved: {r}"));
    assert!((slid["slid_ldu"].as_f64().expect("slid").abs() - 10.0).abs() < 0.5, "{slid}");
    assert!(slid.get("turned_degrees").is_none() && slid.get("rpm_now").is_none(), "a slide does not turn: {slid}");
    c.close();
}

/// Why on the spur gear example: a frame part and a moving one explained, the link between a
/// gear and its axle, a run that explains the gear as it ends, and a gear pulled off its axle,
/// unjoined, then seated back where it fits.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn parts_are_explained_and_seated() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Spur gears.ldr"), dir.path());
    let r = c.tool("live_parts", json!({"limit": 40}));
    let handles: Vec<String> =
        r["structuredContent"]["parts"].as_array().expect("parts").iter().filter_map(|p| p["part"].as_str().map(str::to_string)).collect();
    let mut frame = None;
    let mut moving = None;
    for h in &handles {
        let r = c.tool("explain_part", json!({"part": h}));
        let e = &r["structuredContent"];
        assert!(e["verdict"].is_string(), "{r}");
        if e["is_frame"] == true {
            frame.get_or_insert(h.clone());
        } else if e["carried"][0]["how"].as_str().is_some_and(|h| h.contains("turns")) {
            moving.get_or_insert((h.clone(), e.clone()));
        } else if e["carried"][0]["how"] == "is held still" && e["carried"][0]["joints"].as_array().is_some_and(|j| j.len() > 1) {
            assert!(e["verdict"].as_str().is_some_and(|v| v.contains("disagree")), "{e}");
        }
    }
    let frame = frame.expect("a frame part");
    let (gear_shaft, e) = moving.expect("a part that moves");
    assert!(e["carried"][0]["how"].as_str().is_some_and(|h| h.contains("turns")), "{e}");
    assert_eq!(c.tool("explain_part", json!({"part": "nope"}))["isError"], true);

    // One body with itself is refused; a frame part and a moving one are two bodies.
    assert_eq!(c.tool("explain_link", json!({"a": frame, "b": frame}))["isError"], true);
    let r = c.tool("explain_link", json!({"a": frame, "b": gear_shaft}));
    assert_eq!(r["structuredContent"]["one_body"], false, "{r}");
    assert!(r["structuredContent"]["verdict"].is_string(), "{r}");

    let r = c.tool("simulate", json!({"seconds": 1, "explain": [gear_shaft]}));
    assert_ne!(r["isError"], true, "{r}");
    let why = &r["structuredContent"]["why"][0];
    assert_eq!(why["part"], gear_shaft.as_str(), "{r}");
    assert!(why["held_by"].is_array() && why["pushed_by"].is_array(), "{why}");
    let r = c.tool("simulate", json!({"seconds": 1, "explain": ["a", "b", "c", "d", "e", "f", "g"]}));
    assert_eq!(r["isError"], true, "at most six");

    // A new gear on an axle, pulled off it, then seated again.
    let axle = c.tool("live_parts", json!({"text": "axle"}))["structuredContent"]["parts"][0]["part"].as_str().expect("axle").to_string();
    let r = c.tool("add_part", json!({"part": "3647.dat", "colour": "Red", "on": {"part": axle, "connector": 0}}));
    let gear = r["structuredContent"]["added"][0].as_str().expect("added").to_string();
    let at = |c: &mut Client| c.tool("live_parts", json!({"parts": [gear]}))["structuredContent"]["parts"][0]["at"].clone();
    let home = at(&mut c);
    assert!(c.tool("explain_link", json!({"a": gear, "b": axle}))["structuredContent"]["joint"].is_object(), "on its axle");
    assert_ne!(c.tool("move_parts", json!({"parts": [gear], "by": [0, -60, 60]}))["isError"], true);
    let r = c.tool("explain_link", json!({"a": gear, "b": axle}));
    assert!(r["structuredContent"].get("joint").is_none(), "pulled off: {r}");
    let r = c.tool("seat_part", json!({"part": gear, "on": {"part": axle, "connector": 0}}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"]["moved_ldu"].as_f64().expect("moved") > 50.0, "{r}");
    let back = at(&mut c);
    let off: f64 = (0..3).map(|k| (back[k].as_f64().unwrap() - home[k].as_f64().unwrap()).abs()).sum();
    assert!(off < 0.5, "back where add_part put it: {home} {back}");
    assert!(c.tool("explain_link", json!({"a": gear, "b": axle}))["structuredContent"]["joint"].is_object(), "joined again");
    assert_eq!(c.tool("seat_part", json!({"part": gear, "on": {"part": axle, "connector": 0}}))["isError"], true, "sits there already");
    assert_eq!(c.tool("seat_part", json!({"part": gear, "on": {"part": gear, "connector": 0}}))["isError"], true);
    for _ in 0..3 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    c.close();
}

/// The floor on the cart: on as saved, off, and on again by undo.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_cart_stands_on_the_floor() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Cart on the floor.ldr"), dir.path());
    let floor = |c: &mut Client| c.tool("live_check", json!({}))["structuredContent"]["simulation"]["floor"].clone();
    assert_eq!(floor(&mut c), true);
    let r = c.tool("set_simulation", json!({"floor": false}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(floor(&mut c), false);
    assert_ne!(c.tool("set_simulation", json!({"floor": true}))["isError"], true, "it has wheels");
    assert_eq!(floor(&mut c), true);
    c.close();
}

/// A valve set as a run starts on the valve example, and its position in the run's answer; a
/// part that is no valve and a position past 1 are refused.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn a_valve_is_set_for_a_run() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Valve works a cylinder.ldr"), dir.path());
    let r = c.tool("live_parts", json!({"text": "valve"}));
    let valve = r["structuredContent"]["parts"][0]["part"].as_str().expect("a valve").to_string();
    for position in [1, -1] {
        let r = c.tool("simulate", json!({"seconds": 0.1, "valves": [{"part": valve, "position": position}]}));
        assert_ne!(r["isError"], true, "{r}");
        let air = &r["structuredContent"]["air"];
        assert!(air["valves"].as_array().expect("valves").iter().any(|v| v["position"] == position), "{air}");
    }
    let r = c.tool("simulate", json!({"seconds": 0.1, "valves": [{"part": valve, "position": 2}]}));
    assert_eq!(r["isError"], true, "{r}");
    let r = c.tool("simulate", json!({"seconds": 0.1, "valves": [{"part": "p2", "position": 1}]}));
    assert_eq!(r["isError"], true, "a part that is no valve: {r}");
    c.close();
}

/// A hub's program on a saved model with a Powered Up hub and a motor: none at first, then one
/// written beside the model with the motor on port A (one undo step), read back, and rewritten.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn a_hub_gets_a_program() {
    let dir = tempfile::tempdir().expect("folder");
    let model = dir.path().join("Hub.ldr");
    std::fs::write(
        &model,
        "0 Hub\n0 Name: Hub.ldr\n0 !KINEBRICK ID h1 of=28738.dat at=0,0,0\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 28738.dat\n\
         0 !KINEBRICK ID m1 of=54675.dat at=0,0,-200\n1 71 0 0 -200 1 0 0 0 1 0 0 0 1 54675.dat\n",
    )
    .expect("model");
    let (_window, mut c) = window_on(&model.to_string_lossy(), dir.path());
    let r = c.tool("hub_program", json!({}));
    assert_eq!(r["structuredContent"]["hubs"], json!(["h1"]), "{r}");
    let r = c.tool("hub_program", json!({"hub": "h1"}));
    assert!(r["structuredContent"]["note"].as_str().is_some_and(|n| n.contains("no program")), "{r}");
    assert_eq!(c.tool("hub_program", json!({"hub": "m1"}))["isError"], true, "a motor is no hub");
    assert_eq!(c.tool("hub_program", json!({"hub": "h1", "file": "../x.py", "program": ""}))["isError"], true);

    let text = "from pybricks.pupdevices import Motor\nfrom pybricks.parameters import Port\nMotor(Port.A).run(500)\n";
    let r = c.tool("hub_program", json!({"hub": "h1", "program": text, "ports": {"A": "m1"}}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["undo_label"], "Agent: program hub h1", "{r}");
    assert_eq!(std::fs::read_to_string(dir.path().join("h1.py")).expect("written"), text);
    let r = c.tool("hub_program", json!({"hub": "h1"}));
    assert_eq!(r["structuredContent"]["program"], text, "{r}");
    assert_eq!(r["structuredContent"]["ports"]["A"], "m1", "{r}");

    // Only the program: no step on the model.
    let r = c.tool("hub_program", json!({"hub": "h1", "program": "print('hi')\n"}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"].get("undo_label").is_none(), "{r}");
    // A run says how the hub's program went (running, or why it could not start).
    let r = c.tool("simulate", json!({"seconds": 0.5}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["hubs"][0]["hub"], "h1", "{r}");
    eprintln!("hub after a run: {}", r["structuredContent"]["hubs"][0]);
    assert_ne!(c.tool("undo", json!({}))["isError"], true, "the setup undoes");
    assert!(c.tool("hub_program", json!({"hub": "h1"}))["structuredContent"]["note"].is_string());
    c.close();
}

/// Selecting, copying, swapping and grouping on the spur gear example: the builder's selection
/// shows in live_status; copies in a row and a ring, a swapped gear and a submodel each undo.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_selection_copies_swaps_and_submodels() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Spur gears.ldr"), dir.path());
    let r = c.tool("live_parts", json!({"text": "gear"}));
    let parts = r["structuredContent"]["parts"].as_array().expect("parts").clone();
    let gear = parts[0]["part"].as_str().expect("a gear").to_string();
    let other = parts[1]["part"].as_str().expect("another gear").to_string();
    let count = |c: &mut Client| c.tool("live_status", json!({}))["structuredContent"]["parts"].as_u64().expect("parts");
    let n = count(&mut c);

    // The selection, set and read back.
    let r = c.tool("select", json!({"parts": [gear]}));
    assert_eq!(r["structuredContent"]["selected"], json!([gear]), "{r}");
    let s = c.tool("live_status", json!({}));
    assert_eq!(s["structuredContent"]["selected"], json!([gear]), "{s}");
    assert_eq!(s["structuredContent"]["primary"], gear.as_str(), "{s}");
    let r = c.tool("select", json!({}));
    assert_eq!(r["structuredContent"]["selected_count"], 0, "{r}");
    assert_eq!(c.tool("select", json!({"parts": ["nothing"]}))["isError"], true);

    // Copies: none on top of the parts; a row of three; a ring of four.
    assert_eq!(c.tool("duplicate_parts", json!({"parts": [gear]}))["isError"], true, "a copy in place is refused");
    let r = c.tool("duplicate_parts", json!({"parts": [gear], "by": [0, -40, 0], "copies": 3}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["added"].as_array().expect("added").len(), 3, "{r}");
    assert_eq!(count(&mut c), n + 3);
    let r = c.tool("duplicate_parts", json!({"parts": [gear], "turn": {"dir": [0, 1, 0], "at": [0, 0, 300], "degrees": 90}, "copies": 4}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(count(&mut c), n + 7);
    for _ in 0..2 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    assert_eq!(count(&mut c), n);

    // A gear swapped for a 24 tooth one keeps its place and colour.
    let file = |c: &mut Client, h: &str| c.tool("live_parts", json!({"parts": [h]}))["structuredContent"]["parts"][0].clone();
    let was = file(&mut c, &gear);
    let r = c.tool("replace_parts", json!({"parts": [gear], "with": "3648.dat"}));
    assert_ne!(r["isError"], true, "{r}");
    let now = file(&mut c, &gear);
    assert_eq!(now["file"], "3648.dat", "{now}");
    assert_eq!((now["colour"].clone(), now["origin"].clone()), (was["colour"].clone(), was["origin"].clone()));
    assert_eq!(c.tool("replace_parts", json!({"parts": [gear], "with": "no-such.dat"}))["isError"], true);
    assert_ne!(c.tool("undo", json!({}))["isError"], true);
    assert_eq!(file(&mut c, &gear)["file"], was["file"]);

    // Two gears made a submodel, then released: the parts stay, each step undoes.
    let r = c.tool("make_submodel", json!({"parts": [gear, other], "name": "pair"}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["submodel"], "pair.ldr", "{r}");
    assert_eq!(count(&mut c), n);
    let inside =
        c.tool("live_parts", json!({"text": "gear"}))["structuredContent"]["parts"][0]["part"].as_str().expect("a gear").to_string();
    let r = c.tool("release_submodel", json!({"parts": [inside]}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(count(&mut c), n);
    let r = c.tool("release_submodel", json!({"parts": [gear]}));
    assert_eq!(r["isError"], true, "a loose part is in no submodel: {r}");
    for _ in 0..2 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }
    assert_eq!(file(&mut c, &gear)["file"], was["file"], "back as it was");
    c.close();
}

/// Helpers on the chain example (its own chain is plain links): a chain wrapped round the two
/// gears is one step of the agent's, with an id; it comes out again by that id, and both undo.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn helpers_go_in_and_out_of_the_window_model() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Chain.ldr"), dir.path());
    let r = c.tool("live_parts", json!({"text": "gear"}));
    let gears: Vec<String> =
        r["structuredContent"]["parts"].as_array().expect("parts").iter().filter_map(|p| p["part"].as_str().map(str::to_string)).collect();
    assert_eq!(gears.len(), 2, "{r}");
    let helpers = |c: &mut Client| c.tool("live_check", json!({}))["structuredContent"]["helpers"].as_array().expect("helpers").clone();
    assert!(helpers(&mut c).is_empty());

    let r = c.tool("add_helper", json!({"kind": "rope", "parts": gears}));
    assert_eq!(r["isError"], true, "{r}");
    let r = c.tool("add_helper", json!({"kind": "chain", "parts": [gears[0]]}));
    assert_eq!(r["isError"], true, "one gear is no chain: {r}");
    assert!(helpers(&mut c).is_empty(), "a refused helper leaves nothing");

    let r = c.tool("add_helper", json!({"kind": "chain", "parts": gears}));
    assert_ne!(r["isError"], true, "{r}");
    let a = &r["structuredContent"];
    let id = a["helper"].as_str().expect("its id").to_string();
    assert!(a["fit"].as_str().expect("fit").starts_with("Chain:"), "{a}");
    assert!(a["undo_label"].as_str().expect("label").starts_with("Agent: add chain"), "{a}");
    let now = helpers(&mut c);
    assert_eq!(now.len(), 1, "{now:?}");
    assert_eq!(now[0]["helper"], id.as_str(), "{now:?}");
    assert_eq!(now[0]["on"].as_array().expect("on").len(), 2, "{now:?}");
    // The driven gear turns in a run, and the turn says what it is about.
    let r = c.tool("simulate", json!({"seconds": 1}));
    assert!(r["structuredContent"]["moved_count"].as_u64().expect("moved") >= 1, "{r}");
    assert!(r["structuredContent"]["moved"][0]["axis"]["dir"].is_array(), "{r}");

    let r = c.tool("remove_helper", json!({"helper": "nothing"}));
    assert_eq!(r["isError"], true, "{r}");
    let r = c.tool("remove_helper", json!({"helper": id}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(helpers(&mut c).is_empty());
    assert_ne!(c.tool("undo", json!({}))["isError"], true);
    assert_eq!(helpers(&mut c).len(), 1, "undo brings it back");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);
    assert!(helpers(&mut c).is_empty(), "and the chain itself undoes");

    // One link more than the app picked is still one step.
    let r = c.tool("add_helper", json!({"kind": "chain", "parts": gears, "resize": 1}));
    assert_ne!(r["isError"], true, "{r}");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);
    assert!(helpers(&mut c).is_empty());

    // No cams here: the search says so and makes no step.
    let r = c.tool("find_cams", json!({}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["structuredContent"]["cams_new"].as_array().expect("cams").is_empty(), "{r}");
    c.close();
}

/// A band, a string and a flexible axle: each example's own helper is taken out and fitted again
/// on the parts it was on, by the tool for its kind.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn each_kind_of_helper_goes_back_on_its_parts() {
    for (folder, file, kind) in
        [("wip", "Band lever.ldr", "band"), ("wip", "Pulley block.ldr", "string"), ("wip", "Flexible axle.ldr", "flexible_axle")]
    {
        let dir = tempfile::tempdir().expect("folder");
        let (_window, mut c) = window_on(&example_in(folder, file), dir.path());
        let helpers = |c: &mut Client| c.tool("live_check", json!({}))["structuredContent"]["helpers"].as_array().expect("helpers").clone();
        let was = helpers(&mut c);
        assert_eq!(was.len(), 1, "{file}: {was:?}");
        let on = was[0]["on"].clone();
        let r = c.tool("remove_helper", json!({"helper": was[0]["helper"]}));
        assert_ne!(r["isError"], true, "{file}: {r}");
        assert!(helpers(&mut c).is_empty(), "{file}");
        let r = c.tool("add_helper", json!({"kind": kind, "parts": on}));
        assert_ne!(r["isError"], true, "{file}: {r}");
        assert!(r["structuredContent"]["undo_label"].as_str().expect("label").starts_with("Agent: add"), "{file}: {r}");
        assert!(!r["structuredContent"]["fit"].as_str().expect("fit").is_empty(), "{file}: {r}");
        let now = helpers(&mut c);
        assert_eq!(now.len(), 1, "{file}: {now:?}");
        assert_eq!(now[0]["kind"], was[0]["kind"], "{file}");
        // Both steps are the agent's to undo.
        for _ in 0..2 {
            assert_ne!(c.tool("undo", json!({}))["isError"], true, "{file}");
        }
        assert_eq!(helpers(&mut c), was, "{file}: as it was");
        c.close();
    }
}

/// The cam example's cam is saved in the model: a search finds nothing new and says which it has.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn a_cam_search_names_the_cams_already_saved() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in(".", "Cam.ldr"), dir.path());
    let r = c.tool("find_cams", json!({}));
    assert_ne!(r["isError"], true, "{r}");
    let a = &r["structuredContent"];
    assert!(a["cams_new"].as_array().expect("new").is_empty(), "{a}");
    assert_eq!(a["cams_already_saved"].as_array().expect("saved").len(), 1, "{a}");
    assert_eq!(c.tool("undo", json!({}))["isError"], true, "no step was made");
    c.close();
}

/// Balls, stops and the small answers on the spur gear example: a ball dropped beside the model
/// falls onto the table, one over it lands near a part; two gears take a stop and lose it; a part
/// lists its origin and rotation; `choice` beside `on` is read.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn balls_and_stops_in_the_window_model() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Spur gears.ldr"), dir.path());
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    let mesh = &check["gear_meshes"][0];
    let (a, b) = (mesh["a"].as_str().expect("a").to_string(), mesh["b"].as_str().expect("b").to_string());

    let part = c.tool("live_parts", json!({"parts": [a]}))["structuredContent"]["parts"][0].clone();
    let origin: Vec<f64> = part["origin"].as_array().expect("origin").iter().filter_map(Value::as_f64).collect();
    assert_eq!(part["rotation"].as_array().expect("rotation").len(), 9, "{part}");

    // Far to the side there is only the table.
    let r = c.tool("drop_balls", json!({"at": [origin[0] - 600.0, origin[1] - 100.0, origin[2]], "seconds": 3}));
    assert_ne!(r["isError"], true, "{r}");
    let s = &r["structuredContent"];
    assert_eq!(s["summary"]["fell_out"], 1, "{s}");
    assert_eq!(s["balls"][0]["onto"], "the table", "{s}");
    // Over the gear, the ball meets the model: whatever becomes of it, it was near a part.
    let r = c.tool("drop_balls", json!({"at": [origin[0], origin[1] - 120.0, origin[2]], "seconds": 3, "balls": 3, "rate": 2}));
    assert_ne!(r["isError"], true, "{r}");
    let s = &r["structuredContent"];
    assert_eq!(s["dropped"], 3, "{s}");
    assert_eq!(s["after"], "nothing in the model changed", "{s}");
    let r = c.tool("drop_balls", json!({"seconds": 500}));
    assert_eq!(r["isError"], true, "{r}");
    // Nothing of the agent's to undo: a ball run is no step.
    assert_eq!(c.tool("undo", json!({}))["isError"], true);

    let r = c.tool("set_stop", json!({"a": a, "b": b}));
    assert_ne!(r["isError"], true, "{r}");
    let r = c.tool("set_stop", json!({"a": a, "b": b}));
    assert_eq!(r["isError"], true, "already there: {r}");
    let r = c.tool("set_stop", json!({"a": a, "b": b, "on": false}));
    assert_ne!(r["isError"], true, "{r}");
    for _ in 0..2 {
        assert_ne!(c.tool("undo", json!({}))["isError"], true);
    }

    // `choice` given beside `on` picks that pose.
    let axle =
        c.tool("live_parts", json!({"text": "axle"}))["structuredContent"]["parts"][0]["part"].as_str().expect("an axle").to_string();
    let r = c.tool("add_part", json!({"part": "3647.dat", "colour": "Red", "on": {"part": axle, "connector": 0}, "choice": 1}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["chosen"], 1, "{r}");
    c.close();
}

/// Parts that cut into each other: the check lists them, and each change says what it left
/// cutting into another part. A beam put through another is found, moving it out clears it, undo
/// brings it back, and a pin put in a hole sideways is named as that.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn overlaps_show_in_the_check_and_after_each_change() {
    let dir = tempfile::tempdir().expect("folder");
    let path = dir.path().join("beams.ldr");
    // A 7L beam, and a 5L one well away from it.
    let text = ["0 Beams", "1 4 0 0 0 1 0 0 0 1 0 0 0 1 32524.dat", "1 1 0 0 400 1 0 0 0 1 0 0 0 1 32316.dat", ""];
    std::fs::write(&path, text.join("\n")).expect("the model");
    let (_window, mut c) = window_on(path.to_str().expect("a path"), dir.path());
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    assert_eq!(check["overlaps"], json!([]), "{check}");

    // A 3L beam across the middle of the 7L, at the same height.
    let r = c.tool("add_part", json!({"part": "32523.dat", "colour": 1, "at": [0, 0, 0], "rotation": [0, 0, 1, 0, 1, 0, -1, 0, 0]}));
    assert_ne!(r["isError"], true, "{r}");
    let s = &r["structuredContent"];
    let beam = s["added"][0].as_str().expect("the new beam").to_string();
    let cuts = s["overlaps_new"].as_array().expect("overlaps_new");
    assert_eq!(cuts.len(), 1, "{s}");
    assert_eq!(cuts[0]["part"], beam.as_str(), "the 3L is the smaller: {s}");
    assert_eq!(cuts[0]["into_file"], "32524.dat", "{s}");
    assert!(cuts[0]["depth"].as_f64().expect("depth") > 5.0, "{s}");
    assert!(cuts[0].get("wrong_way_in_hole").is_none(), "{s}");
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    assert_eq!(check["overlaps"].as_array().map(Vec::len), Some(1), "{check}");

    // Moved clear, nothing new; undone, it cuts in again.
    let r = c.tool("move_parts", json!({"parts": [beam], "by": [0, -100, 0]}));
    assert_eq!(r["structuredContent"]["overlaps_new"], json!([]), "{r}");
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    assert_eq!(check["overlaps"], json!([]), "{check}");
    let r = c.tool("undo", json!({}));
    assert_eq!(r["structuredContent"]["overlaps_new"].as_array().map(Vec::len), Some(1), "{r}");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);

    // A pin into a hole of the 7L from the side (its holes run along Y).
    let r = c.tool("add_part", json!({"part": "2780.dat", "colour": 0, "at": [0, 0, -40]}));
    let s = &r["structuredContent"];
    let pin = s["added"][0].as_str().expect("the pin");
    let cuts = s["overlaps_new"].as_array().expect("overlaps_new");
    assert_eq!(cuts.len(), 1, "{s}");
    assert_eq!(cuts[0]["part"], pin, "{s}");
    assert_eq!(cuts[0]["wrong_way_in_hole"], true, "{s}");
    c.close();
}

/// The average colour of a picture's `rows` (shares of its height, top 0) as live_render sent it.
fn rows_colour(r: &Value, rows: std::ops::Range<f64>) -> [f64; 3] {
    use base64::Engine;
    let data = r["content"][0]["data"].as_str().expect("a picture");
    let bytes = base64::engine::general_purpose::STANDARD.decode(data).expect("base64");
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes)).read_info().expect("a PNG");
    let mut px = vec![0; reader.output_buffer_size().expect("size")];
    let info = reader.next_frame(&mut px).expect("pixels");
    let (w, h) = (info.width as usize, info.height as usize);
    let (mut sum, mut n) = ([0.0; 3], 0.0);
    for y in (rows.start * h as f64) as usize..(rows.end * h as f64) as usize {
        for x in 0..w {
            for k in 0..3 {
                sum[k] += f64::from(px[(y * w + x) * 4 + k]);
            }
            n += 1.0;
        }
    }
    sum.map(|s| s / n)
}

/// set_look changes the window's Rendered look, which live_render then shows: the backdrop
/// behind the model and the floor under it take the colours asked for; a bad colour changes
/// nothing.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_look_is_set_and_shows_in_pictures() {
    let dir = tempfile::tempdir().expect("folder");
    let path = dir.path().join("brick.ldr");
    std::fs::write(&path, "0 Brick\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n").expect("the model");
    let (_window, mut c) = window_on(path.to_str().expect("a path"), dir.path());
    let r = c.tool("set_look", json!({}));
    let s = &r["structuredContent"];
    assert_eq!(s["rendered"], false, "{r}");
    assert!(s["lights"].as_array().is_some_and(|l| l.len() == 3), "{r}");
    assert!(s["note"].as_str().is_some_and(|n| n.contains("off")), "{r}");

    let r = c.tool("set_look", json!({"floor": "teal"}));
    assert_eq!(r["isError"], true, "{r}");

    // Looking from a little above: the sky behind in the top rows, the floor in the bottom ones.
    let look = |c: &mut Client, backdrop: &str, floor: &str| {
        let r =
            c.tool("set_look", json!({"rendered": true, "light": "photo studio", "backdrop": backdrop, "floor": floor, "ground": false}));
        assert_ne!(r["isError"], true, "{r}");
        assert_eq!(r["structuredContent"]["light"], "Photo studio", "{r}");
        let r = c.tool("live_render", json!({"width": 320, "height": 200, "views": ["0,15"]}));
        assert_ne!(r["isError"], true, "{r}");
        (rows_colour(&r, 0.0..0.1), rows_colour(&r, 0.9..1.0))
    };
    let (black_sky, wood_floor) = look(&mut c, "black", "wood");
    let (white_sky, blue_floor) = look(&mut c, "#ffffff", "0,60,200");
    assert!(black_sky.iter().all(|&v| v < 40.0), "{black_sky:?}");
    assert!(white_sky.iter().all(|&v| v > 150.0), "{white_sky:?}");
    assert!(wood_floor[0] > wood_floor[2] + 10.0, "a wood floor is warm: {wood_floor:?}");
    assert!(blue_floor[2] > blue_floor[0] + 10.0, "a blue floor is blue: {blue_floor:?}");

    // A shadow catcher: the floor away from the model is the white backdrop, not the blue floor.
    let r = c.tool("set_look", json!({"shadow_catcher": true}));
    assert_eq!(r["structuredContent"]["shadow_catcher"], true, "{r}");
    let r = c.tool("live_render", json!({"width": 320, "height": 200, "views": ["0,15"]}));
    let caught = rows_colour(&r, 0.9..1.0);
    assert!((caught[2] - caught[0]).abs() < 10.0 && caught[0] > 150.0, "the white backdrop shows through: {caught:?}");

    // A light from a file, and its map behind the model: the top rows change from plain white.
    let hdr = dir.path().join("my light.hdr");
    std::fs::copy(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("assets/hdri/cyclorama_hard_light_2k.hdr"), &hdr).expect("a map");
    let r = c.tool("set_look", json!({"light": hdr.to_str(), "backdrop": "light"}));
    assert_ne!(r["isError"], true, "{r}");
    assert_eq!(r["structuredContent"]["backdrop"], "light", "{r}");
    let r = c.tool("live_render", json!({"width": 320, "height": 200, "views": ["0,15"]}));
    let mapped = rows_colour(&r, 0.0..0.1);
    assert!(mapped.iter().zip(white_sky).any(|(a, b)| (a - b).abs() > 5.0), "{mapped:?} against {white_sky:?}");
    let r = c.tool("set_look", json!({"light": dir.path().join("none.hdr").to_str()}));
    assert_eq!(r["isError"], true, "a missing file is refused: {r}");
    c.close();
}

/// A solved level names its own ball source and sink: with nothing asked for, the balls go in
/// there and arrive.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn balls_run_from_the_models_own_input_to_its_exit() {
    let dir = tempfile::tempdir().expect("folder");
    let model = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/models/levels/first_slope_solved.ldr");
    let model = model.canonicalize().expect("the level").to_string_lossy().trim_start_matches(r"\?\").to_string();
    let (_window, mut c) = window_on(&model, dir.path());
    let r = c.tool("drop_balls", json!({"seconds": 20}));
    assert_ne!(r["isError"], true, "{r}");
    let s = &r["structuredContent"];
    assert_eq!(s["input"]["from"], "the model's own lines", "{s}");
    let arrived = s["summary"]["arrived"].as_u64().expect("arrived");
    assert!(arrived >= 1, "{s}");
    assert_eq!(s["exit"]["arrived"], arrived, "{s}");
    assert!(s["balls"][0]["took_s"].as_f64().expect("took") > 0.0, "{s}");
    assert_eq!(s["summary"]["fell_out"], 0, "{s}");
    c.close();
}

/// The setup tools on the spur gear example: each change answers with what changed and undoes;
/// a track and a run turn the gears 3 : 1; the builder's steps are not the agent's to undo.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_setup_tools_change_the_window_model() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("wip", "Spur gears.ldr"), dir.path());
    let check = c.tool("live_check", json!({}))["structuredContent"].clone();
    let mesh = &check["gear_meshes"][0];
    let (a, b) = (mesh["a"].as_str().expect("a").to_string(), mesh["b"].as_str().expect("b").to_string());
    assert_eq!(check["timeline"]["tracks"].as_array().expect("tracks").len(), 1, "{check}");

    let r = c.tool("undo", json!({}));
    assert_eq!(r["isError"], true, "nothing of the agent's to undo: {r}");

    let r = c.tool("set_mesh", json!({"a": a, "b": b, "mesh": "off"}));
    assert_ne!(r["isError"], true, "{r}");
    let gone = &r["structuredContent"]["changes"]["gear_meshes_gone"];
    assert_eq!(gone.as_array().expect("gone").len(), 1, "{r}");
    assert!(r["structuredContent"]["undo_label"].as_str().expect("label").starts_with("Agent:"), "{r}");
    let r = c.tool("undo", json!({}));
    assert_eq!(r["structuredContent"]["changes"]["gear_meshes_new"].as_array().expect("new").len(), 1, "{r}");

    let r = c.tool("set_mesh", json!({"a": "p1", "b": a, "mesh": "on"}));
    assert_eq!(r["isError"], true, "a frame is no gear: {r}");
    let r = c.tool("set_joint", json!({"a": a, "b": b, "kind": "sideways"}));
    assert_eq!(r["isError"], true, "{r}");

    // The example's own track turns the small gear at 30 rpm: the 24-tooth turns at 10.
    let r = c.tool("simulate", json!({"seconds": 1, "pictures": 2, "width": 160, "height": 100}));
    assert_ne!(r["isError"], true, "{r}");
    let images = r["content"].as_array().expect("content").iter().filter(|b| b["type"] == "image").count();
    assert_eq!(images, 2, "two pictures of the run: {r}");
    let moved = r["structuredContent"]["moved"].as_array().expect("moved").clone();
    assert_eq!(moved.len(), 2, "{r}");
    let rpms: Vec<f64> = moved.iter().map(|m| m["rpm_now"].as_f64().expect("rpm").abs()).collect();
    assert!((rpms[0] / rpms[1] - 3.0).abs() < 0.05, "3 : 1, {rpms:?}");

    // The example's gears sit tooth on tooth: turning one interleaves them.
    assert_eq!(mesh["tooth_on_tooth"], true, "{check}");
    let r = c.tool("turn_to_mesh", json!({"a": a, "b": b}));
    assert_ne!(r["isError"], true, "{r}");
    let r = c.tool("live_check", json!({}));
    assert_eq!(r["structuredContent"]["gear_meshes"][0]["tooth_on_tooth"], false, "{r}");
    let r = c.tool("turn_to_mesh", json!({"a": a, "b": b}));
    assert_eq!(r["isError"], true, "already in mesh: {r}");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);

    // Stop its track and the run is still; then the step undoes.
    let track = check["timeline"]["tracks"][0]["part"].as_str().expect("track").to_string();
    let r = c.tool("set_motor", json!({"part": track, "on": false}));
    assert_ne!(r["isError"], true, "{r}");
    let r = c.tool("simulate", json!({"seconds": 0.5}));
    assert_eq!(r["structuredContent"]["moved_count"], 0, "{r}");
    assert_ne!(c.tool("undo", json!({}))["isError"], true);
    let r = c.tool("live_check", json!({}));
    assert_eq!(r["structuredContent"]["timeline"]["tracks"][0]["on"], true, "{r}");
    c.close();
}

#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_live_tools_reach_an_open_window() {
    let dir = tempfile::tempdir().expect("folder");
    let file = dir.path().join("live.json");
    let model = example("Helper playground.ldr");
    // `--ui-actions` keeps this run from touching the user's recent files and layouts.
    let _window = Window(
        Command::new(env!("CARGO_BIN_EXE_kinebrick-studio"))
            .args([model.as_str(), "--allow-agents", "--ui-actions", "none"])
            .env("KB_LIVE_FILE", &file)
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("start the window"),
    );
    let mut c = Client::new_at(&file);
    let t = Instant::now();
    let status = loop {
        let r = c.tool("live_status", json!({}));
        if r["structuredContent"]["ready"] == true {
            break r;
        }
        assert!(t.elapsed() < Duration::from_secs(120), "never ready: {r}");
        std::thread::sleep(Duration::from_millis(200));
    };
    assert!(status["structuredContent"]["model"].as_str().expect("model").ends_with("Helper playground.ldr"), "{status}");
    assert_eq!(status["structuredContent"]["mode"], "build", "{status}");

    // Connectivity may still be building just after the model is ready.
    let t = Instant::now();
    let r = loop {
        let r = c.tool("live_check", json!({}));
        if r["isError"] != true {
            break r;
        }
        assert!(t.elapsed() < Duration::from_secs(60), "{r}");
        std::thread::sleep(Duration::from_millis(200));
    };
    let check = &r["structuredContent"];
    assert_eq!(check["parts"], status["structuredContent"]["parts"], "{r}");
    assert!(check["bodies"].as_u64().expect("bodies") > 0, "{r}");
    // Problems name their parts by handle.
    for p in check["problems"].as_array().expect("problems") {
        for h in p["parts"].as_array().expect("parts") {
            assert!(h.as_str().is_some_and(|h| !h.is_empty()), "{p}");
        }
    }

    let r = c.tool("live_parts", json!({}));
    assert_ne!(r["isError"], true, "{r}");
    let listed = r["structuredContent"]["parts"].as_array().expect("parts").clone();
    assert!(!listed.is_empty(), "{r}");
    let first = listed[0]["part"].as_str().expect("handle").to_string();
    let r = c.tool("live_parts", json!({"parts": [first.clone()], "connectors": true}));
    let one = &r["structuredContent"]["parts"];
    assert_eq!(one[0]["part"], first.as_str(), "{r}");
    assert!(one[0]["connectors"].is_array(), "{r}");
    let r = c.tool("live_parts", json!({"parts": ["p999999"]}));
    assert_eq!(r["isError"], true, "an unknown handle is refused: {r}");

    let r = c.tool("live_render", json!({"width": 320, "height": 200}));
    assert_ne!(r["isError"], true, "{r}");
    assert!(r["content"][0]["data"].as_str().expect("data").starts_with("iVBOR"), "a PNG: {r}");

    // Two sides, framed on a part, labelled, with overlays: two pictures and the labels named.
    let r = c.tool(
        "live_render",
        json!({"width": 320, "height": 200, "views": ["front", "30,20"], "focus": [first.clone()], "label": true,
               "overlays": ["joints", "bodies"], "isolate": ["moving"], "ghost": true}),
    );
    assert_ne!(r["isError"], true, "{r}");
    let blocks = r["content"].as_array().expect("content");
    assert_eq!(blocks.iter().filter(|b| b["type"] == "image").count(), 2, "{r}");
    assert!(blocks.iter().any(|b| b["text"].as_str().is_some_and(|t| t.contains(first.as_str()))), "labelled: {r}");
    let r = c.tool("live_render", json!({"views": ["sideways"]}));
    assert_eq!(r["isError"], true, "an unknown side is refused: {r}");
    c.close();
}

/// Profiling the play worker: off it says how to start; on, a played model gives a sample a
/// second with its stages, and off again the samples stay to be read.
#[test]
#[ignore = "needs the LDraw library, a GPU and a desktop"]
fn the_play_worker_is_profiled() {
    let dir = tempfile::tempdir().expect("folder");
    let (_window, mut c) = window_on(&example_in("", "Two cranks from one motor.ldr"), dir.path());
    let r = c.tool("live_profile", json!({}))["structuredContent"].clone();
    assert_eq!((r["profiling"].clone(), r["samples"].clone()), (json!(false), json!([])), "{r}");
    assert!(r["note"].as_str().is_some_and(|n| n.contains("on: true")), "{r}");
    let r = c.tool("live_profile", json!({"on": true}))["structuredContent"].clone();
    assert_eq!(r["profiling"], true, "{r}");
    let r = c.tool("simulate", json!({"seconds": 3}));
    assert_ne!(r["isError"], true, "{r}");
    let r = c.tool("live_profile", json!({"on": false, "seconds": 60}))["structuredContent"].clone();
    assert_eq!(r["profiling"], false, "{r}");
    let samples = r["samples"].as_array().expect("samples");
    assert!(!samples.is_empty(), "a sample a second: {r}");
    let s = &r["summary"];
    assert!(s["steps"].as_u64().is_some_and(|n| n > 0) && s["model_s"].as_f64().is_some_and(|t| t > 0.0), "{r}");
    assert!(s["ms_per_step"].as_f64().is_some_and(|ms| ms > 0.0), "{r}");
    let stages: Vec<&str> = s["stages"].as_array().expect("stages").iter().filter_map(|t| t["stage"].as_str()).collect();
    assert!(stages.contains(&"step"), "{r}");
    // Off, the samples stay to be read.
    let again = c.tool("live_profile", json!({}))["structuredContent"].clone();
    assert_eq!(again["samples"].as_array().map(Vec::len), Some(samples.len().min(5)), "{again}");
    c.close();
}
