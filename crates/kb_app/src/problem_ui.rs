//! Reporting a problem: after a crash or a hang the last run never got over, a notice at start
//! ("Kinebrick closed unexpectedly last time"); and Help › Report a problem…. Both show the report
//! ([`kb_sim::crash`]), copy it, or open a new GitHub issue with the system info filled in. Nothing
//! is sent by the app: the user files the issue and pastes the report.

use kb_sim::crash;
use std::path::{Path, PathBuf};

/// The public repository, where issues are filed (the code's own is private).
const REPO: &str = "https://github.com/fhareide/kinebrick-studio-releases";

/// A report up to this long goes into the new issue itself; a longer one is pasted by the user.
const IN_URL: usize = 1500;

/// The notice and the report window.
#[derive(Debug, Default)]
pub struct ProblemUi {
    /// The report the last run left, while its notice shows.
    notice: Option<PathBuf>,
    /// The report window is open, with this report (`None`: none was written).
    window: Option<Option<Report>>,
}

#[derive(Debug)]
struct Report {
    path: PathBuf,
    text: String,
}

impl Report {
    fn read(path: &Path) -> Option<Self> {
        let text = std::fs::read_to_string(path).ok()?;
        Some(Report { path: path.to_path_buf(), text })
    }
}

impl ProblemUi {
    /// At start: a report from the last run, if it left one the user hasn't seen.
    pub fn at_start() -> Self {
        ProblemUi { notice: crash::pending(&crash::log_dir()), window: None }
    }

    /// Help › Report a problem…: the window with the newest report (if any).
    pub fn open(&mut self) {
        self.window = Some(crash::latest(&crash::log_dir()).and_then(|p| Report::read(&p)));
    }

    /// The notice goes, and doesn't come back for this report.
    fn dismiss(&mut self) {
        if let Some(p) = self.notice.take()
            && let Err(e) = crash::mark_seen(&crash::log_dir(), &p)
        {
            eprintln!("could not note the report as seen: {e}");
        }
    }

    pub fn show(&mut self, ctx: &egui::Context) {
        if let Some(path) = self.notice.clone() {
            self.notice_card(ctx, &path);
        }
        if let Some(report) = &self.window {
            let mut open = true;
            egui::Window::new("Report a problem")
                .id(egui::Id::unique("report a problem"))
                .frame(crate::kit::window_frame())
                .order(egui::Order::Foreground)
                .open(&mut open)
                .collapsible(false)
                .default_width(560.0)
                .show(ctx, |ui| window_body(ui, report.as_ref()));
            if !open {
                self.window = None;
            }
        }
    }

    fn notice_card(&mut self, ctx: &egui::Context, path: &Path) {
        let mut close = false;
        let mut show = false;
        egui::Window::new("Kinebrick closed unexpectedly last time")
            .id(egui::Id::unique("closed unexpectedly"))
            .frame(crate::kit::window_frame())
            .order(egui::Order::Foreground)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::RIGHT_BOTTOM, egui::vec2(-16.0, -40.0))
            .show(ctx, |ui| {
                ui.label("A report was saved on this computer. Nothing was sent.");
                ui.label("You can help fix it by filing the report on GitHub.");
                ui.add_space(6.0);
                // Dismiss on the left, the report's buttons on the right with filing it last. The
                // card is as wide as the row needs, so the two sides never overlap.
                use crate::kit::Btn;
                egui::Sides::new().spacing(24.0).show(
                    ui,
                    |ui| {
                        if ui.add(Btn::ghost("Dismiss")).clicked() {
                            close = true;
                        }
                    },
                    |ui| {
                        if ui.add(Btn::primary("Report on GitHub")).clicked() {
                            let text = Report::read(path).map(|r| r.text).unwrap_or_default();
                            file_issue(ui.ctx(), &text);
                        }
                        if ui.add(Btn::secondary("Copy report")).clicked()
                            && let Some(r) = Report::read(path)
                        {
                            ui.ctx().copy_text(r.text);
                        }
                        if ui.add(Btn::secondary("Show report")).clicked() {
                            show = true;
                        }
                    },
                );
            });
        if show {
            self.window = Some(Report::read(path));
            close = true;
        }
        if close {
            self.dismiss();
        }
    }
}

fn window_body(ui: &mut egui::Ui, report: Option<&Report>) {
    match report {
        Some(r) => {
            ui.label("The last report saved on this computer. Nothing is sent by the app.");
            ui.weak(r.path.display().to_string());
        }
        None => {
            ui.label("No crash or hang has been recorded. You can still report a problem on GitHub.");
        }
    }
    ui.add_space(6.0);
    ui.horizontal(|ui| {
        if let Some(r) = report {
            if ui.button("Copy report").clicked() {
                ui.ctx().copy_text(r.text.clone());
            }
            if ui.button("Show file").clicked() {
                crate::render::reveal(&r.path, false);
            }
        }
        if ui.button("Report on GitHub").clicked() {
            file_issue(ui.ctx(), report.map_or("", |r| r.text.as_str()));
        }
    });
    ui.add_space(6.0);
    let mut text = report.map_or_else(crash::system_info, |r| r.text.clone());
    egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
        ui.add(egui::TextEdit::multiline(&mut text).code_editor().desired_width(f32::INFINITY).interactive(true));
    });
}

/// Opens a new GitHub issue in the browser; a long report goes on the clipboard to paste.
fn file_issue(ctx: &egui::Context, report: &str) {
    if report.len() > IN_URL {
        ctx.copy_text(report.to_string());
    }
    ctx.open_url(egui::OpenUrl::new_tab(issue_url(report)));
}

/// The new-issue page: a title, the system info, and the report itself if it is short; a long one
/// is left for the user to paste (it is on the clipboard).
pub fn issue_url(report: &str) -> String {
    let first = report.lines().find(|l| l.starts_with("Panic: ")).map(|l| l.trim_start_matches("Panic: "));
    let title = match (report.starts_with("Kinebrick Studio hang"), first) {
        (true, _) => "The window stopped answering".to_string(),
        (false, Some(m)) => format!("Crash: {}", m.chars().take(80).collect::<String>()),
        (false, None) if report.is_empty() => String::new(),
        (false, None) => "Crash".to_string(),
    };
    let report_part = if report.is_empty() {
        String::new()
    } else if report.len() <= IN_URL {
        format!("\n**Report**\n```\n{}\n```\n", report.trim_end())
    } else {
        "\n**Report**\n<!-- The report is on your clipboard: paste it here. -->\n\n".to_string()
    };
    let body = format!(
        "**What happened**\n<!-- What were you doing? Can you make it happen again? -->\n\n**System**\n```\n{}```\n{report_part}",
        crash::system_info()
    );
    format!("{REPO}/issues/new?title={}&body={}", encode(&title), encode(&body))
}

/// Percent-encodes everything but letters, digits and `-_.~`.
fn encode(s: &str) -> String {
    let mut out = String::with_capacity(s.len() * 3);
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || b"-_.~".contains(&b) {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

/// `KB_TEST_PANIC=1`: a deliberate panic in the first frame, to try crash reports (`hang`: the
/// window stops answering for 7 s once instead).
pub fn test_panic() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| match std::env::var("KB_TEST_PANIC").as_deref() {
        Ok("hang") => std::thread::sleep(std::time::Duration::from_secs(7)),
        Ok(v) if !v.is_empty() && v != "0" => panic!("KB_TEST_PANIC is set: a deliberate panic to test crash reports"),
        _ => {}
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(s: &str) -> String {
        let b = s.as_bytes();
        let mut out = Vec::new();
        let mut i = 0;
        while i < b.len() {
            if b[i] == b'%' {
                out.push(u8::from_str_radix(&s[i + 1..i + 3], 16).unwrap());
                i += 3;
            } else {
                out.push(b[i]);
                i += 1;
            }
        }
        String::from_utf8(out).unwrap()
    }

    fn parts(url: &str) -> (String, String) {
        let q = url.strip_prefix(&format!("{REPO}/issues/new?")).expect(url);
        let (t, b) = q.split_once('&').unwrap();
        (decode(t.strip_prefix("title=").unwrap()), decode(b.strip_prefix("body=").unwrap()))
    }

    #[test]
    fn a_short_report_goes_in_the_issue() {
        let report = "Kinebrick Studio crash report\nVersion: 1\n\nPanic: index out of bounds\nat a.rs:1:1\n";
        let url = issue_url(report);
        assert!(!url.contains(' ') && !url.contains('\n'), "{url}");
        let (title, body) = parts(&url);
        assert_eq!(title, "Crash: index out of bounds");
        assert!(body.contains(&crash::system_info()), "{body}");
        assert!(body.contains("Panic: index out of bounds\nat a.rs:1:1\n```"), "{body}");
    }

    #[test]
    fn a_long_report_is_pasted() {
        let report = format!("Kinebrick Studio hang report\n{}", "frame: sim\n".repeat(400));
        let url = issue_url(&report);
        let (title, body) = parts(&url);
        assert_eq!(title, "The window stopped answering");
        assert!(body.contains("paste it here"));
        assert!(!body.contains("frame: sim"));
        assert!(url.len() < 2000, "{}", url.len());
    }

    #[test]
    fn with_no_report_only_the_system() {
        let (title, body) = parts(&issue_url(""));
        assert_eq!(title, "");
        assert!(body.contains(&crash::system_info()));
        assert!(!body.contains("**Report**"));
    }

    #[test]
    fn encoding() {
        assert_eq!(encode("a b&c=é"), "a%20b%26c%3D%C3%A9");
    }
}
