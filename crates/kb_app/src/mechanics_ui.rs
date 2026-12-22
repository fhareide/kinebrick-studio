//! What the Mechanics pane held of connections, now drawn in the Selection pane (plan
//! `mechanism-panel.md`, §2c): the bar for the view's link markers ([`view_bar`]), the details of
//! the link clicked in the view ([`link_detail`]) and the list of links ([`all_links`]). The
//! pane's tabs are folds of the Selection pane's model section; [`set_tab`] opens one.
//!
//! With the markers on (`C`), every moving link has a marker in the view (`links::draw`),
//! coloured by kind. Clicking a marker selects that link; clicking a part selects the part.

use crate::UiActions;
use crate::help::HelpExt;
use crate::kit::{self, Btn, Dot, Row, Trailing, icon};
use crate::links::{self, Badge, Link, Menu, Mode, Target};
use crate::theme;
use crate::view::ModelView;

/// The pane's tabs.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Tab {
    #[default]
    Connections,
    /// Gravity, contacts and the other switches, and what is simulated.
    Physics,
    Limits,
    Checks,
}

/// Opens the fold of the Selection pane's model section that holds what tab `t` held.
pub fn set_tab(ctx: &egui::Context, t: Tab) {
    kit::open_fold(
        ctx,
        match t {
            Tab::Connections => "model-links",
            Tab::Physics => "model-simulated",
            Tab::Limits => "model-limits",
            Tab::Checks => "model-checks",
        },
    );
}

/// The Connections list's filters, kept between frames.
#[derive(Debug, Clone)]
struct Filter {
    all: bool,
    /// Kinds hidden, by [`Group`].
    hidden: Vec<Group>,
    search: String,
}

impl Default for Filter {
    fn default() -> Self {
        Self { all: false, hidden: vec![Group::Removed], search: String::new() }
    }
}

/// Which links the view marks: they follow the Connections list's scope (the selected parts'
/// links, or all) and its kind chips.
#[derive(Debug, Clone)]
pub struct Markers {
    pub all: bool,
    hidden: Vec<Group>,
}

impl Markers {
    pub fn shows(&self, b: Badge) -> bool {
        !self.hidden.contains(&Group::of(b))
    }
}

pub fn markers(ctx: &egui::Context) -> Markers {
    let f: Filter = ctx.data(|d| d.get_temp(filter_id())).unwrap_or_default();
    Markers { all: f.all, hidden: f.hidden }
}

/// Lists (and marks) every link, or the selected parts' (`--ui-actions mechtab:connections-all`).
pub fn set_all(ctx: &egui::Context, all: bool) {
    ctx.data_mut(|d| d.get_temp_mut_or_default::<Filter>(filter_id()).all = all);
}

fn filter_id() -> egui::Id {
    egui::Id::unique("conn_filter")
}

/// The kinds the list filters by.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Group {
    Turn,
    Slide,
    Gear,
    Ratio,
    Cam,
    Rigid,
    Removed,
}

impl Group {
    const ALL: [Group; 7] = [Group::Turn, Group::Slide, Group::Gear, Group::Ratio, Group::Cam, Group::Rigid, Group::Removed];

    fn of(b: Badge) -> Self {
        match b {
            Badge::Turn | Badge::TurnSlide => Group::Turn,
            Badge::Slide => Group::Slide,
            Badge::Gear | Badge::Chain => Group::Gear,
            Badge::Ratio => Group::Ratio,
            Badge::Cam => Group::Cam,
            Badge::Rigid => Group::Rigid,
            Badge::Removed => Group::Removed,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Group::Turn => "Turn",
            Group::Slide => "Slide",
            Group::Gear => "Gear",
            Group::Ratio => "Ratio",
            Group::Cam => "Cam",
            Group::Rigid => "Rigid",
            Group::Removed => "Not connected",
        }
    }

    fn badge(self) -> Badge {
        match self {
            Group::Turn => Badge::Turn,
            Group::Slide => Badge::Slide,
            Group::Gear => Badge::Gear,
            Group::Ratio => Badge::Ratio,
            Group::Cam => Badge::Cam,
            Group::Rigid => Badge::Rigid,
            Group::Removed => Badge::Removed,
        }
    }
}

/// At most this many rows in the whole-model list; search narrows it.
const MAX_ROWS: usize = 400;

/// The view's link markers: on or off, the selected part's body, and only the parts close by.
pub fn view_bar(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    let on = m.links.is_some();
    // Wraps in a narrow pane.
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = theme::space::M;
        if ui
            .add(Btn::toggle("Markers", on).icon(icon::EYE).key("C"))
            .on_hover_text("A marker on every link in the view")
            .help("edit-connections")
            .clicked()
        {
            act.links_set = Some((!on).then(|| Mode { focus: m.selected, ..Default::default() }));
        }
        if let Some(inst) = m.selected {
            let body = m.links.as_ref().is_some_and(|l| l.body);
            if ui.add(Btn::toggle("Body", body).icon(icon::CUBE)).on_hover_text("Show this part's body").help("show-body").clicked() {
                act.links_set = Some(Some(Mode { focus: Some(inst), body: !body, ..Default::default() }));
            }
        }
        // Hides what is away from the focus instead of greying it, and follows the clicks.
        let close = m.links_close;
        if ui
            .add(Btn::toggle("Close parts only", close).icon(icon::FRAME))
            .on_hover_text(
                "Show only the selected part and the parts it links to (or its body, with Body); click on to walk through the model",
            )
            .help("edit-connections")
            .clicked()
        {
            act.links_close = Some(!close);
        }
    });
}

/// With the markers on: the link clicked in the view (its details and what to change), the
/// guides being picked, or the selected part's body.
pub fn link_detail(ui: &mut egui::Ui, m: &ModelView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let (Some(c), false) = (&m.model.conn, m.model.conn_busy()) else { return };
    let mech = m.model.mech.as_deref();
    let mode = m.links.as_ref();
    let part = |i: usize| c.part_of.get(i).copied().flatten();
    if mode.is_some_and(|l| l.guides.is_some()) {
        links::guides(ui, m, name, act);
    } else if let Some(p) = mode.filter(|l| l.body).and(m.selected).and_then(part) {
        crate::body_ui::section(ui, c, mech, p, name, act);
    }
    // The selected link, or two selected parts with no link between them.
    let shown = links::detail(ui, m, name, act);
    if !shown && mode.is_some() && m.selection.len() < 2 {
        kit::hint(ui, Some(icon::INFO), "Click a marker in the view for its link.");
    }
}

/// The list of links: the selected parts', or every moving link in the model, with the kinds to
/// show and a search. The view marks the links listed.
pub fn all_links(ui: &mut egui::Ui, m: &ModelView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let (Some(c), false) = (&m.model.conn, m.model.conn_busy()) else {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.weak("Finding connections…");
        });
        return;
    };
    let mech = m.model.mech.as_deref();
    let mode = m.links.as_ref();
    let part = |i: usize| c.part_of.get(i).copied().flatten();
    let sel: Vec<u32> = m.selection.iter().filter_map(|&i| part(i)).collect();
    // The list: the selected parts' links, or every moving link.
    let id = filter_id();
    let mut f: Filter = ui.data(|d| d.get_temp(id)).unwrap_or_default();
    // The links between bodies (plan body-joints, B1): every pair, or the selected parts' bodies'.
    let bodies = crate::body_links::Bodies::new(c, mech);
    let names = crate::body_links::names(c, &bodies);
    let sel_bodies: Vec<u32> = sel.iter().map(|&p| bodies.of_part(c, p)).collect();
    let mut list = crate::body_links::body_links(c, &bodies);
    if !f.all {
        list.retain(|bl| sel_bodies.iter().any(|&b| bl.has(b)));
    }
    list.sort_by_key(|bl| Group::ALL.iter().position(|&g| g == Group::of(bl.badge())));
    let showing_all = f.all;
    kit::bar(
        ui,
        "conn-scope",
        |ui| {
            if let Some(i) = kit::segmented(ui, "conn-scope-seg", &[("Selected bodies", None), ("All", None)], usize::from(f.all), false) {
                f.all = i == 1;
            }
        },
        |ui| {
            if showing_all {
                let n = list.len();
                let text = format!("{n} link{} between bodies", if n == 1 { "" } else { "s" });
                ui.label(egui::RichText::new(text).size(theme::size::LABEL).color(theme::P.text_weak));
            }
        },
    );
    let chips: Vec<kit::Chip> = Group::ALL
        .iter()
        .filter(|&&g| g != Group::Rigid)
        .map(|&g| {
            let colour = links::kind_colour(g.badge());
            let dot = if g == Group::Removed { Dot::Ring(colour) } else { Dot::Fill(colour) };
            kit::Chip::filter(g.label(), Some(dot), !f.hidden.contains(&g))
        })
        .collect();
    if let Some(i) = kit::chips(ui, "conn-kinds", &chips) {
        let g = Group::ALL.iter().copied().filter(|&g| g != Group::Rigid).nth(i).unwrap_or(Group::Removed);
        if f.hidden.contains(&g) {
            f.hidden.retain(|&x| x != g);
        } else {
            f.hidden.push(g);
        }
    }
    kit::search(ui, &mut f.search, "Search bodies or links");
    ui.data_mut(|d| d.insert_temp(id, f.clone()));
    let needle = f.search.to_lowercase();
    let selected = mode.and_then(|l| Some((l.focus?, l.menu?.target)));
    let body_name = |b: u32| crate::body_links::body_name(&bodies, &names, b, name);
    ui.add_space(theme::space::S);
    ui.spacing_mut().item_spacing.y = 1.0;
    if !f.all && sel.is_empty() {
        kit::empty(ui, icon::LINK, "Select parts to list how their bodies are linked", "Or choose All for every link between bodies.");
        return;
    }
    let (mut n, mut last, mut hidden_removed) = (0, None, false);
    for bl in &list {
        let g = Group::of(bl.badge());
        if f.hidden.contains(&g) {
            hidden_removed |= g == Group::Removed;
            continue;
        }
        let text = format!("{} ↔ {} · {}", body_name(bl.a), body_name(bl.b), crate::body_links::kinds(c, &bodies, bl, name));
        if !needle.is_empty() && !text.to_lowercase().contains(&needle) {
            continue;
        }
        if n == MAX_ROWS {
            kit::hint(ui, None, "…more: search to narrow the list.");
            break;
        }
        if last != Some(g) {
            last = Some(g);
            let count = list.iter().filter(|x| Group::of(x.badge()) == g).count().to_string();
            ui.add_space(theme::space::L);
            kit::section(ui, g.label(), Some(&count), |_| {});
        }
        let (from, l) = bl.first();
        let on = bl.links.iter().any(|(fr, x)| selected == Some((c.inst_of[*fr as usize] as usize, x.target)));
        let colour = links::kind_colour(bl.badge());
        let dot = if bl.badge() == Badge::Removed { Dot::Ring(colour) } else { Dot::Fill(colour) };
        let mut r = Row::new(&text).dot(dot).selected(on);
        if bl.edited() {
            r = r.trailing(Trailing::Tag("edited".into(), kit::Tone::Warn));
        } else if let Some(x) = ratio_of(c, from, l) {
            r = r.trailing(Trailing::Mono(x, None));
        }
        let resp = ui.add(r);
        if resp.hovered()
            && let Some(&q) = l.partners.first()
        {
            act.connection_hover = Some(crate::joint_ui::Hover { axis: l.axis, partner: c.inst_of[q as usize] as usize });
        }
        if resp.clicked() {
            select(act, m, c, from, l.target);
        }
        n += 1;
    }
    if n == 0 {
        kit::hint(
            ui,
            None,
            if !list.is_empty() {
                "Nothing matches."
            } else if f.all {
                "No moving links: every part is fixed to the frame."
            } else {
                "Not linked to another body: every part of it moves together."
            },
        );
    }
    if hidden_removed {
        ui.add_space(theme::space::L);
        kit::hint(ui, None, "Links taken away are hidden: turn on Not connected to see them.");
    }
}

/// A gear mesh's ratio seen from `from` ("1 : 3"), for the All list.
fn ratio_of(c: &kb_sim::conn_view::ConnView, from: u32, l: &Link) -> Option<String> {
    if l.badge != Badge::Gear {
        return None;
    }
    let q = *l.partners.first()?;
    let r = c
        .graph
        .meshes
        .iter()
        .find(|m| (m.a.0 == from && m.b.0 == q) || (m.a.0 == q && m.b.0 == from))
        .map(|m| if m.a.0 == from { m.ratio } else { 1.0 / m.ratio })?;
    Some(if r.abs() >= 1.0 { format!("{} : 1", links::short(r.abs())) } else { format!("1 : {}", links::short(1.0 / r.abs())) })
}

/// Selects link `target` seen from graph part `from`: markers on, the part focused (selected,
/// unless it already is), the link's details shown.
pub(crate) fn select(act: &mut UiActions, m: &ModelView, c: &kb_sim::conn_view::ConnView, from: u32, target: Target) {
    let inst = c.inst_of[from as usize] as usize;
    act.links_set = Some(Some(Mode { focus: Some(inst), ..Default::default() }));
    act.links_menu = Some(Some(Menu { target, at: egui::Pos2::ZERO }));
    let _ = m;
}
