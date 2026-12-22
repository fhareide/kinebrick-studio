//! One mode at a time. Drive mode, the Connect tool, Edit connections, and the sessions that put
//! in or edit something (a chain, a band, a hose, a pivot turn, a hose's points, Make cam's pick)
//! each take the view's clicks and keys. Entering one leaves the others first, as Esc would: an
//! unfinished chain, band or hose is dropped, a pivot turn put back.
//!
//! The app finds the mode a frame's actions enter (`main::entering_mode`), asks [`Active::leaving`]
//! what to end for it, and ends those (`main::leave_modes`) before the new mode starts: the one
//! path every way in goes through (toolbar, keys, menus, double-clicks, scripted runs).

use crate::gizmo::Tool;
use crate::view::ModelView;

/// A mode that takes the view's clicks and keys.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Drags turn parts (`D`).
    Drive,
    /// A Build tool: Select, Move, Rotate, Swing, or Connect (only Connect is a mode of its own;
    /// the others are what clicks do when no mode is on).
    Tool(Tool),
    /// Edit connections (`C`).
    Links,
    /// *Wrap with chain*, *Edit chain*, *Repeat along chain*.
    Chain,
    /// *Add band*, *Edit band*.
    Band,
    /// *Flexible axle* or *Hose* being bent in.
    Curve,
    /// *Edit hose* / *Edit tube*: a flexible part's points.
    PointEdit,
    /// *Turn on pivot*.
    Pivot,
    /// **Make cam**: the driver picked (or asked for), waiting for what it pushes.
    Cam,
}

/// The modes on now.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Active {
    pub drive: bool,
    pub connect_tool: bool,
    pub links: bool,
    pub chain: bool,
    pub band: bool,
    pub curve: bool,
    pub point_edit: bool,
    pub pivot: bool,
    pub cam: bool,
}

impl Active {
    /// What is on in the app: Drive mode and the tool are the app's, the rest the view's.
    pub fn of(drive: bool, tool: Tool, m: Option<&ModelView>) -> Self {
        let mut a = Self { drive, connect_tool: tool == Tool::Connect, ..Self::default() };
        if let Some(m) = m {
            a.links = m.links.is_some();
            a.chain = m.chain.is_some();
            a.band = m.band.is_some();
            a.curve = m.curve.is_some();
            a.point_edit = m.point_edit.is_some();
            a.pivot = m.pivot.is_some();
            a.cam = !m.cam_driver.is_empty() || m.cam_prompt;
        }
        a
    }

    /// The modes to leave before `entering` starts: every one on but itself. Choosing any tool
    /// replaces the Connect tool (and entering a mode puts the Select tool back in its place).
    pub fn leaving(&self, entering: Mode) -> Vec<Mode> {
        let on = [
            (self.drive, Mode::Drive),
            (self.connect_tool, Mode::Tool(Tool::Connect)),
            (self.links, Mode::Links),
            (self.chain, Mode::Chain),
            (self.band, Mode::Band),
            (self.curve, Mode::Curve),
            (self.point_edit, Mode::PointEdit),
            (self.pivot, Mode::Pivot),
            (self.cam, Mode::Cam),
        ];
        on.into_iter()
            .filter(|&(is_on, _)| is_on)
            .map(|(_, mode)| mode)
            .filter(|&mode| match (mode, entering) {
                // A tool chosen replaces the Connect tool anyway; the same tool again stays.
                (Mode::Tool(_), Mode::Tool(_)) => false,
                _ => mode != entering,
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tool_leaves_drive_mode_and_every_session() {
        let a = Active { drive: true, links: true, chain: true, pivot: true, cam: true, ..Active::default() };
        for t in [Tool::Select, Tool::Move, Tool::Rotate, Tool::Swing, Tool::Connect] {
            assert_eq!(a.leaving(Mode::Tool(t)), [Mode::Drive, Mode::Links, Mode::Chain, Mode::Pivot, Mode::Cam]);
        }
    }

    #[test]
    fn edit_connections_leaves_whatever_is_on() {
        let drive = Active { drive: true, ..Active::default() };
        assert_eq!(drive.leaving(Mode::Links), [Mode::Drive]);
        let connect = Active { connect_tool: true, ..Active::default() };
        assert_eq!(connect.leaving(Mode::Links), [Mode::Tool(Tool::Connect)]);
        let points = Active { point_edit: true, band: true, ..Active::default() };
        assert_eq!(points.leaving(Mode::Links), [Mode::Band, Mode::PointEdit]);
        // Already on: nothing to leave, it stays on.
        assert!(Active { links: true, ..Active::default() }.leaving(Mode::Links).is_empty());
    }

    #[test]
    fn drive_mode_leaves_the_connect_tool_and_the_sessions() {
        let a = Active { connect_tool: true, curve: true, point_edit: true, ..Active::default() };
        assert_eq!(a.leaving(Mode::Drive), [Mode::Tool(Tool::Connect), Mode::Curve, Mode::PointEdit]);
        assert!(Active::default().leaving(Mode::Drive).is_empty());
    }

    #[test]
    fn a_session_leaves_the_others_but_not_itself() {
        let a = Active { drive: true, chain: true, band: true, ..Active::default() };
        assert_eq!(a.leaving(Mode::Chain), [Mode::Drive, Mode::Band]);
        assert_eq!(a.leaving(Mode::Cam), [Mode::Drive, Mode::Chain, Mode::Band]);
    }
}
