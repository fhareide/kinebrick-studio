//! Drive mode's own undo: the poses from before each drive (a drag or a turn of a part), so
//! Ctrl+Z in Drive mode steps back through what was driven without touching the model's edits.
//! Redo puts an undone drive back; a new drive after an undo drops what could be redone.

/// Drives kept at most (the oldest go first): each holds a whole mechanism.
pub const MAX_DRIVES: usize = 64;

/// The states before each drive (`undo`), and the ones undone (`redo`).
#[derive(Debug, Clone)]
pub struct DriveHistory<T> {
    undo: Vec<T>,
    redo: Vec<T>,
}

impl<T> Default for DriveHistory<T> {
    fn default() -> Self {
        Self { undo: Vec::new(), redo: Vec::new() }
    }
}

impl<T> DriveHistory<T> {
    /// A drive was made from `before`: one step to undo, and nothing left to redo.
    pub fn push(&mut self, before: T) {
        self.redo.clear();
        self.undo.push(before);
        if self.undo.len() > MAX_DRIVES {
            self.undo.remove(0);
        }
    }

    /// Steps back one drive from `now`: the state to put back, or `None` with nothing driven.
    pub fn undo(&mut self, now: T) -> Option<T> {
        let back = self.undo.pop()?;
        self.redo.push(now);
        Some(back)
    }

    /// Puts back the drive last undone from `now`: the state to show, or `None` with nothing undone.
    pub fn redo(&mut self, now: T) -> Option<T> {
        let ahead = self.redo.pop()?;
        self.undo.push(now);
        Some(ahead)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// Forgets every drive (leaving Drive mode, an edit, a new mechanism).
    pub fn clear(&mut self) {
        self.undo.clear();
        self.redo.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn undo_steps_back_through_the_drives_and_redo_puts_them_back() {
        let mut h = DriveHistory::default();
        assert!(!h.can_undo());
        // Pose 0, driven to 1, then to 2.
        h.push(0);
        h.push(1);
        assert_eq!(h.undo(2), Some(1));
        assert_eq!(h.undo(1), Some(0));
        assert_eq!(h.undo(0), None, "nothing driven before the first drive");
        assert_eq!(h.redo(0), Some(1));
        assert_eq!(h.redo(1), Some(2));
        assert_eq!(h.redo(2), None);
    }

    #[test]
    fn a_new_drive_after_an_undo_drops_the_redo() {
        let mut h = DriveHistory::default();
        h.push(0);
        assert_eq!(h.undo(1), Some(0));
        assert!(h.can_redo());
        h.push(0);
        assert!(!h.can_redo());
        assert_eq!(h.undo(3), Some(0));
    }

    #[test]
    fn clear_forgets_both_ways_and_the_oldest_drives_go_first() {
        let mut h = DriveHistory::default();
        for i in 0..MAX_DRIVES + 5 {
            h.push(i);
        }
        let mut n = 0;
        let mut now = usize::MAX;
        while let Some(back) = h.undo(now) {
            now = back;
            n += 1;
        }
        assert_eq!((n, now), (MAX_DRIVES, 5));
        h.clear();
        assert!(!h.can_undo() && !h.can_redo());
    }
}
