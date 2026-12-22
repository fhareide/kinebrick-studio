//! A value that knows whether it was changed (plan `sim-engine.md`, SE2c).
//!
//! While the model plays on its worker ([`crate::play_run`]) the UI holds a copy of the mechanism
//! that the worker's next copy replaces. A change made to the UI's copy in between would be lost,
//! and about thirty places make such changes. So the copy is kept in a [`Tracked`]: reading it
//! goes through `Deref`, changing it through `DerefMut`, which marks it; a new value put in its
//! place is marked from the start. [`crate::model::Model::step`] looks at the mark before taking
//! the worker's copy, and where it is set it keeps the UI's value and starts the worker again
//! from it. No place that changes the mechanism has to know about the worker.

use std::ops::{Deref, DerefMut};

/// (Not `Clone`: `clone` gives a copy of the value inside, so code that copies the mechanism reads
/// as it did when the field held one.)
#[derive(Debug)]
pub struct Tracked<T> {
    value: T,
    changed: bool,
}

impl<T> Tracked<T> {
    /// A value as the worker left it: not changed here.
    pub fn unchanged(value: T) -> Self {
        Self { value, changed: false }
    }

    /// It was borrowed to change since [`Tracked::settle`] (or is a value put in anew).
    pub fn changed(this: &Self) -> bool {
        this.changed
    }

    /// Forgets the changes so far: what is here now is what the worker starts from.
    pub fn settle(this: &mut Self) {
        this.changed = false;
    }

    /// A copy of the value inside.
    #[allow(clippy::should_implement_trait)]
    pub fn clone(&self) -> T
    where
        T: Clone,
    {
        self.value.clone()
    }

    pub fn into_inner(this: Self) -> T {
        this.value
    }
}

impl<T> From<T> for Tracked<T> {
    fn from(value: T) -> Self {
        Self { value, changed: true }
    }
}

impl<T> Deref for Tracked<T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.value
    }
}

impl<T> DerefMut for Tracked<T> {
    fn deref_mut(&mut self) -> &mut T {
        self.changed = true;
        &mut self.value
    }
}

#[cfg(test)]
mod tests {
    use super::Tracked;

    #[test]
    fn reading_leaves_it_unchanged_and_writing_marks_it() {
        let mut t = Tracked::unchanged(vec![1, 2, 3]);
        assert_eq!(t.len(), 3);
        assert_eq!(t.iter().sum::<i32>(), 6);
        // A mutable binding that is only read through does not mark it.
        let m = &mut t;
        assert_eq!(m[0], 1);
        assert!(!Tracked::changed(&t));
        t.push(4);
        assert!(Tracked::changed(&t));
        Tracked::settle(&mut t);
        assert!(!Tracked::changed(&t));
        assert!(Tracked::changed(&Tracked::from(5)), "a value put in anew counts as a change");
    }
}
