//! The window in full screen, under a menu bar that stays: AppKit's title bar out of sight, and its
//! buttons in the app's top row instead.
#![allow(unsafe_code)]

use crate::{BUTTONS, shown};
use objc2::rc::Retained;
use objc2::runtime::AnyObject;
use objc2::{AnyThread, DefinedClass, MainThreadMarker, MainThreadOnly, define_class, msg_send, sel};
use objc2_app_kit::{
    NSApplication, NSAutoresizingMaskOptions, NSButton, NSColor, NSEvent, NSTrackingArea, NSTrackingAreaOptions, NSView, NSWindow,
    NSWindowButton, NSWindowStyleMask, NSWindowWillExitFullScreenNotification,
};
use objc2_foundation::{NSNotification, NSNotificationCenter, NSPoint, NSRect, NSSize};
use std::cell::{Cell, RefCell};

/// On a screen with a camera in it the window starts below the bar, so nothing is covered.
pub fn overlap() -> f32 {
    let Some(mtm) = MainThreadMarker::new() else { return 0.0 };
    let app = NSApplication::sharedApplication(mtm);
    let (true, Some(bar)) = (shown(), app.mainMenu()) else { return 0.0 };
    let windows = app.windows();
    let covered = windows.iter().filter(|w| w.styleMask().contains(NSWindowStyleMask::FullScreen)).filter_map(|w| {
        let (screen, window) = (w.screen()?.frame(), w.frame());
        Some(window.origin.y + window.size.height - (screen.origin.y + screen.size.height - bar.menuBarHeight()))
    });
    covered.fold(0.0, f64::max) as f32
}

/// The title bar is a window of its own in full screen, which AppKit makes: its contents are hidden
/// and clicks go through.
pub fn hide_title(full_screen: bool) {
    let Some(mtm) = MainThreadMarker::new() else { return };
    if !shown() {
        return;
    }
    for w in NSApplication::sharedApplication(mtm).windows() {
        // Watched windows get a longer name ("NSKVONotifying_...").
        if !w.class().name().to_bytes().ends_with(b"NSToolbarFullScreenWindow") || w.ignoresMouseEvents() == full_screen {
            continue;
        }
        // Not its opacity: AppKit sets that each time it comes down.
        if let Some(v) = w.contentView() {
            v.setHidden(full_screen);
        }
        w.setOpaque(!full_screen);
        if full_screen {
            w.setBackgroundColor(Some(&NSColor::clearColor()));
        }
        w.setIgnoresMouseEvents(full_screen);
    }
}

define_class!(
    // SAFETY: NSView has no rules that this breaks, and there is no Drop.
    #[unsafe(super(NSView))]
    #[thread_kind = MainThreadOnly]
    #[name = "KinebrickButtons"]
    #[ivars = Cell<bool>]
    struct Buttons;

    impl Buttons {
        /// The buttons ask this of what they are in: they show their signs while the pointer is at
        /// any of them.
        #[unsafe(method(_mouseInGroup:))]
        fn mouse_in_group(&self, _: *mut AnyObject) -> bool {
            self.ivars().get()
        }

        #[unsafe(method(mouseEntered:))]
        fn entered(&self, _: &NSEvent) {
            self.pointer(true);
        }

        #[unsafe(method(mouseExited:))]
        fn exited(&self, _: &NSEvent) {
            self.pointer(false);
        }

        /// The app only knows once the window is small again, and until then these would be there
        /// beside the title bar's.
        #[unsafe(method(leaving:))]
        fn leaving(&self, _: &NSNotification) {
            self.setHidden(true);
        }
    }
);

impl Buttons {
    fn pointer(&self, here: bool) {
        self.ivars().set(here);
        for v in self.subviews() {
            v.setNeedsDisplay(true);
            // They keep their picture until something of theirs changes.
            if let Ok(b) = v.downcast::<NSButton>() {
                let on = b.isEnabled();
                b.setEnabled(!on);
                b.setEnabled(on);
            }
        }
    }

    /// AppKit makes the buttons, so they look and act as in other apps (the green one has its menu of
    /// places for the window).
    fn new(mtm: MainThreadMarker, window: &NSWindow) -> Retained<Buttons> {
        let size = NSSize::new(f64::from(BUTTONS.0), f64::from(BUTTONS.1));
        let this = Buttons::alloc(mtm).set_ivars(Cell::new(false));
        // SAFETY: NSView's initializer.
        let this: Retained<Buttons> = unsafe { msg_send![super(this), initWithFrame: NSRect::new(NSPoint::ZERO, size)] };
        let style =
            NSWindowStyleMask::Titled | NSWindowStyleMask::Closable | NSWindowStyleMask::Miniaturizable | NSWindowStyleMask::Resizable;
        // A window can't be minimised from full screen.
        let kinds = [
            (NSWindowButton::CloseButton, Some(sel!(performClose:))),
            (NSWindowButton::MiniaturizeButton, None),
            (NSWindowButton::ZoomButton, Some(sel!(toggleFullScreen:))),
        ];
        for (i, (kind, action)) in kinds.into_iter().enumerate() {
            let Some(b) = NSWindow::standardWindowButton_forStyleMask(kind, style, mtm) else { continue };
            b.setAutoresizingMask(NSAutoresizingMaskOptions::empty());
            b.setFrameOrigin(NSPoint::new(3.0 + 23.0 * i as f64, ((size.height - b.frame().size.height) / 2.0).round()));
            b.setEnabled(action.is_some());
            // SAFETY: the window has both methods, and outlives its views.
            unsafe {
                b.setTarget(Some(window));
                b.setAction(action);
            }
            this.addSubview(&b);
        }
        let options =
            NSTrackingAreaOptions::MouseEnteredAndExited | NSTrackingAreaOptions::ActiveAlways | NSTrackingAreaOptions::InVisibleRect;
        // SAFETY: the view has the two methods, and owns the area.
        let area = unsafe {
            NSTrackingArea::initWithRect_options_owner_userInfo(NSTrackingArea::alloc(), this.bounds(), options, Some(&this), None)
        };
        this.addTrackingArea(&area);
        // SAFETY: the view has the method; the center drops it with the view.
        unsafe {
            NSNotificationCenter::defaultCenter().addObserver_selector_name_object(
                &this,
                sel!(leaving:),
                Some(NSWindowWillExitFullScreenNotification),
                Some(window),
            );
        }
        this
    }
}

thread_local!(static SHOWN_BUTTONS: RefCell<Option<Retained<Buttons>>> = const { RefCell::new(None) });

pub fn buttons(at: Option<(f32, f32)>) {
    let Some(mtm) = MainThreadMarker::new() else { return };
    SHOWN_BUTTONS.with_borrow_mut(|view| {
        let Some((x, y)) = at else {
            if let Some(v) = view.take() {
                v.removeFromSuperview();
            }
            return;
        };
        if view.is_none() {
            // The window winit made: AppKit has some of its own.
            let windows = NSApplication::sharedApplication(mtm).windows();
            let Some(w) = windows.iter().find(|w| w.class().name().to_bytes().ends_with(b"WinitWindow")) else { return };
            let Some(content) = w.contentView() else { return };
            let v = Buttons::new(mtm, &w);
            content.addSubview(&v);
            *view = Some(v);
        }
        if let Some(v) = view {
            // winit's view counts from the top.
            v.setFrameOrigin(NSPoint::new(f64::from(x), f64::from(y)));
        }
    });
}
