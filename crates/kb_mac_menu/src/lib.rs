//! The app's menus in the Mac's own menu bar at the top of the screen, where the window then has
//! none. The app hands over its menus each frame ([`set`]); one is filled when it opens, and what is
//! chosen waits for the app's next frame ([`take`]). The bar stays there in full screen, and the
//! window's title bar gives way to the app's top row ([`hide_title`], [`buttons`]). Everything here
//! belongs to the main thread. Does nothing except on macOS.

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::rc::Rc;

/// A menu's name and what is in it.
pub type Menu = (&'static str, Vec<Entry>);

#[derive(Debug, Clone)]
pub enum Entry {
    Item(Item),
    Line,
    /// A small title over the entries below it.
    Head(String),
    Sub {
        label: String,
        enabled: bool,
        entries: Vec<Entry>,
    },
}

#[derive(Debug, Clone)]
pub struct Item {
    /// What [`take`] gives when it is chosen.
    pub pick: Rc<dyn Any>,
    pub label: String,
    pub key: Option<Key>,
    pub enabled: bool,
    pub checked: bool,
    /// Shown while the pointer rests on it.
    pub tip: Option<String>,
}

/// The key shown beside an item. It is only shown: the app reads its keys itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Key {
    /// The character AppKit names the key by: lower case, or one of its own for F1 and the like.
    pub key: char,
    pub cmd: bool,
    pub shift: bool,
    pub alt: bool,
}

thread_local! {
    static SHOWN: Cell<bool> = const { Cell::new(false) };
    static MENUS: RefCell<Vec<Menu>> = const { RefCell::new(Vec::new()) };
    static PICKED: RefCell<Vec<Rc<dyn Any>>> = const { RefCell::new(Vec::new()) };
}

/// Whether the menus are in the system's bar.
pub fn shown() -> bool {
    SHOWN.get()
}

/// The menus as they are now, by the names given to [`install`].
pub fn set(menus: Vec<Menu>) {
    MENUS.set(menus);
}

/// What was chosen since the last call.
pub fn take() -> Vec<Rc<dyn Any>> {
    PICKED.take()
}

/// Puts menus of these names in the bar, after the app's own, whose entries (About, Hide, Quit) then
/// call it `app`. Call it once the app runs.
#[cfg(not(target_os = "macos"))]
pub fn install(_app: &str, _names: &[&'static str]) {}

#[cfg(target_os = "macos")]
pub use mac::install;

/// The room the window's buttons take in full screen, in points.
pub const BUTTONS: (f32, f32) = (80.0, 16.0);

/// In full screen, keeps the window's title bar out of sight: it would come down below the menu bar
/// and cover the window's top row. Call it each frame, and once after full screen with `false`.
#[cfg(not(target_os = "macos"))]
pub fn hide_title(_full_screen: bool) {}

/// Shows the window's close, minimise and full screen buttons with their top left corner there, in
/// points from the window's own, or takes them away.
#[cfg(not(target_os = "macos"))]
pub fn buttons(_at: Option<(f32, f32)>) {}

/// How much of the window's top the menu bar covers in full screen, in points.
#[cfg(not(target_os = "macos"))]
pub fn overlap() -> f32 {
    0.0
}

#[cfg(target_os = "macos")]
mod window;
#[cfg(target_os = "macos")]
pub use window::{buttons, hide_title, overlap};

#[cfg(target_os = "macos")]
#[allow(unsafe_code)]
mod mac {
    use super::{Entry, Item, Key, MENUS, PICKED, SHOWN, shown};
    use objc2::rc::Retained;
    use objc2::runtime::{AnyObject, NSObject, NSObjectProtocol, ProtocolObject, Sel};
    use objc2::{DefinedClass, Encode, Encoding, MainThreadMarker, MainThreadOnly, define_class, msg_send, sel};
    use objc2_app_kit::{
        NSApplication, NSControlStateValueOff, NSControlStateValueOn, NSEvent, NSEventModifierFlags, NSMenu, NSMenuDelegate, NSMenuItem,
    };
    use objc2_foundation::{NSDictionary, NSNumber, NSProcessInfo, NSString, NSUserDefaults, ns_string};
    use std::any::Any;
    use std::cell::{OnceCell, RefCell};
    use std::rc::Rc;

    /// A menu in the bar.
    struct Shown {
        menu: Retained<NSMenu>,
        name: &'static str,
        /// What its items (and its submenus') do, as they were when it opened.
        picks: Vec<Rc<dyn Any>>,
    }

    /// Where AppKit wants a selector put (`SEL *`).
    #[repr(transparent)]
    struct SelOut(#[allow(dead_code)] *mut Sel);

    // SAFETY: a pointer to a selector, with nothing else in it.
    unsafe impl Encode for SelOut {
        const ENCODING: Encoding = Encoding::Pointer(&Encoding::Sel);
    }

    define_class!(
        // SAFETY: NSObject has no rules for its subclasses, and there is no Drop.
        #[unsafe(super(NSObject))]
        #[thread_kind = MainThreadOnly]
        #[name = "KinebrickMenus"]
        #[ivars = RefCell<Vec<Shown>>]
        struct Delegate;

        unsafe impl NSObjectProtocol for Delegate {}

        unsafe impl NSMenuDelegate for Delegate {
            #[unsafe(method(menuNeedsUpdate:))]
            fn needs_update(&self, menu: &NSMenu) {
                self.fill(menu);
            }

            /// The app reads its keys itself (they depend on where the keyboard is), so no item
            /// takes one.
            #[unsafe(method(menuHasKeyEquivalent:forEvent:target:action:))]
            fn has_key(&self, _: &NSMenu, _: &NSEvent, _: *mut *mut AnyObject, _: SelOut) -> bool {
                false
            }
        }

        impl Delegate {
            #[unsafe(method(pick:))]
            fn pick(&self, item: &NSMenuItem) {
                let tag = item.tag() as usize;
                let pick = self.ivars().borrow().get(tag >> 16).and_then(|m| m.picks.get(tag & 0xffff)).cloned();
                PICKED.with_borrow_mut(|p| p.extend(pick));
            }
        }
    );

    impl Delegate {
        /// Fills a menu of the bar with what is in it now. A submenu is filled with the menu it is in.
        fn fill(&self, menu: &NSMenu) {
            let found = self.ivars().borrow().iter().enumerate().find(|(_, m)| std::ptr::eq(&*m.menu, menu)).map(|(n, m)| (n, m.name));
            let Some((n, name)) = found else { return };
            let entries = MENUS.with_borrow(|m| m.iter().find(|m| m.0 == name).map(|m| m.1.clone())).unwrap_or_default();
            menu.removeAllItems();
            let mut picks = Vec::new();
            self.add(menu, &entries, n, &mut picks);
            self.ivars().borrow_mut()[n].picks = picks;
        }

        fn add(&self, menu: &NSMenu, entries: &[Entry], n: usize, picks: &mut Vec<Rc<dyn Any>>) {
            let mtm = self.mtm();
            for e in entries {
                match e {
                    Entry::Line => menu.addItem(&NSMenuItem::separatorItem(mtm)),
                    Entry::Head(title) => {
                        let row = row(mtm, title, None, "");
                        row.setEnabled(false);
                        menu.addItem(&row);
                    }
                    Entry::Sub { label, enabled, entries } => {
                        let sub = self.menu(label);
                        self.add(&sub, entries, n, picks);
                        let row = row(mtm, label, None, "");
                        row.setSubmenu(Some(&sub));
                        row.setEnabled(*enabled);
                        menu.addItem(&row);
                    }
                    Entry::Item(i) => {
                        menu.addItem(&self.item(i, n << 16 | picks.len()));
                        picks.push(i.pick.clone());
                    }
                }
            }
        }

        fn item(&self, i: &Item, tag: usize) -> Retained<NSMenuItem> {
            let key = i.key.map(|k| k.key.to_string()).unwrap_or_default();
            let row = row(self.mtm(), &i.label, Some(sel!(pick:)), &key);
            row.setKeyEquivalentModifierMask(i.key.map_or(NSEventModifierFlags::empty(), mask));
            // SAFETY: the delegate has `pick:` and is never freed.
            unsafe { row.setTarget(Some(self)) };
            row.setTag(tag as isize);
            row.setEnabled(i.enabled);
            row.setState(if i.checked { NSControlStateValueOn } else { NSControlStateValueOff });
            row.setToolTip(i.tip.as_deref().map(NSString::from_str).as_deref());
            row
        }

        fn menu(&self, name: &str) -> Retained<NSMenu> {
            let menu = NSMenu::initWithTitle(NSMenu::alloc(self.mtm()), &NSString::from_str(name));
            menu.setAutoenablesItems(false);
            menu.setDelegate(Some(ProtocolObject::from_ref(self)));
            menu
        }
    }

    fn row(mtm: MainThreadMarker, title: &str, action: Option<Sel>, key: &str) -> Retained<NSMenuItem> {
        let (title, key) = (NSString::from_str(title), NSString::from_str(key));
        // SAFETY: the actions given are methods taking one object.
        unsafe { NSMenuItem::initWithTitle_action_keyEquivalent(NSMenuItem::alloc(mtm), &title, action, &key) }
    }

    fn mask(k: Key) -> NSEventModifierFlags {
        [(k.cmd, NSEventModifierFlags::Command), (k.shift, NSEventModifierFlags::Shift), (k.alt, NSEventModifierFlags::Option)]
            .into_iter()
            .filter(|(on, _)| *on)
            .fold(NSEventModifierFlags::empty(), |all, (_, f)| all | f)
    }

    thread_local! {
        static DELEGATE: OnceCell<Retained<Delegate>> = const { OnceCell::new() };
    }

    /// winit names the app by its program file there.
    fn rename(bar: &NSMenu, name: &str) {
        let Some(menu) = bar.itemAtIndex(0).and_then(|i| i.submenu()) else { return };
        let file = NSProcessInfo::processInfo().processName().to_string();
        for i in menu.itemArray() {
            i.setTitle(&NSString::from_str(&i.title().to_string().replace(&file, name)));
        }
    }

    pub fn install(app_name: &str, names: &[&'static str]) {
        let Some(mtm) = MainThreadMarker::new() else { return };
        let Some(bar) = NSApplication::sharedApplication(mtm).mainMenu() else { return };
        if shown() {
            return;
        }
        rename(&bar, app_name);
        let this = Delegate::alloc(mtm).set_ivars(RefCell::default());
        // SAFETY: NSObject's init.
        let this: Retained<Delegate> = unsafe { msg_send![super(this), init] };
        for &name in names {
            let menu = this.menu(name);
            let row = row(mtm, name, None, "");
            row.setSubmenu(Some(&menu));
            this.ivars().borrow_mut().push(Shown { menu, name, picks: Vec::new() });
            bar.addItem(&row);
        }
        keep_bar();
        DELEGATE.with(|d| _ = d.set(this));
        SHOWN.set(true);
    }

    /// Full screen normally hides the menu bar until the pointer is at the top. This is macOS's own
    /// setting for that, here for this app only. As a default it gives way to what the user chose in
    /// System Settings.
    fn keep_bar() {
        let on = NSNumber::new_bool(true);
        let defaults = NSDictionary::from_slices(&[ns_string!("AppleMenuBarVisibleInFullscreen")], &[&*on as &AnyObject]);
        // SAFETY: a dictionary of a string key and a number, as registerDefaults: takes.
        unsafe { NSUserDefaults::standardUserDefaults().registerDefaults(&defaults) };
    }
}
