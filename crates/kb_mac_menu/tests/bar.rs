//! The menus in a real menu bar (without showing it): filled when opened, and choosing an item
//! gives its pick.

#[cfg(not(target_os = "macos"))]
fn main() {}

#[cfg(target_os = "macos")]
fn main() {
    use kb_mac_menu::{Entry, Item, Key};
    use objc2::MainThreadMarker;
    use objc2_app_kit::{NSApplication, NSEventModifierFlags, NSMenu, NSMenuDelegate, NSMenuItem};
    use objc2_foundation::{NSProcessInfo, NSString};
    use std::rc::Rc;

    let item = |label: &str, enabled, checked| {
        Entry::Item(Item {
            pick: Rc::new(label.to_string()),
            label: label.into(),
            key: Some(Key { key: 's', cmd: true, shift: true, alt: false }),
            enabled,
            checked,
            tip: Some("Why".into()),
        })
    };
    let taken = || -> Vec<String> { kb_mac_menu::take().iter().map(|p| p.downcast_ref::<String>().unwrap().clone()).collect() };

    // As AppKit does just before it shows a menu.
    let open = |menu: &NSMenu| menu.delegate().unwrap().menuNeedsUpdate(menu);

    let mtm = MainThreadMarker::new().unwrap();
    let app = NSApplication::sharedApplication(mtm);
    let bar = NSMenu::new(mtm);
    // The app's own menu, as winit makes it.
    let own = NSMenu::new(mtm);
    let quit = NSMenuItem::new(mtm);
    quit.setTitle(&NSString::from_str(&format!("Quit {}", NSProcessInfo::processInfo().processName())));
    own.addItem(&quit);
    let first = NSMenuItem::new(mtm);
    first.setSubmenu(Some(&own));
    bar.addItem(&first);
    app.setMainMenu(Some(&bar));
    kb_mac_menu::install("My App", &["File", "Edit"]);
    kb_mac_menu::install("My App", &["File", "Edit"]);
    assert!(kb_mac_menu::shown());
    assert_eq!(bar.numberOfItems(), 3, "put in once");
    assert_eq!(quit.title().to_string(), "Quit My App");

    let sub = Entry::Sub { label: "More".into(), enabled: true, entries: vec![item("Inner", true, false)] };
    let file = vec![item("Save", true, true), Entry::Line, Entry::Head("Title".into()), sub, item("Off", false, false)];
    kb_mac_menu::set(vec![("File", file), ("Edit", vec![item("Undo", true, false)])]);
    let menu = bar.itemAtIndex(1).unwrap().submenu().unwrap();
    open(&menu);
    assert_eq!(menu.numberOfItems(), 5);
    let save = menu.itemAtIndex(0).unwrap();
    assert_eq!((save.title().to_string(), save.isEnabled(), save.state()), ("Save".into(), true, 1));
    assert_eq!(save.keyEquivalent().to_string(), "s");
    assert_eq!(save.keyEquivalentModifierMask(), NSEventModifierFlags::Command | NSEventModifierFlags::Shift);
    assert!(menu.itemAtIndex(1).unwrap().isSeparatorItem());
    assert!(!menu.itemAtIndex(2).unwrap().isEnabled() && !menu.itemAtIndex(4).unwrap().isEnabled());

    // What is chosen is what the menu showed, even if the app's menus have changed since.
    kb_mac_menu::set(vec![("File", vec![])]);
    menu.itemAtIndex(3).unwrap().submenu().unwrap().performActionForItemAtIndex(0);
    menu.performActionForItemAtIndex(0);
    assert_eq!(taken(), ["Inner", "Save"]);
    assert!(taken().is_empty());

    // Opened again, it has what the app has now.
    open(&menu);
    assert_eq!(menu.numberOfItems(), 0);
    println!("menu bar: ok");
}
