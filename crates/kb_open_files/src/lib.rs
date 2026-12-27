//! Files the system asks the running app to open. Windows and Linux start the app with the file as
//! its argument. macOS sends the app a message instead (a double click in Finder, Open With, a file
//! dropped on the Dock icon), and winit 0.30 does not pass that on: [`listen`] adds the method that
//! takes it to winit's application delegate, and [`take`] gives the files that came.

use std::path::PathBuf;
use std::sync::Mutex;

static ASKED: Mutex<Vec<PathBuf>> = Mutex::new(Vec::new());

/// The files asked for since the last call.
pub fn take() -> Vec<PathBuf> {
    ASKED.lock().map(|mut a| std::mem::take(&mut *a)).unwrap_or_default()
}

/// Takes the system's requests from now on. Call it once the event loop is made and before it runs:
/// the file the app was started with comes while it starts. Does nothing except on macOS.
#[cfg(not(target_os = "macos"))]
pub fn listen() {}

#[cfg(target_os = "macos")]
pub use mac::listen;

#[cfg(target_os = "macos")]
#[allow(unsafe_code)]
mod mac {
    use objc2::runtime::{AnyClass, AnyObject, Imp, Sel};
    use objc2::{ffi, sel};
    use objc2_foundation::{NSArray, NSDictionary, NSNumber, NSURL, NSUserDefaults, ns_string};
    use std::path::PathBuf;

    extern "C-unwind" fn open_urls(_this: &AnyObject, _cmd: Sel, _app: &AnyObject, urls: &NSArray<NSURL>) {
        let files = urls.iter().filter(|u| u.isFileURL()).filter_map(|u| Some(PathBuf::from(u.path()?.to_string())));
        if let Ok(mut asked) = super::ASKED.lock() {
            asked.extend(files);
        }
    }

    pub fn listen() {
        // Else AppKit also sends every argument of a command line as a file to open.
        let no = NSNumber::new_bool(false);
        let defaults = NSDictionary::from_slices(&[ns_string!("NSTreatUnknownArgumentsAsOpen")], &[&*no as &AnyObject]);
        // SAFETY: a dictionary of a string key and a number, as registerDefaults: takes.
        unsafe { NSUserDefaults::standardUserDefaults().registerDefaults(&defaults) };

        let Some(class) = AnyClass::get(c"WinitApplicationDelegate") else {
            eprintln!("files opened from Finder won't open: winit's application delegate was not found");
            return;
        };
        // SAFETY: `open_urls` has the signature of -[NSApplicationDelegate application:openURLs:],
        // which the type string spells out (void; self, _cmd, two objects). Adding a method to a
        // registered class is allowed, and does nothing if the class has it already.
        let added = unsafe {
            let imp = std::mem::transmute::<extern "C-unwind" fn(&AnyObject, Sel, &AnyObject, &NSArray<NSURL>), Imp>(open_urls);
            ffi::class_addMethod(std::ptr::from_ref(class).cast_mut(), sel!(application:openURLs:), imp, c"v@:@@".as_ptr())
        };
        if !added.as_bool() {
            eprintln!("files opened from Finder won't open: winit handles them itself now");
        }
    }
}
