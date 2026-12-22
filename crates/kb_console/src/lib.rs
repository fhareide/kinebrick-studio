//! Release builds of the app use the Windows GUI subsystem, so starting them from the Start menu
//! or Explorer opens no console window. Started from a terminal, they then have no console
//! either: [`attach_parent`] attaches to the terminal's console, so `println!`/`eprintln!` (the
//! headless modes' output, warnings) still show there. Output redirected to a file or pipe is
//! left alone.

/// Attaches to the parent process's console when stdout and stderr have none (a GUI-subsystem
/// process started from a terminal). Does nothing elsewhere, or when there is no parent console.
#[cfg(windows)]
#[allow(unsafe_code)]
pub fn attach_parent() {
    use windows_sys::Win32::System::Console::{ATTACH_PARENT_PROCESS, AttachConsole, GetStdHandle, STD_ERROR_HANDLE, STD_OUTPUT_HANDLE};
    // SAFETY: plain Win32 calls with constant arguments; no pointers are passed or kept.
    unsafe {
        let none = |h: windows_sys::Win32::Foundation::HANDLE| h.is_null() || h as isize == -1;
        if none(GetStdHandle(STD_OUTPUT_HANDLE)) && none(GetStdHandle(STD_ERROR_HANDLE)) {
            AttachConsole(ATTACH_PARENT_PROCESS);
        }
    }
}

/// Elsewhere a GUI app keeps the terminal's stdout and stderr as they are.
#[cfg(not(windows))]
pub fn attach_parent() {}
