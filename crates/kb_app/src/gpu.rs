//! The window's graphics device: opening it, resizing what it draws to, and what is needed to go on
//! when it is lost (the driver restarts, the computer slept, the card was taken out). wgpu then
//! makes nothing more with it, so a new device takes over, with all that was on the old one.

use egui::epaint::{ImageData, ImageDelta, textures::TexturesDelta};
use egui_winit::winit;
use kb_render::wgpu;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};
use winit::window::Window;

/// Held while work is sent to the device from another thread than the window's, and while the
/// window is set up for a new size: wgpu wants nothing sent then (it fails, and ends the app).
static TURN: Mutex<()> = Mutex::new(());

pub fn turn() -> MutexGuard<'static, ()> {
    TURN.lock().unwrap_or_else(PoisonError::into_inner)
}

/// How long between tries to open a device anew.
const RETRY: Duration = Duration::from_millis(500);

/// Why the device was lost, once it is.
type Lost = Arc<Mutex<Option<String>>>;

pub struct Gpu {
    pub surface: wgpu::Surface<'static>,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    pub config: wgpu::SurfaceConfiguration,
    pub adapter_name: String,
    /// Samples per pixel for an anti-aliased view (1 if the GPU can't).
    pub msaa: u32,
    lost: Lost,
    /// The last set-up failed: done again before the next frame.
    stale: bool,
}

/// What the window asks of its surface.
#[derive(Debug, Clone, Copy)]
pub struct Wants {
    /// As many frames as it can, not one a screen refresh.
    pub unpaced: bool,
    /// Frames are read back (screenshots, clips).
    pub read_back: bool,
}

impl Gpu {
    pub fn open(window: &Arc<Window>, display: winit::event_loop::OwnedDisplayHandle, wants: Wants) -> Result<Self, String> {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_with_display_handle_from_env(Box::new(display)));
        let surface = instance.create_surface(window.clone()).map_err(|e| format!("create surface: {e}"))?;
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            ..Default::default()
        }))
        .map_err(|e| format!("no suitable GPU adapter: {e}"))?;
        let info = adapter.get_info();
        kb_sim::crash::set_graphics(&describe(&info));
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).map_err(|e| format!("create device: {e}"))?;
        let lost = Lost::default();
        let why = lost.clone();
        device.set_device_lost_callback(move |reason, message| {
            *why.lock().unwrap_or_else(PoisonError::into_inner) = Some(format!("{reason:?}: {}", message.trim()));
        });
        // With the device lost every use of what was on it fails: that is no fault of the app's.
        let gone = lost.clone();
        device.on_uncaptured_error(Arc::new(move |e: wgpu::Error| {
            if gone.lock().unwrap_or_else(PoisonError::into_inner).is_none() {
                panic!("wgpu error: {e}\n");
            }
        }));
        let size = window.inner_size();
        let mut config = surface.get_default_config(&adapter, size.width.max(1), size.height.max(1)).ok_or("no surface config")?;
        // egui wants a non-sRGB target; our shader encodes sRGB itself.
        let caps = surface.get_capabilities(&adapter);
        if let Some(f) = caps.formats.iter().find(|f| !f.is_srgb()) {
            config.format = *f;
        }
        if wants.read_back && caps.usages.contains(wgpu::TextureUsages::COPY_SRC) {
            config.usage |= wgpu::TextureUsages::COPY_SRC;
        }
        config.present_mode = if wants.unpaced { wgpu::PresentMode::AutoNoVsync } else { wgpu::PresentMode::AutoVsync };
        let msaa = if [config.format, kb_render::DEPTH_FORMAT]
            .iter()
            .all(|f| adapter.get_texture_format_features(*f).flags.sample_count_supported(crate::MSAA))
        {
            crate::MSAA
        } else {
            1
        };
        let mut gpu = Self { surface, device, queue, config, adapter_name: info.name, msaa, lost, stale: false };
        gpu.configure()?;
        Ok(gpu)
    }

    fn configure(&mut self) -> Result<(), String> {
        let _turn = turn();
        let scope = self.device.push_error_scope(wgpu::ErrorFilter::Validation);
        self.surface.configure(&self.device, &self.config);
        let failed = pollster::block_on(scope.pop());
        self.stale = failed.is_some();
        match (failed, self.why_lost()) {
            (Some(e), _) => Err(e.to_string()),
            (None, Some(why)) => Err(why),
            (None, None) => Ok(()),
        }
    }

    /// Sets the window up again: it has a new size, or its surface ran out. A failure is no end: it
    /// is tried again before the next frame ([`Gpu::ready`]).
    pub fn set_up(&mut self) {
        if let Err(e) = self.configure() {
            kb_sim::stall::note(&format!("The window could not be set up: {}", e.replace('\n', " ")));
        }
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        (self.config.width, self.config.height) = (width.max(1), height.max(1));
        self.set_up();
    }

    /// The surface is as it should be (set up again if that failed).
    pub fn ready(&mut self) -> bool {
        if self.stale {
            self.set_up();
        }
        !self.stale
    }

    /// Why the device was lost, if it was.
    pub fn why_lost(&self) -> Option<String> {
        self.lost.lock().unwrap_or_else(PoisonError::into_inner).clone()
    }

    /// As [`Gpu::why_lost`], after asking the device for something: a card that went while nothing
    /// was drawn (the computer slept) says so only then.
    pub fn check(&self) -> Option<String> {
        drop(self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("still there"),
            size: 4,
            usage: wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        }));
        let _ = self.device.poll(wgpu::PollType::Poll);
        self.why_lost()
    }
}

/// The card, how it is driven and its driver, for a crash report.
fn describe(info: &wgpu::AdapterInfo) -> String {
    let driver = [info.driver.trim(), info.driver_info.trim()].into_iter().filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ");
    let driver = if driver.is_empty() { String::new() } else { format!(", {driver}") };
    format!("{} ({:?}{driver})", info.name, info.backend)
}

/// The window without a device, until one opens.
pub struct Waiting {
    pub window: Arc<Window>,
    pub egui_state: egui_winit::State,
    pub renderer: kb_render::Renderer,
    pub since: Instant,
    next: Instant,
}

impl Waiting {
    pub fn new(window: Arc<Window>, egui_state: egui_winit::State, renderer: kb_render::Renderer) -> Self {
        let now = Instant::now();
        Self { window, egui_state, renderer, since: now, next: now }
    }

    /// Whether to try now; else a little time passes.
    pub fn due(&mut self) -> bool {
        let now = Instant::now();
        if now < self.next {
            std::thread::sleep(Duration::from_millis(20));
            return false;
        }
        self.next = now + RETRY;
        true
    }
}

/// egui's textures as they stand. egui sends each once (its letters, the palette's pictures), so a
/// new device gets them from here.
#[derive(Default)]
pub struct Textures(HashMap<egui::TextureId, ImageDelta>);

impl Textures {
    /// Takes in what a frame sets and frees.
    pub fn note(&mut self, delta: &TexturesDelta) {
        for (id, deltas) in &delta.set {
            for d in deltas {
                self.set(*id, d);
            }
        }
        for id in &delta.free {
            self.0.remove(id);
        }
    }

    fn set(&mut self, id: egui::TextureId, d: &ImageDelta) {
        let Some([x, y]) = d.pos else {
            self.0.insert(id, d.clone());
            return;
        };
        let Some(ImageDelta { image: ImageData::Color(whole), .. }) = self.0.get_mut(&id) else { return };
        let ImageData::Color(part) = &d.image;
        let ([w, h], [pw, ph]) = (whole.size, part.size);
        if x + pw > w || y + ph > h {
            return;
        }
        let whole = Arc::make_mut(whole);
        for row in 0..ph {
            whole.pixels[(y + row) * w + x..][..pw].copy_from_slice(&part.pixels[row * pw..][..pw]);
        }
    }

    pub fn send(&self, to: &mut egui_wgpu::Renderer, device: &wgpu::Device, queue: &wgpu::Queue) {
        for (id, d) in &self.0 {
            to.update_texture(device, queue, *id, d);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Color32, ColorImage, TextureId, TextureOptions};

    #[test]
    fn textures_are_kept_as_they_stand() {
        let id = TextureId::Managed(1);
        let mut t = Textures::default();
        let mut d = TexturesDelta::default();
        d.push(id, ImageDelta::full(ColorImage::filled([4, 3], Color32::BLACK), TextureOptions::LINEAR));
        d.push(id, ImageDelta::partial([1, 1], ColorImage::filled([2, 2], Color32::RED), TextureOptions::LINEAR));
        t.note(&d);
        d.clear();
        let ImageData::Color(img) = &t.0[&id].image;
        let red: Vec<usize> = (0..12).filter(|&i| img.pixels[i] == Color32::RED).collect();
        assert_eq!((red, t.0[&id].pos), (vec![5, 6, 9, 10], None), "a part of it is written into the whole");
        d.free(id);
        t.note(&d);
        d.clear();
        assert!(t.0.is_empty());
    }
}
