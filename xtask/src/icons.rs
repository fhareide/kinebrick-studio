//! `cargo xtask icons`: scales `crates/kb_app/assets/logo/kinebrick-studio.png` (the logo, a
//! square of 1024 px) to the icons beside it: `icon-256.png` (the window icon),
//! `kinebrick-studio.ico` (built into the Windows executable) and `kinebrick-studio.icns` (the
//! macOS app bundle). Run it after changing the logo.

use resvg::tiny_skia;
use std::path::Path;

/// Windows `.ico` sizes: the shell picks the nearest for each view.
const ICO: [u32; 6] = [16, 24, 32, 48, 64, 256];
/// macOS `.icns` entries as (type, size), each holding a PNG.
const ICNS: [(&[u8; 4], u32); 7] =
    [(b"icp4", 16), (b"icp5", 32), (b"icp6", 64), (b"ic07", 128), (b"ic08", 256), (b"ic09", 512), (b"ic10", 1024)];

pub fn icons(_args: &[String]) -> Result<(), String> {
    let dir = crate::workspace_root().join("crates/kb_app/assets/logo");
    let logo = tiny_skia::Pixmap::load_png(dir.join("kinebrick-studio.png")).map_err(|e| format!("logo: {e}"))?;
    let png = |size: u32| render(&logo, size);

    write(&dir.join("icon-256.png"), &png(256)?)?;

    // ICONDIR, then one ICONDIRENTRY per image (0 in a size byte means 256), then the PNGs.
    let images: Vec<(u32, Vec<u8>)> = ICO.iter().map(|&s| png(s).map(|p| (s, p))).collect::<Result<_, _>>()?;
    let mut ico = vec![0, 0, 1, 0];
    ico.extend_from_slice(&(images.len() as u16).to_le_bytes());
    let mut offset = 6 + 16 * images.len() as u32;
    for (s, p) in &images {
        let side = if *s >= 256 { 0 } else { *s as u8 };
        ico.extend_from_slice(&[side, side, 0, 0, 1, 0, 32, 0]);
        ico.extend_from_slice(&(p.len() as u32).to_le_bytes());
        ico.extend_from_slice(&offset.to_le_bytes());
        offset += p.len() as u32;
    }
    for (_, p) in &images {
        ico.extend_from_slice(p);
    }
    write(&dir.join("kinebrick-studio.ico"), &ico)?;

    // `icns` header with the total length, then (type, length incl. 8-byte header, PNG) entries.
    let mut body = Vec::new();
    for (kind, s) in ICNS {
        let p = png(s)?;
        body.extend_from_slice(kind);
        body.extend_from_slice(&(p.len() as u32 + 8).to_be_bytes());
        body.extend_from_slice(&p);
    }
    let mut icns = b"icns".to_vec();
    icns.extend_from_slice(&(body.len() as u32 + 8).to_be_bytes());
    icns.extend_from_slice(&body);
    write(&dir.join("kinebrick-studio.icns"), &icns)?;
    Ok(())
}

/// The logo scaled to fill a `size`×`size` square, as PNG bytes. It is halved until it is less
/// than twice the size, so the small icons average every pixel instead of skipping most.
fn render(logo: &tiny_skia::Pixmap, size: u32) -> Result<Vec<u8>, String> {
    let mut src = logo.clone();
    while src.width() >= 2 * size {
        src = scaled(&src, src.width() / 2, tiny_skia::FilterQuality::Bilinear)?;
    }
    scaled(&src, size, tiny_skia::FilterQuality::Bicubic)?.encode_png().map_err(|e| format!("png: {e}"))
}

fn scaled(src: &tiny_skia::Pixmap, size: u32, quality: tiny_skia::FilterQuality) -> Result<tiny_skia::Pixmap, String> {
    let mut out = tiny_skia::Pixmap::new(size, size).ok_or("empty icon size")?;
    let scale = size as f32 / src.width().max(src.height()) as f32;
    let paint = tiny_skia::PixmapPaint { quality, ..Default::default() };
    out.draw_pixmap(0, 0, src.as_ref(), &paint, tiny_skia::Transform::from_scale(scale, scale), None);
    Ok(out)
}

fn write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    std::fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))?;
    println!("{} ({} bytes)", path.display(), bytes.len());
    Ok(())
}
