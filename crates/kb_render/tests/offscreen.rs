//! Renders a tiny scene offscreen and checks colour and picking. Skips when no GPU adapter exists
//! (e.g. CI runners without a GPU).

use glam::{Mat4, Vec3};
use kb_mesh::{PartMesh, Vertex, vflags};
use kb_render::{Instance, Lod, OrbitCamera, Renderer, Viewport, wgpu};

fn device() -> Option<(wgpu::Device, wgpu::Queue)> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
    let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default())).ok()?;
    pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).ok()
}

/// A 40×40 LDU square in the XY plane at z = 0, facing +Z, in the instance colour.
fn square() -> PartMesh {
    let v = |x: f32, y: f32| Vertex { pos: [x, y, 0.0], normal: [0.0, 0.0, 1.0], color: 0, flags: vflags::INHERIT_MAIN };
    let mut m = PartMesh {
        vertices: vec![v(-20.0, -20.0), v(20.0, -20.0), v(20.0, 20.0), v(-20.0, 20.0)],
        // CCW as seen from +Z in a right-handed frame.
        indices: vec![0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2],
        ..Default::default()
    };
    m.sphere = ([0.0; 3], 28.3);
    m
}

#[test]
fn renders_and_picks() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    render_and_pick(&device, &queue, 1);
    render_and_pick(&device, &queue, 4);
}

#[test]
fn transparent_parts_are_picked() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    // Trans-clear and the like blend in the scene pass; a click must still find them.
    for samples in [1, 4] {
        let mut r = Renderer::new(&device, &queue, wgpu::TextureFormat::Rgba8Unorm);
        r.settings.samples = samples;
        let slot = r.create_slot();
        r.set_slot_lod(slot, Lod::Normal, &square());
        let clear = u32::from_le_bytes([252, 252, 252, 128]);
        r.set_instances(&[Instance { slot, model: Mat4::IDENTITY, color: clear, edge: 0xFF000000, pick: 9, flags: 0 }]);
        assert_eq!(pick_centre(&device, &queue, &mut r), Some(9), "{samples} samples");
    }
}

#[test]
fn a_renderer_goes_on_with_another_device() {
    let (Some((device, queue)), Some((device2, queue2))) = (device(), device()) else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut r = Renderer::new(&device, &queue, format);
    let (still, bent) = (r.create_slot(), r.create_slot());
    // Small enough to miss the middle, and grown over it in place.
    let mut small = square();
    small.vertices.iter_mut().for_each(|v| v.pos[0] = 30.0 + v.pos[0] * 0.1);
    r.set_slot_lod(still, Lod::Normal, &small);
    r.set_slot_lod(bent, Lod::Normal, &small);
    r.set_dynamic(bent, &small);
    r.set_dynamic(bent, &square());
    let inst = |slot, pick| Instance { slot, model: Mat4::IDENTITY, color: 0xFF2040C0, edge: 0xFF000000, pick, flags: 0 };
    r.set_instances(&[inst(still, 3), inst(bent, 8)]);
    r.set_debug_lines(&[(Vec3::ZERO, Vec3::X * 10.0, 0xFFFFFFFF)]);
    assert_eq!(pick_centre(&device, &queue, &mut r), Some(8));
    let bytes = r.mesh_bytes();
    device.destroy();
    r.move_to(&device2, &queue2, format);
    assert_eq!((r.mesh_bytes(), r.instance_count()), (bytes, 2));
    assert_eq!(pick_centre(&device2, &queue2, &mut r), Some(8), "the shape as it was bent");
    r.end_dynamic(bent);
    assert_eq!(pick_centre(&device2, &queue2, &mut r), Some(0), "its own mesh came along");
    // More goes on top of what was there.
    let slot = r.create_slot();
    r.set_slot_lod(slot, Lod::Normal, &square());
    r.set_instances(&[inst(still, 3), inst(slot, 5)]);
    assert_eq!(pick_centre(&device2, &queue2, &mut r), Some(5));
}

/// Renders `r` into a small target and returns the pick id under its centre.
fn pick_centre(device: &wgpu::Device, queue: &wgpu::Queue, r: &mut Renderer) -> Option<u32> {
    let size = 64u32;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    let view = tex.create_view(&Default::default());
    let cam = OrbitCamera { target: Vec3::ZERO, yaw: 0.0, pitch: 0.0, distance: 100.0, ..Default::default() };
    r.request_pick(size / 2, size / 2);
    let mut enc = device.create_command_encoder(&Default::default());
    r.render(&mut enc, &view, (size, size), Viewport { x: 0.0, y: 0.0, w: size as f32, h: size as f32 }, &cam);
    queue.submit([enc.finish()]);
    r.after_submit();
    for _ in 0..100 {
        if let Some(p) = r.take_pick() {
            return Some(p);
        }
        device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
    }
    None
}

fn render_and_pick(device: &wgpu::Device, queue: &wgpu::Queue, samples: u32) {
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut r = Renderer::new(device, queue, format);
    r.settings.samples = samples;
    let slot = r.create_slot();
    r.set_slot_lod(slot, Lod::Normal, &square());
    let red = u32::from_le_bytes([200, 20, 10, 255]);
    r.set_instances(&[Instance { slot, model: Mat4::IDENTITY, color: red, edge: 0xFF000000, pick: 7, flags: 0 }]);

    let size = 64u32;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = tex.create_view(&Default::default());
    let cam = OrbitCamera { target: Vec3::ZERO, yaw: 0.0, pitch: 0.0, distance: 100.0, ..Default::default() };
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(256 * size),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });

    r.request_pick(size / 2, size / 2);
    let mut enc = device.create_command_encoder(&Default::default());
    r.render(&mut enc, &view, (size, size), Viewport { x: 0.0, y: 0.0, w: size as f32, h: size as f32 }, &cam);
    enc.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
        wgpu::TexelCopyBufferInfo {
            buffer: &readback,
            layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: Some(size) },
        },
        wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
    );
    queue.submit([enc.finish()]);
    r.after_submit();
    readback.map_async(wgpu::MapMode::Read, .., |_| {});
    device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();

    let px = |x: u32, y: u32| {
        let data = readback.get_mapped_range(..).unwrap();
        let o = (y * 256 + x * 4) as usize;
        [data[o], data[o + 1], data[o + 2], data[o + 3]]
    };
    let centre = px(size / 2, size / 2);
    let corner = px(1, 1);
    assert!(centre[0] > 120 && centre[1] < 90 && centre[2] < 90, "centre is lit red: {centre:?}");
    assert!(corner[0] < 80, "corner is background: {corner:?}");

    let mut pick = None;
    for _ in 0..100 {
        if let Some(p) = r.take_pick() {
            pick = Some(p);
            break;
        }
        device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
    }
    assert_eq!(pick, Some(7));
    let s = r.stats();
    assert_eq!((s.visible, s.triangles), (1, 4));
}

/// Renders the square with `flags` and returns the image's pixels (RGBA rows of `size`).
fn render_square(device: &wgpu::Device, queue: &wgpu::Queue, flags: u32, size: u32) -> Vec<[u8; 4]> {
    render_turned(device, queue, flags, size, Mat4::IDENTITY, 1)
}

fn render_turned(device: &wgpu::Device, queue: &wgpu::Queue, flags: u32, size: u32, model: Mat4, samples: u32) -> Vec<[u8; 4]> {
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut r = Renderer::new(device, queue, format);
    r.settings.samples = samples;
    let slot = r.create_slot();
    r.set_slot_lod(slot, Lod::Normal, &square());
    let red = u32::from_le_bytes([200, 20, 10, 255]);
    r.set_instances(&[Instance { slot, model, color: red, edge: 0xFF000000, pick: 7, flags }]);
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = tex.create_view(&Default::default());
    let cam = OrbitCamera { target: Vec3::ZERO, yaw: 0.0, pitch: 0.0, distance: 100.0, ..Default::default() };
    let row = (size * 4).div_ceil(256) * 256;
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(row * size),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut enc = device.create_command_encoder(&Default::default());
    r.render(&mut enc, &view, (size, size), Viewport { x: 0.0, y: 0.0, w: size as f32, h: size as f32 }, &cam);
    enc.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
        wgpu::TexelCopyBufferInfo {
            buffer: &readback,
            layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(size) },
        },
        wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
    );
    queue.submit([enc.finish()]);
    r.after_submit();
    readback.map_async(wgpu::MapMode::Read, .., |_| {});
    device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
    let data = readback.get_mapped_range(..).unwrap();
    (0..size * size)
        .map(|i| {
            let o = ((i / size) * row + (i % size) * 4) as usize;
            [data[o], data[o + 1], data[o + 2], data[o + 3]]
        })
        .collect()
}

#[test]
fn outlined_parts_get_a_line_round_their_silhouette() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    let size = 64u32;
    let plain = render_square(&device, &queue, 0, size);
    let lined = render_square(&device, &queue, kb_render::INST_OUTLINE, size);
    let at = |img: &[[u8; 4]], x: u32, y: u32| img[(y * size + x) as usize];
    let orange = |p: [u8; 4]| p[0] > 200 && (100..200).contains(&p[1]) && p[2] < 60;
    // Along the middle row: the square's first lit pixel, and the line round it.
    let y = size / 2;
    let edge = (0..size).find(|&x| at(&plain, x, y) != at(&plain, 0, y)).expect("the square is drawn");
    assert!(orange(at(&lined, edge, y)) && orange(at(&lined, edge - 1, y)), "{:?} {:?}", at(&lined, edge - 1, y), at(&lined, edge, y));
    assert_eq!(at(&lined, size / 2, y), at(&plain, size / 2, y), "the inside stays as it was");
    assert_eq!(at(&lined, 1, 1), at(&plain, 1, 1), "the background away from it too");
    assert!(!plain.iter().any(|&p| orange(p)), "no line without the flag");
    let selected = render_square(&device, &queue, kb_render::INST_SELECTED, size);
    assert!(orange(at(&selected, edge - 1, y)), "selected parts are outlined too: {:?}", at(&selected, edge - 1, y));
}

#[test]
fn the_rendered_view_stays_in_its_viewport_picks_and_refines_when_still() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut r = Renderer::new(&device, &queue, format);
    let slot = r.create_slot();
    r.set_slot_lod(slot, Lod::Normal, &square());
    let red = u32::from_le_bytes([200, 20, 10, 255]);
    r.set_instances(&[Instance { slot, model: Mat4::IDENTITY, color: red, edge: 0xFF000000, pick: 7, flags: 0 }]);
    r.set_world(kb_render::EnvMap { w: 16, h: 8, pixels: vec![[0.5, 0.5, 0.5, 1.0]; 128] });
    r.settings.rendered = true;

    let size = 64u32;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = tex.create_view(&Default::default());
    let cam = OrbitCamera { target: Vec3::ZERO, yaw: 0.0, pitch: 0.0, distance: 100.0, ..Default::default() };
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(256 * size),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    // The view leaves a strip down the left for the panels.
    let vp = Viewport { x: 16.0, y: 0.0, w: 48.0, h: 64.0 };
    let frame = |r: &mut Renderer, cam: &OrbitCamera, copy: bool| {
        let mut enc = device.create_command_encoder(&Default::default());
        r.render(&mut enc, &view, (size, size), vp, cam);
        if copy {
            enc.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                wgpu::TexelCopyBufferInfo {
                    buffer: &readback,
                    layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: Some(size) },
                },
                wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
            );
        }
        queue.submit([enc.finish()]);
        r.after_submit();
    };

    r.request_pick(40, 32);
    frame(&mut r, &cam, false);
    assert!(r.refining(), "a new view still has passes to add");
    let mut pick = None;
    for _ in 0..100 {
        pick = pick.or(r.take_pick());
        device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
    }
    assert_eq!(pick, Some(7), "the part is picked through the look");
    for _ in 0..48 {
        frame(&mut r, &cam, false);
    }
    assert!(!r.refining(), "a still view stops adding passes");
    frame(&mut r, &cam, true);
    readback.map_async(wgpu::MapMode::Read, .., |_| {});
    device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
    let px = |x: u32, y: u32| {
        let data = readback.get_mapped_range(..).unwrap();
        let o = (y * 256 + x * 4) as usize;
        [data[o], data[o + 1], data[o + 2], data[o + 3]]
    };
    let (centre, strip) = (px(40, 32), px(4, 4));
    assert!(centre[0] > 2 * centre[1].max(10), "the part shows in its colour: {centre:?}");
    let bg = r.settings.background.map(|c| (c * 255.0).round() as i32);
    assert!((0..3).all(|c| (i32::from(strip[c]) - bg[c]).abs() <= 2), "outside the view is background: {strip:?}");
    readback.unmap();

    let drawn = r.shadow_maps_drawn();
    assert!(drawn > 0, "the view has its shadow maps");
    frame(&mut r, &OrbitCamera { yaw: 0.3, ..cam }, false);
    assert!(r.refining(), "moving the camera starts again");
    assert_eq!(r.shadow_maps_drawn(), drawn, "the shadows belong to the model: a moving camera redraws none");
}

/// A studio's light is lumpy: a few fierce lamps in the dark, as in the real maps.
fn lumpy_world() -> kb_render::EnvMap {
    let mut seed = 12345u32;
    let pixels = (0..64 * 32)
        .map(|_| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let v = if seed >> 24 < 3 { 300.0 } else { 0.1 };
            [v, v, v, 1.0]
        })
        .collect();
    kb_render::EnvMap { w: 64, h: 32, pixels }
}

#[test]
fn the_light_holds_steady_while_a_part_moves() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut r = Renderer::new(&device, &queue, format);
    let slot = r.create_slot();
    r.set_slot_lod(slot, Lod::Normal, &square());
    r.set_world(lumpy_world());
    r.settings.rendered = true;
    // Mid-grey, where a change shows: near white the tone curve hides it.
    r.look_options.exposure = -3.0;
    let size = 64u32;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = tex.create_view(&Default::default());
    let cam = OrbitCamera { target: Vec3::ZERO, yaw: 0.6, pitch: 0.5, distance: 3000.0, ..Default::default() };
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(256 * size),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let vp = Viewport { x: 0.0, y: 0.0, w: size as f32, h: size as f32 };
    let base = Instance { slot, model: Mat4::IDENTITY, color: 0xFF80_8080, edge: 0xFF00_0000, pick: 1, flags: 0 };
    // The floor along the bottom of the picture, far from the parts: nothing lands there.
    let mut levels = Vec::new();
    for frame in 0..48 {
        // The view draws faster than a simulation steps: every other frame finds nothing new.
        let moved = Mat4::from_translation(Vec3::new(30.0 + 25.0 * ((frame / 2) as f32 * 0.4).sin(), -40.0, 10.0));
        r.set_instances(&[base, Instance { model: moved, pick: 2, ..base }]);
        let mut enc = device.create_command_encoder(&Default::default());
        r.render(&mut enc, &view, (size, size), vp, &cam);
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: Some(size) },
            },
            wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        );
        queue.submit([enc.finish()]);
        r.after_submit();
        readback.map_async(wgpu::MapMode::Read, .., |_| {});
        device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
        {
            let data = readback.get_mapped_range(..).unwrap();
            let row = (size as usize - 2) * 256;
            let sum: u32 = (0..size as usize).map(|x| u32::from(data[row + x * 4])).sum();
            levels.push(sum as f32 / size as f32);
        }
        readback.unmap();
    }
    // The first frames settle the set.
    let settled = &levels[8..];
    let (lo, hi) = settled.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
    assert!(lo > 40.0 && hi < 200.0, "the test must look at mid-grey: {lo} to {hi}");
    assert!(hi - lo <= 2.0, "the floor blinks while a part moves: {lo} to {hi} of 255");
}

#[test]
fn a_moving_part_leaves_no_trail() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut r = Renderer::new(&device, &queue, format);
    let slot = r.create_slot();
    r.set_slot_lod(slot, Lod::Normal, &square());
    r.set_world(lumpy_world());
    r.settings.rendered = true;
    r.look_options.exposure = -3.0;
    let size = 64u32;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = tex.create_view(&Default::default());
    let cam = OrbitCamera { target: Vec3::ZERO, yaw: 0.0, pitch: 0.5, distance: 300.0, ..Default::default() };
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(256 * size),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let vp = Viewport { x: 0.0, y: 0.0, w: size as f32, h: size as f32 };
    let red = u32::from_le_bytes([220, 10, 10, 255]);
    let base = Instance { slot, model: Mat4::IDENTITY, color: red, edge: 0xFF00_0000, pick: 1, flags: 0 };
    let frame = |r: &mut Renderer, part: Instance| {
        r.set_instances(&[part, Instance { model: Mat4::from_translation(Vec3::new(500.0, 0.0, -500.0)), pick: 2, ..base }]);
        let mut enc = device.create_command_encoder(&Default::default());
        r.render(&mut enc, &view, (size, size), vp, &cam);
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: Some(size) },
            },
            wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
        );
        queue.submit([enc.finish()]);
        r.after_submit();
        readback.map_async(wgpu::MapMode::Read, .., |_| {});
        device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).unwrap();
        let px = {
            let data = readback.get_mapped_range(..).unwrap();
            let o = 32 * 256 + 32 * 4;
            [data[o], data[o + 1], data[o + 2]]
        };
        readback.unmap();
        px
    };
    // A second part keeps the picture's bounds, so only the first changes anything.
    let there = Instance { model: Mat4::from_translation(Vec3::new(-500.0, 0.0, 500.0)), ..base };
    let mut on_part = [0; 3];
    for i in 0..4 {
        // A little motion, so it counts as playing.
        on_part = frame(&mut r, Instance { model: Mat4::from_translation(Vec3::new(i as f32 * 0.01, 0.0, 0.0)), ..base });
    }
    assert!(i32::from(on_part[0]) > i32::from(on_part[1]) + 20, "the test looks at the part: {on_part:?}");
    // It leaves in one step.
    let after = frame(&mut r, there);
    let mut clean = after;
    for _ in 0..50 {
        clean = frame(&mut r, there);
    }
    let left = (0..3).map(|c| (i32::from(after[c]) - i32::from(clean[c])).abs()).max().unwrap();
    assert!(left <= 6, "the part's colour stays behind it: {after:?} a frame after it left, {clean:?} once settled");
}

#[test]
fn multisampling_blends_the_edges_of_a_part() {
    let Some((device, queue)) = device() else {
        eprintln!("no GPU adapter; skipping");
        return;
    };
    let size = 64u32;
    let turned = Mat4::from_rotation_z(0.4);
    let hard = render_turned(&device, &queue, 0, size, turned, 1);
    let soft = render_turned(&device, &queue, 0, size, turned, 4);
    // The part's shading varies a little, so "between" is by the red channel: above the
    // background's, below the part's darkest pixel at one sample.
    let back = hard[0][0];
    let part = hard.iter().map(|p| p[0]).filter(|r| *r > back + 40).min().expect("the square is drawn");
    let between = |img: &[[u8; 4]]| img.iter().filter(|p| p[0] > back + 10 && p[0] + 10 < part).count();
    assert_eq!(between(&hard), 0, "one sample: every pixel is one or the other");
    assert!(between(&soft) > 20, "four samples: the edges blend ({} pixels)", between(&soft));
    // The outline is drawn from the ids of the one-sample pick pass.
    let lined = render_turned(&device, &queue, kb_render::INST_OUTLINE, size, turned, 4);
    assert!(lined.iter().any(|p| p[0] > 200 && (100..200).contains(&p[1]) && p[2] < 60), "the outline is there at four samples");
}
