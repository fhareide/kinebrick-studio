//! A growable GPU buffer that meshes are appended to.

pub(crate) struct Arena {
    label: &'static str,
    usage: wgpu::BufferUsages,
    buf: wgpu::Buffer,
    cap: u64,
    len: u64,
    /// What the buffer holds, for a new device ([`Arena::move_to`]); `None`: not kept.
    data: Option<Vec<u8>>,
}

impl Arena {
    pub fn new(device: &wgpu::Device, label: &'static str, usage: wgpu::BufferUsages, cap: u64) -> Self {
        let buf = device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: cap, usage, mapped_at_creation: false });
        Self { label, usage, buf, cap, len: 0, data: Some(Vec::new()) }
    }

    /// Keeps no copy of what is in it: it goes with its device.
    pub fn keep_none(&mut self) {
        self.data = None;
    }

    pub fn buffer(&self) -> &wgpu::Buffer {
        &self.buf
    }

    pub fn len(&self) -> u64 {
        self.len
    }

    /// Appends `data` (length a multiple of 4) and returns its byte offset. Grows by doubling,
    /// copying the old contents on the GPU.
    pub fn push(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, enc: &mut wgpu::CommandEncoder, data: &[u8]) -> u64 {
        let off = self.len;
        if data.is_empty() {
            return off;
        }
        let need = off + data.len() as u64;
        if need > self.cap {
            let mut cap = self.cap.max(1024);
            while cap < need {
                cap *= 2;
            }
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(self.label),
                size: cap,
                usage: self.usage,
                mapped_at_creation: false,
            });
            enc.copy_buffer_to_buffer(&self.buf, 0, &buf, 0, off);
            // The copy must land before the new data is written into the new buffer.
            queue.submit([std::mem::replace(enc, device.create_command_encoder(&Default::default())).finish()]);
            self.buf = buf;
            self.cap = cap;
        }
        queue.write_buffer(&self.buf, off, data);
        if let Some(d) = &mut self.data {
            d.extend_from_slice(data);
        }
        self.len = need;
        off
    }

    /// Writes `data` over what is at `off`.
    pub fn write(&mut self, queue: &wgpu::Queue, off: u64, data: &[u8]) {
        if !data.is_empty() {
            queue.write_buffer(&self.buf, off, data);
            if let Some(d) = &mut self.data {
                d[off as usize..][..data.len()].copy_from_slice(data);
            }
        }
    }

    /// The same contents in a buffer of another device.
    pub fn move_to(&mut self, device: &wgpu::Device, queue: &wgpu::Queue) {
        self.buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(self.label),
            size: self.cap,
            usage: self.usage,
            mapped_at_creation: false,
        });
        // In pieces: each goes through a buffer of its own size.
        for (i, piece) in self.data.iter().flat_map(|d| d.chunks(64 << 20)).enumerate() {
            queue.write_buffer(&self.buf, (i as u64) << 26, piece);
        }
    }
}
