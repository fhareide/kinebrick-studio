//! A growable GPU buffer that meshes are appended to.

pub(crate) struct Arena {
    label: &'static str,
    usage: wgpu::BufferUsages,
    buf: wgpu::Buffer,
    cap: u64,
    len: u64,
}

impl Arena {
    pub fn new(device: &wgpu::Device, label: &'static str, usage: wgpu::BufferUsages, cap: u64) -> Self {
        let buf = device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: cap, usage, mapped_at_creation: false });
        Self { label, usage, buf, cap, len: 0 }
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
        let need = self.len + data.len() as u64;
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
            enc.copy_buffer_to_buffer(&self.buf, 0, &buf, 0, self.len);
            // The copy must land before the new data is written into the new buffer.
            queue.submit([std::mem::replace(enc, device.create_command_encoder(&Default::default())).finish()]);
            self.buf = buf;
            self.cap = cap;
        }
        queue.write_buffer(&self.buf, off, data);
        self.len = need;
        off
    }
}
