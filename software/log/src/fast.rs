use crate::{
    crc,
    record::{decode_signed, signed, GYRO},
};

pub(crate) const COUNT: u8 = 38;

pub struct Fast {
    pub date_us: u32,
    pub rpm: [u16; 4],
    pub gyro: [[f32; 3]; COUNT as usize],
}

impl Fast {
    pub(crate) fn decode(body: &[u8]) -> Self {
        Self {
            date_us: u32::from_le_bytes(body[..4].try_into().unwrap()),
            rpm: core::array::from_fn(|i| u16::from_le_bytes([body[4 + i * 2], body[5 + i * 2]])),
            gyro: core::array::from_fn(|i| {
                core::array::from_fn(|axis| {
                    let j = 12 + i * 6 + axis * 2;
                    decode_signed([body[j], body[j + 1]], GYRO)
                })
            }),
        }
    }
}

pub struct FastPage {
    pub(crate) body: [u8; 240],
    pub(crate) crc: u32,
    pub(crate) count: u8,
    next: u32,
}

impl Default for FastPage {
    fn default() -> Self {
        Self {
            body: [0; 240],
            crc: crc::START,
            count: 0,
            next: 0,
        }
    }
}

impl FastPage {
    pub fn reset(&mut self) {
        self.count = 0;
    }

    /// True when a full page is ready. A gap discards a partial page.
    pub fn push(&mut self, date_us: u32, gyro: [f32; 3], rpm: [u16; 4]) -> bool {
        self.push_with_rpm(date_us, gyro, || rpm)
    }

    pub fn push_with_rpm(
        &mut self,
        date_us: u32,
        gyro: [f32; 3],
        rpm: impl FnOnce() -> [u16; 4],
    ) -> bool {
        if self.count == COUNT || date_us != self.next {
            self.reset();
        }
        if self.count == 0 {
            self.body[..4].copy_from_slice(&date_us.to_le_bytes());
            for (dst, value) in self.body[4..12]
                .as_chunks_mut::<2>()
                .0
                .iter_mut()
                .zip(rpm())
            {
                dst.copy_from_slice(&value.to_le_bytes());
            }
            self.crc = crc::update(crc::START, &self.body[..12]);
        }
        let start = 12 + usize::from(self.count) * 6;
        let sample = &mut self.body[start..start + 6];
        for (dst, value) in sample.as_chunks_mut::<2>().0.iter_mut().zip(gyro) {
            dst.copy_from_slice(&signed(value, GYRO));
        }
        self.crc = crc::update(self.crc, sample);
        self.next = date_us.wrapping_add(500);
        self.count += 1;
        self.count == COUNT
    }
}
