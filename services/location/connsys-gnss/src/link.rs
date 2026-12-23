// SPDX-License-Identifier: GPL-2.0-or-later
//! The message layer of the GNSS core and its start.
//!
//! A frame is `AA F0`, a length, a type, the payload, a 16-bit sum and
//! `AA 0F`, with `AA` and `DE` escaped in between. What the core sends is
//! scrambled byte by byte, but for its acknowledgements.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::time::{Duration, Instant};

pub const EPOCH: u16 = 0xfe2c;
pub const MEASUREMENT: u16 = 0xfe29;
pub const SUBFRAME: u16 = 0xfe2b;
pub const READY: u16 = 0xfe42;
const CONFIG: u16 = 0xfe08;
const CONFIG_ACK: u16 = 0xfe31;
const BLOCK: u16 = 0xfe0c;
const BLOCK_ACK: u16 = 0xfe32;
const CONTROL: u16 = 0xfe05;

/// The configuration the stock engine sends on the MT6765. Word 11 is the
/// number of firmware blocks, word 28 the crystal in kHz less one.
const MT6765_CONFIG: [u16; 53] = [
    26, 0, 0, 451, 677, 0, 0, 0x7cc5, 0x8000, 0x8004, 123, 49, 0, 0, 5, 157, 0x3c6f, 0x8988, 1186,
    2, 220, 193, 40, 0x4a5c, 30, 0x37c5, 40, 0x4a5c, 0x658f, 7, 1, 40, 255, 128, 71, 100, 80, 216,
    80, 187, 3, 60, 111, 137, 136, 2, 251, 1, 0, 2651, 0, 1, 0x4f4e,
];

/// The firmware inside the stock engine's library: its first bytes, its
/// length and its CRC-32.
const FIRMWARE_HEAD: [u8; 16] = [
    0xfb, 0x41, 0x7b, 0xf8, 0xfb, 0x41, 0x22, 0x83, 0xfb, 0x41, 0x5e, 0x81, 0xfb, 0x41, 0x2c, 0x81,
];
const FIRMWARE_LEN: usize = 63882;
const FIRMWARE_CRC: u32 = 0x75b8_2891;
/// Blocks (from 1) the stock engine sends at half the size.
const HALF_BLOCKS: [u16; 6] = [5, 6, 7, 8, 37, 38];
const BLOCK_LEN: usize = 1400;

fn crc32(data: &[u8]) -> u32 {
    !data.iter().fold(!0u32, |crc, &b| {
        (0..8).fold(crc ^ u32::from(b), |c, _| {
            (c >> 1) ^ if c & 1 != 0 { 0xedb8_8320 } else { 0 }
        })
    })
}

/// Cuts the firmware out of the stock `libmnl.so`.
pub fn firmware(library: &Path) -> Result<Vec<u8>, String> {
    let lib = std::fs::read(library).map_err(|e| format!("{}: {e}", library.display()))?;
    lib.windows(FIRMWARE_HEAD.len())
        .enumerate()
        .filter(|(_, w)| *w == FIRMWARE_HEAD)
        .filter_map(|(at, _)| lib.get(at..at + FIRMWARE_LEN))
        .find(|fw| crc32(fw) == FIRMWARE_CRC)
        .map(<[u8]>::to_vec)
        .ok_or_else(|| format!("{}: no known firmware inside", library.display()))
}

pub struct Frame {
    pub kind: u16,
    pub data: Vec<u8>,
}

fn encode(kind: u16, payload: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(payload.len() + 6);
    body.extend(((payload.len() + 4) as u16).to_le_bytes());
    body.extend(kind.to_le_bytes());
    body.extend(payload);
    let sum = body.iter().fold(0u16, |s, &b| s.wrapping_add(b.into()));
    body.extend(sum.to_le_bytes());
    let mut out = vec![0xaa, 0xf0];
    for b in body {
        match b {
            0xaa => out.extend([0xde, 0xdf]),
            0xde => out.extend([0xde, 0xe0]),
            b => out.push(b),
        }
    }
    out.extend([0xaa, 0x0f]);
    out
}

#[derive(Default)]
struct Deframer {
    buf: Vec<u8>,
}

impl Deframer {
    fn next(&mut self) -> Option<Frame> {
        loop {
            let find = |buf: &[u8], pair: [u8; 2]| buf.windows(2).position(|w| w == pair);
            let start = match find(&self.buf, [0xaa, 0xf0]) {
                Some(i) => i,
                None => {
                    let keep = usize::from(self.buf.last() == Some(&0xaa));
                    self.buf.drain(..self.buf.len() - keep);
                    return None;
                }
            };
            self.buf.drain(..start);
            let end = 2 + find(&self.buf[2..], [0xaa, 0x0f])?;
            let mut body = Vec::with_capacity(end);
            let mut raw = self.buf[2..end].iter();
            while let Some(&b) = raw.next() {
                body.push(match b {
                    0xde => match raw.next() {
                        Some(0xdf) => 0xaa,
                        _ => 0xde,
                    },
                    b => b,
                });
            }
            self.buf.drain(..end + 2);
            if body.len() < 6 {
                continue;
            }
            let (body, sum) = body.split_at(body.len() - 2);
            let want = body.iter().fold(0u16, |s, &b| s.wrapping_add(b.into()));
            let len = u16::from_le_bytes([body[0], body[1]]) & 0xfff;
            if u16::from_le_bytes([sum[0], sum[1]]) != want || usize::from(len) != body.len() {
                continue;
            }
            let kind = u16::from_le_bytes([body[2], body[3]]);
            let plain = matches!(kind, CONFIG_ACK | BLOCK_ACK);
            let data = body[4..]
                .iter()
                .map(|&b| if plain { b } else { (b ^ 0xca).rotate_right(3) })
                .collect();
            return Some(Frame { kind, data });
        }
    }
}

pub struct Chip {
    dev: File,
    rx: Deframer,
}

impl Chip {
    /// Opens the device, which powers the core, and starts its firmware.
    pub fn start(path: &Path, firmware: &[u8]) -> Result<Self, String> {
        let dev = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_CLOEXEC)
            .open(path)
            .map_err(|e| format!("{}: {e}", path.display()))?;
        let mut chip = Self {
            dev,
            rx: Deframer::default(),
        };
        let config: Vec<u8> = MT6765_CONFIG.iter().flat_map(|w| w.to_le_bytes()).collect();
        chip.request(CONFIG, &config, CONFIG_ACK, &[], Duration::from_millis(500))?;

        let mut rest = firmware;
        for index in 1u16.. {
            if rest.is_empty() {
                break;
            }
            let len = if HALF_BLOCKS.contains(&index) {
                BLOCK_LEN / 2
            } else {
                BLOCK_LEN
            };
            let (now, later) = rest.split_at(len.min(rest.len()));
            let index = index.to_le_bytes();
            let block = [&index, now].concat();
            chip.request(BLOCK, &block, BLOCK_ACK, &index, Duration::from_secs(1))?;
            rest = later;
        }
        chip.send(CONTROL, &[0x32, 0, 0, 1, 0])?;
        chip.wait(READY, &[], Duration::from_secs(2))?;
        Ok(chip)
    }

    pub fn send(&mut self, kind: u16, payload: &[u8]) -> Result<(), String> {
        let frame = encode(kind, payload);
        self.dev
            .write_all(&frame)
            .map_err(|e| format!("writing {kind:#x}: {e}"))
    }

    /// The next frame, or none within `timeout`.
    pub fn receive(&mut self, timeout: Duration) -> Result<Option<Frame>, String> {
        let end = Instant::now() + timeout;
        loop {
            if let Some(frame) = self.rx.next() {
                return Ok(Some(frame));
            }
            let left = end.saturating_duration_since(Instant::now());
            let mut poll = libc::pollfd {
                fd: self.dev.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: one valid pollfd that lives for the call.
            let n = unsafe { libc::poll(&mut poll, 1, left.as_millis() as i32) };
            if n < 0 {
                let e = io::Error::last_os_error();
                if e.kind() == io::ErrorKind::Interrupted {
                    continue;
                }
                return Err(format!("waiting for the receiver: {e}"));
            }
            if n == 0 {
                return Ok(None);
            }
            let mut buf = [0u8; 4096];
            let n = self
                .dev
                .read(&mut buf)
                .map_err(|e| format!("reading: {e}"))?;
            if n == 0 {
                return Err("the receiver is gone".into());
            }
            self.rx.buf.extend(&buf[..n]);
        }
    }

    fn wait(&mut self, kind: u16, begin: &[u8], timeout: Duration) -> Result<(), String> {
        let end = Instant::now() + timeout;
        loop {
            match self.receive(end.saturating_duration_since(Instant::now()))? {
                Some(f) if f.kind == kind && f.data.starts_with(begin) => return Ok(()),
                Some(_) => {}
                None => return Err(format!("no {kind:#x} from the receiver")),
            }
        }
    }

    /// Sends until the answer comes: with Bluetooth in use on the same link
    /// the core can miss a message.
    fn request(
        &mut self,
        kind: u16,
        payload: &[u8],
        reply: u16,
        begin: &[u8],
        timeout: Duration,
    ) -> Result<(), String> {
        let mut last = Ok(());
        for _ in 0..4 {
            self.send(kind, payload)?;
            last = self.wait(reply, begin, timeout);
            if last.is_ok() {
                break;
            }
        }
        last
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_survive_noise_and_escapes() {
        let mut d = Deframer::default();
        d.buf.extend([1, 2, 0xaa]);
        assert!(d.next().is_none());
        d.buf.clear();
        d.buf.extend([9, 9]);
        d.buf.extend(encode(BLOCK_ACK, &[0xaa, 0xde, 5]));
        let f = d.next().unwrap();
        assert_eq!((f.kind, f.data), (BLOCK_ACK, vec![0xaa, 0xde, 5]));
        assert!(d.next().is_none());
    }

    #[test]
    fn crc() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
    }
}
