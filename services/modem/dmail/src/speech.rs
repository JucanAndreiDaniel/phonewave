//! The speech of calls on a MediaTek modem.
//!
//! The modem carries it to the sound hardware itself, once it is told to
//! over `/dev/ccci_aud`. The messages were read out of the stock audio HAL.
//! The sound card's side is callaudio's (services/audio/callaudio).

use std::fs::{File, OpenOptions};
use std::io::{ErrorKind, Read, Write};
use std::os::unix::fs::OpenOptionsExt;

pub const PORT: &str = "/dev/ccci_aud";
const CHANNEL: u32 = 5;

const SPEECH_ON: u16 = 0x2f20;
const SPEECH_OFF: u16 = 0x2f21;
/// What the modem says after its start, and the answer it wants.
const MODEM_ALIVE: u16 = 0xafa0;
const MODEM_ALIVE_ACK: u16 = 0x2fa0;

/// Marks a message with a payload.
const SYNC: u16 = 0xa2a2;
const SPEECH_INFO: u16 = 0x19;
const SPEECH_INFO_LEN: usize = 0x80;
/// The rate of the link to the sound hardware: 32 kHz, which the kernel's
/// sound card sets too.
const RATE_32K: u8 = 2;

fn log(what: impl std::fmt::Display) {
    eprintln!("dmail(at): speech: {what}");
}

/// A message that fits the header.
fn short(id: u16, param: u16) -> Vec<u8> {
    let mut m = Vec::with_capacity(16);
    m.extend(u32::MAX.to_le_bytes());
    m.extend(param.to_le_bytes());
    m.extend(id.to_le_bytes());
    m.extend(CHANNEL.to_le_bytes());
    m.extend(0u32.to_le_bytes());
    m
}

fn long(id: u16, kind: u16, data: &[u8]) -> Vec<u8> {
    let len = data.len() as u16;
    let mut m = Vec::with_capacity(22 + data.len());
    m.extend(0u32.to_le_bytes());
    m.extend(u32::from(len + 6).to_le_bytes());
    m.extend(CHANNEL.to_le_bytes());
    m.extend((len + 6).to_le_bytes());
    m.extend(id.to_le_bytes());
    m.extend(SYNC.to_le_bytes());
    m.extend(kind.to_le_bytes());
    m.extend(len.to_le_bytes());
    m.extend(data);
    m
}

/// What the modem is told about the phone's side: the handset, one
/// amplifier, its own tuning.
fn info() -> [u8; SPEECH_INFO_LEN] {
    let mut info = [0; SPEECH_INFO_LEN];
    info[2] = RATE_32K;
    // Its echo canceller and noise reduction.
    info[0x12] = 3;
    info[0x54] = 1;
    info
}

#[derive(Default)]
pub struct Speech {
    port: Option<File>,
    on: bool,
}

impl Speech {
    /// Speech for a kernel that has the port; nothing for one without.
    pub fn open() -> Self {
        let port = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
            .open(PORT);
        if let Err(e) = &port
            && e.kind() != ErrorKind::NotFound
        {
            log(format!("{PORT}: {e}"));
        }
        Self {
            port: port.ok(),
            on: false,
        }
    }

    fn send(&mut self, message: &[u8]) {
        if let Some(port) = &mut self.port
            && let Err(e) = port.write_all(message)
        {
            log(format!("{PORT}: {e}"));
        }
    }

    /// Reads what the modem has said, and answers where it wants that.
    pub fn listen(&mut self) {
        let mut buf = [0; 4096];
        loop {
            let n = match &mut self.port {
                Some(port) => port.read(&mut buf).unwrap_or(0),
                None => 0,
            };
            if n < 16 {
                return;
            }
            // Data, such as a recording: nothing here asks for any.
            if buf[..4] != u32::MAX.to_le_bytes() {
                continue;
            }
            let id = u16::from_le_bytes([buf[6], buf[7]]);
            log(format!("modem says {id:#x}"));
            if id == MODEM_ALIVE {
                self.on = false;
                self.send(&short(MODEM_ALIVE_ACK, 0));
            }
        }
    }

    /// Speech while a call wants it.
    pub fn set(&mut self, on: bool) {
        self.listen();
        if self.port.is_none() || self.on == on {
            return;
        }
        self.on = on;
        log(if on { "on" } else { "off" });
        if on {
            self.send(&long(SPEECH_ON, SPEECH_INFO, &info()));
        } else {
            self.send(&short(SPEECH_OFF, 0));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames() {
        let off = short(SPEECH_OFF, 0);
        assert_eq!(off.len(), 16);
        assert_eq!(off[4..8], [0, 0, 0x21, 0x2f]);
        let on = long(SPEECH_ON, SPEECH_INFO, &info());
        assert_eq!(on.len(), 22 + 0x80);
        assert_eq!(on[4..8], 0x86u32.to_le_bytes());
        assert_eq!(on[12..16], [0x86, 0, 0x20, 0x2f]);
        assert_eq!(on[16..22], [0xa2, 0xa2, 0x19, 0, 0x80, 0]);
        assert_eq!(on[24], 2);
    }
}
