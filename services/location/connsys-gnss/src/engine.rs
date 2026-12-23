// SPDX-License-Identifier: GPL-2.0-or-later
//! The session with the core: once a second it wants to know what to look
//! for, and tells what it hears.
//!
//! Without a position the core searches by itself from a list. With one, each
//! satellite's time of transmission and Doppler shift are predicted for it.

use std::collections::{BTreeMap, HashMap};
use std::time::Duration;

use crate::link::{self, Frame};
use crate::orbit::{C, Eph, GPS_FROM_UNIX, L1, Orbits, Subframe, Vec3, WEEK, decode, geodetic};
use crate::orbit::{dot, local};
use crate::solve::{self, Filter, Measurement};

const NEXT_EPOCH: u16 = 0xfe00;
const TIME: u16 = 0xfe01;
const AID: u16 = 0xfe02;
const LISTS: u16 = 0xfe03;
const LIMITS: u16 = 0xfe04;
const CONTROL: u16 = 0xfe05;
const CONFIG: u16 = 0xfe08;
const CRYSTAL: u16 = 0xfe10;
const SYNC: u16 = 0xfe1c;

/// The settings the stock engine sends after the start of the core.
const SETTINGS: [&[u8]; 7] = [
    &[0x0a, 0, 0, 0, 0, 0, 0, 0],
    &[0x46, 0x02, 0x00, 0x01, 0x0b, 0xee, 0xff, 0x98, 0x6e],
    &[0x36, 0, 0, 0, 0],
    &[0x2a, 0, 0, 0, 0],
    &[0x34, 0, 0, 1, 0],
    &[0x0f, 0, 0, 0xe8, 0x03],
    &[0x15, 0, 0, 2, 0],
];

/// Channels the core has for GPS.
const CHANNELS: usize = 24;
/// The Doppler shifts to try while the crystal's error is unknown, Hz.
const SWEEP: [f64; 9] = [
    0.0, 300.0, -300.0, 600.0, -600.0, 900.0, -900.0, 1200.0, -1200.0,
];
/// Epochs without a satellite after which the position is not believed.
const LOST: u32 = 40;

/// The crystal's error in Hz at L1: `offset` at a reading of the core's
/// thermometer of `AT`, and the change with each step of it.
#[derive(Clone, Copy, Debug)]
pub struct Crystal {
    pub offset: f64,
    pub slope: f64,
}

impl Crystal {
    const AT: f64 = 33_438.0;

    /// The line as three points around the temperature now.
    fn message(&self, temperature: u16) -> Vec<u8> {
        let mut out = vec![1];
        for step in [-800, 0, 800] {
            let t = i32::from(temperature) + step;
            let f = (self.offset + self.slope * (f64::from(t) - Self::AT)).round() as i32;
            out.extend((t as u16).to_le_bytes());
            out.extend(if f < 0 { [0, 0, 0xff, 0xff] } else { [0; 4] });
            out.extend((f as i16).to_le_bytes());
        }
        out
    }
}

/// One satellite, for the report.
struct Heard {
    cn0: u8,
    /// Epochs since it was heard.
    age: u32,
}

pub struct Engine {
    pub orbits: Orbits,
    pub crystal: Crystal,
    /// The GPS week the engine counts from.
    week: f64,
    /// Seconds the system's clock is behind the satellites.
    clock_error: f64,
    /// Times a satellite gave: its error, the satellite, when.
    times: Vec<(f64, u8, f64)>,
    temperature: u16,
    epochs: u32,
    /// The last epoch: the core's milliseconds, GPS time.
    last: Option<(u32, f64)>,
    now: Vec<Measurement>,
    heard: BTreeMap<u8, Heard>,
    started: Vec<u8>,
    /// First fixes in a row that agree.
    found: Vec<Vec3>,
    filter: Option<Filter>,
    /// The receiver's frequency error once satellites show it, Hz.
    doppler: Option<f64>,
    jumps: u32,
    silent: u32,
    subframes: HashMap<u8, [Option<Subframe>; 3]>,
    /// Ephemerides seen once.
    pending: HashMap<u8, Eph>,
    /// New ones came from the sky.
    pub learned: bool,
}

type Messages = Vec<(u16, Vec<u8>)>;

impl Engine {
    /// `unix` is the system's time.
    pub fn new(unix: f64, crystal: Crystal) -> Self {
        Self {
            orbits: Orbits::default(),
            crystal,
            week: ((unix - GPS_FROM_UNIX) / WEEK).floor(),
            clock_error: 0.0,
            times: Vec::new(),
            temperature: Crystal::AT as u16,
            epochs: 0,
            last: None,
            now: Vec::new(),
            heard: BTreeMap::new(),
            started: Vec::new(),
            found: Vec::new(),
            filter: None,
            doppler: None,
            jumps: 0,
            silent: 0,
            subframes: HashMap::new(),
            pending: HashMap::new(),
            learned: false,
        }
    }

    pub fn week(&self) -> f64 {
        self.week
    }

    pub fn settings() -> Messages {
        SETTINGS.iter().map(|s| (CONTROL, s.to_vec())).collect()
    }

    fn gps(&self, unix: f64) -> f64 {
        unix - GPS_FROM_UNIX - self.week * WEEK + self.clock_error
    }

    /// Takes a message of the core. An epoch gives the answer to send and the
    /// report for the reader.
    pub fn take(&mut self, frame: &Frame, unix: f64) -> Option<(Messages, String)> {
        let p = &frame.data;
        match frame.kind {
            link::READY if p.len() >= 14 => {
                self.temperature = u16::from_le_bytes([p[12], p[13]]);
            }
            link::MEASUREMENT => {
                if let Some(m) = Measurement::parse(p) {
                    self.now.push(m);
                }
            }
            link::SUBFRAME => self.subframe(p, unix),
            link::EPOCH if p.len() >= 4 => {
                let half = |i: usize| u32::from(u16::from_le_bytes([p[i], p[i + 1]]));
                return Some(self.epoch(half(0) << 16 | half(2), unix));
            }
            _ => {}
        }
        None
    }

    fn epoch(&mut self, ms: u32, unix: f64) -> (Messages, String) {
        // The message comes about 80 ms after the epoch.
        let mut t = match self.last {
            Some((before, t)) => t + f64::from(ms.wrapping_sub(before)) / 1000.0,
            None => self.gps(unix) - 0.08,
        };
        if (t - self.gps(unix)).abs() > 2.0 {
            t = self.gps(unix) - 0.08;
        }
        let all = std::mem::take(&mut self.now);
        for h in self.heard.values_mut() {
            h.age += 1;
        }
        for m in all.iter().filter(|m| m.locked()) {
            self.heard.insert(m.sv, Heard { cn0: m.cn0, age: 0 });
        }
        self.heard.retain(|_, h| h.age < 3);
        let locked: Vec<&Measurement> = all
            .iter()
            .filter(|m| m.locked() && self.orbits.get(m.sv, t).is_some())
            .collect();

        let mut fix = None;
        if let Some(pos) = self.filter.as_ref().map(Filter::position) {
            self.silent = if locked.is_empty() {
                self.silent + 1
            } else {
                0
            };
            if self.silent > LOST {
                eprintln!("connsys-gnss: nothing heard for {LOST} s, searching anew");
                self.search();
            } else {
                t = self.clock(&locked, pos, t);
                if self.doppler.is_some() && locked.len() >= 4 {
                    let iono = self.orbits.iono;
                    fix = self
                        .filter
                        .as_mut()
                        .and_then(|f| f.update(&locked, &self.orbits, iono, t));
                }
            }
        } else {
            self.first(&all, self.gps(unix));
        }
        self.last = Some((ms, t));

        let answer = self.answer(ms, t);
        self.epochs += 1;
        (answer, self.report(t, fix))
    }

    fn search(&mut self) {
        self.filter = None;
        self.doppler = None;
        self.found.clear();
        self.started.clear();
        self.silent = 0;
    }

    /// Looks for a first position; three that agree make one.
    fn first(&mut self, all: &[Measurement], now: f64) {
        let locked: Vec<Measurement> = all.iter().filter(|m| m.locked()).cloned().collect();
        if locked.len() < 3 {
            return;
        }
        let Some(pos) = solve::first_fix(&locked, &self.orbits, now) else {
            self.found.clear();
            return;
        };
        let far = |p: &Vec3| crate::orbit::norm(crate::orbit::sub(*p, pos)) > 3000.0;
        if self.found.iter().any(far) {
            self.found.clear();
        }
        self.found.push(pos);
        if self.found.len() >= 3 {
            let n = self.found.len() as f64;
            let mean = std::array::from_fn(|i| self.found.iter().map(|p| p[i]).sum::<f64>() / n);
            self.filter = Some(Filter::new(mean, 1000.0));
            self.found.clear();
        }
    }

    /// The epoch's time and the crystal's error from satellites seen at
    /// `pos`.
    fn clock(&mut self, locked: &[&Measurement], pos: Vec3, t: f64) -> f64 {
        let Some(seen) = solve::epoch_time(locked, &self.orbits, pos, t) else {
            return t;
        };
        let off = (seen - t).abs();
        if off > 0.5 {
            return t;
        }
        if self.doppler.is_some() && off > 2e-3 {
            self.jumps += 1;
            if self.jumps < 5 {
                return t;
            }
            self.filter = Some(Filter::new(pos, 1000.0));
        }
        self.jumps = 0;
        let mut errors: Vec<f64> = locked
            .iter()
            .filter_map(|m| {
                let view = self.orbits.get(m.sv, seen)?.seen_from(pos, seen);
                Some(m.doppler + view.rate / C * L1)
            })
            .collect();
        errors.sort_by(f64::total_cmp);
        let mut error = errors[errors.len() / 2];
        // Move the line for the core slowly, so that its loops can follow.
        if locked.len() >= 3 {
            let step = (0.3 * error).clamp(-5.0, 5.0);
            self.crystal.offset -= step;
            error -= step;
        }
        self.doppler = Some(error);
        seen
    }

    fn answer(&mut self, ms: u32, t: f64) -> Messages {
        let mut out: Messages = Vec::new();
        let halves = |v: u32| [(v >> 16) as u8, (v >> 24) as u8, v as u8, (v >> 8) as u8];
        out.push((NEXT_EPOCH, halves(ms.wrapping_add(1000)).to_vec()));
        out.push((CRYSTAL, self.crystal.message(self.temperature)));

        let (z, _) = solve::split_sent(t + 1.0);
        let mut time = Vec::with_capacity(18);
        if self.filter.is_some() {
            time.extend(0i32.to_le_bytes());
            time.extend(0x0f8du16.to_le_bytes());
            time.extend(halves(ms));
            time.extend([0x16u8.wrapping_add((ms >> 16) as u8), 1, 0]);
        } else {
            time.extend(16i32.to_le_bytes());
            time.extend(0x1bb4u16.to_le_bytes());
            time.extend([0; 7]);
        }
        time.extend(z.to_le_bytes());
        time.extend([0; 3]);
        out.push((TIME, time));

        let mut aided = Vec::new();
        if let Some(pos) = self.filter.as_ref().map(Filter::position) {
            aided = self.aid(&mut out, pos, t);
        }
        let mut list = vec![0, aided.len() as u8];
        list.extend(aided.iter().flat_map(|&sv| [sv, 1]));
        out.push((LISTS, list));

        let mut blind: Vec<u8> = Vec::new();
        if aided.len() < 8 {
            blind = self.order();
            blind.retain(|sv| !aided.contains(sv));
            blind.truncate(CHANNELS - aided.len());
        }
        let mut list = vec![1, blind.len() as u8];
        list.extend(blind.iter().flat_map(|&sv| [sv, 1]));
        out.push((LISTS, list));

        if self.epochs == 0 {
            let mut limits = vec![0xff; 30];
            limits.extend([0, 0]);
            out.push((LIMITS, limits));
            out.push((CONFIG, vec![0x10, 0, 0x10, 0]));
        }
        if self.epochs == 2 && self.filter.is_none() {
            out.push((CONFIG, vec![0x18, 0]));
        }
        out.push((SYNC, Vec::new()));
        out.push((CONTROL, vec![0x29, 0]));
        out
    }

    /// Predicts the satellites above the horizon.
    fn aid(&mut self, out: &mut Messages, pos: Vec3, t: f64) -> Vec<u8> {
        let turn = self.epochs / 3;
        let error = self.doppler.unwrap_or(SWEEP[turn as usize % SWEEP.len()]);
        let mut aided = Vec::new();
        for &sv in self.orbits.gps.keys() {
            let Some(eph) = self.orbits.get(sv, t) else {
                continue;
            };
            let view = eph.seen_from(pos, t);
            if view.elevation < 5.0 {
                continue;
            }
            let (z, chips) = solve::split_sent(t - view.range / C + view.clock);
            let doppler = (-view.rate / C * L1 + error).round() as i16;
            // How far to search, and whether to start over: with each new
            // guess of the crystal's error.
            let first = !self.started.contains(&sv) || self.epochs.is_multiple_of(3);
            let (window, how): ([u16; 2], [u8; 4]) = match (self.doppler, first) {
                (Some(_), _) => ([0x2a, 0x2e], [2, 1, 1, 0]),
                (None, true) => ([0x192, 0x200], [0, 0, 1, 0]),
                (None, false) => ([0x18c, 0x200], [2, 0, 1, 0]),
            };
            let mut msg = vec![sv, 1, 1, 0];
            msg.extend(z.to_le_bytes());
            msg.extend([(chips >> 16) as u8, 0]);
            msg.extend((chips as u16).to_le_bytes());
            msg.extend(doppler.to_le_bytes());
            msg.extend(window.iter().flat_map(|w| w.to_le_bytes()));
            msg.extend(how);
            out.push((AID, msg));
            aided.push(sv);
        }
        self.started.clone_from(&aided);
        aided
    }

    /// Whom to search for without a prediction: who is heard, then all in
    /// turns.
    fn order(&self) -> Vec<u8> {
        let mut order: Vec<u8> = self.heard.keys().copied().collect();
        let from = (self.epochs / 30 * 8) as u8;
        order.extend(
            (0..32)
                .map(|i| (i + from) % 32 + 1)
                .filter(|sv| !self.heard.contains_key(sv)),
        );
        order
    }

    fn subframe(&mut self, p: &[u8], unix: f64) {
        let Some((sv, sf)) = Subframe::parse(p) else {
            return;
        };
        self.sky_time(sv, &sf, unix);
        let id = sf.id() as usize;
        if !(1..=3).contains(&id) {
            return;
        }
        let set = self.subframes.entry(sv).or_default();
        set[id - 1] = Some(sf);
        let [Some(a), Some(b), Some(c)] = set else {
            return;
        };
        let Some(eph) = decode([a, b, c], self.week) else {
            return;
        };
        self.subframes.remove(&sv);
        // Errors in the bits do not come twice the same way.
        if self.pending.get(&sv) == Some(&eph) {
            self.pending.remove(&sv);
            if self.orbits.add(sv, eph) {
                self.learned = true;
            }
        } else {
            self.pending.insert(sv, eph);
        }
    }

    /// Two satellites that agree about the time correct the system's clock.
    fn sky_time(&mut self, sv: u8, sf: &Subframe, unix: f64) {
        let Some(tow) = sf.next_start() else {
            return;
        };
        let system = self.gps(unix) - self.clock_error;
        let mut t = if sf.id() == 1 {
            (sf.week() - self.week) * WEEK + tow
        } else {
            tow
        };
        if sf.id() != 1 {
            t += ((system - t) / WEEK).round() * WEEK;
        }
        // A subframe is here about 0.4 s after its end.
        let error = t + 0.4 - system;
        self.times.retain(|(_, _, at)| (system - at).abs() < 60.0);
        let agree = self
            .times
            .iter()
            .any(|(e, other, _)| *other != sv && (e - error).abs() < 1.0);
        self.times.push((error, sv, system));
        if agree {
            // Below two seconds the ranges tell it better.
            let error = if error.abs() < 2.0 { 0.0 } else { error };
            if (error - self.clock_error).abs() > 2.0 {
                eprintln!("connsys-gnss: the system's clock is {error:.0} s behind");
                self.clock_error = error;
                self.last = None;
            }
        }
    }

    /// The epoch as text: a line for each satellite, then one for the fix.
    fn report(&self, t: f64, fix: Option<solve::Fix>) -> String {
        use std::fmt::Write;
        let mut out = String::new();
        let pos = self.filter.as_ref().map(Filter::position);
        for (sv, h) in &self.heard {
            let sky = pos
                .and_then(|p| Some(self.orbits.get(*sv, t)?.seen_from(p, t)))
                .map_or("- -".into(), |v| {
                    format!("{:.0} {:.0}", v.elevation, v.azimuth)
                });
            let used = fix.as_ref().is_some_and(|f| f.used.contains(sv));
            let _ = writeln!(out, "sat {sv} {} {sky} {}", h.cn0, u8::from(used));
        }
        let good = fix.filter(|f| f.sigma[0].hypot(f.sigma[1]) < 100.0);
        let Some(f) = good else {
            out.push_str("searching\n");
            return out;
        };
        let [lat, lon, height] = geodetic(f.pos);
        let [east, north, _] = local(f.pos).map(|a| dot(a, f.vel));
        let unix = t + self.week * WEEK + GPS_FROM_UNIX;
        let _ = writeln!(
            out,
            "fix {:.0} {lat:.7} {lon:.7} {height:.1} {:.1} {:.1} {:.2} {:.2} {:.1} {}",
            unix * 1000.0,
            f.sigma[0].hypot(f.sigma[1]),
            f.sigma[2],
            east.hypot(north),
            f.sigma_speed,
            east.atan2(north).to_degrees().rem_euclid(360.0),
            f.used.len(),
        );
        out
    }
}

/// The longest silence of a core that works.
pub const QUIET: Duration = Duration::from_secs(5);
