// SPDX-License-Identifier: GPL-2.0-or-later
//! Where the GPS satellites are: broadcast ephemerides from a RINEX file or
//! from the satellites, after IS-GPS-200.
//!
//! Times are GPS seconds from the start of the week the engine started in.
//! Counted from 1980, a 64-bit float is 70 m of light too coarse.

use std::collections::BTreeMap;

pub const C: f64 = 299_792_458.0;
pub const L1: f64 = 1_575.42e6;
pub const OMEGA_E: f64 = 7.292_115_146_7e-5;
pub const WEEK: f64 = 604_800.0;
/// Seconds between the Unix and the GPS epoch, less the leap seconds.
pub const GPS_FROM_UNIX: f64 = 315_964_800.0 - 18.0;
const GM: f64 = 3.986005e14;
const RELATIVITY: f64 = -4.442_807_633e-10;
/// The value the satellites' messages are scaled with.
#[allow(clippy::approx_constant)]
const PI: f64 = 3.141_592_653_589_8;
const WGS_A: f64 = 6_378_137.0;
const WGS_F: f64 = 1.0 / 298.257_223_563;
/// An ephemeris is good for two hours on either side of its time.
pub const MAX_AGE: f64 = 4.0 * 3600.0;

pub type Vec3 = [f64; 3];

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] - b[i])
}
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
pub fn scale(a: Vec3, k: f64) -> Vec3 {
    a.map(|v| v * k)
}

/// The Earth's turn while the signal travels for `t`.
pub fn turn(p: Vec3, t: f64) -> Vec3 {
    let (s, c) = (OMEGA_E * t).sin_cos();
    [p[0] * c + p[1] * s, -p[0] * s + p[1] * c, p[2]]
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Eph {
    pub iode: u16,
    pub health: u8,
    /// Reference times in the engine's count.
    pub toc: f64,
    pub toe: f64,
    /// The same as seconds of its week.
    toe_week: f64,
    af: [f64; 3],
    tgd: f64,
    crs: f64,
    crc: f64,
    cuc: f64,
    cus: f64,
    cic: f64,
    cis: f64,
    dn: f64,
    m0: f64,
    e: f64,
    sqrta: f64,
    omega0: f64,
    omegadot: f64,
    i0: f64,
    idot: f64,
    w: f64,
}

pub struct Sat {
    pub pos: Vec3,
    pub vel: Vec3,
    /// Clock offset, seconds, and its rate.
    pub clock: f64,
    pub drift: f64,
}

impl Eph {
    /// The satellite when it sends at `t`.
    pub fn at(&self, t: f64) -> Sat {
        let a = self.sqrta * self.sqrta;
        let tk = t - self.toe;
        let n = (GM / (a * a * a)).sqrt() + self.dn;
        let m = self.m0 + n * tk;
        let mut ecc = m;
        for _ in 0..10 {
            ecc = m + self.e * ecc.sin();
        }
        let (se, ce) = ecc.sin_cos();
        let root = (1.0 - self.e * self.e).sqrt();
        let ecc_dot = n / (1.0 - self.e * ce);
        let phi = (root * se).atan2(ce - self.e) + self.w;
        let (s2, c2) = (2.0 * phi).sin_cos();
        let u = phi + self.cus * s2 + self.cuc * c2;
        let r = a * (1.0 - self.e * ce) + self.crs * s2 + self.crc * c2;
        let i = self.i0 + self.idot * tk + self.cis * s2 + self.cic * c2;
        let phi_dot = ecc_dot * root / (1.0 - self.e * ce);
        let u_dot = phi_dot * (1.0 + 2.0 * (self.cus * c2 - self.cuc * s2));
        let r_dot = a * self.e * se * ecc_dot + 2.0 * phi_dot * (self.crs * c2 - self.crc * s2);
        let i_dot = self.idot + 2.0 * phi_dot * (self.cis * c2 - self.cic * s2);
        let node_dot = self.omegadot - OMEGA_E;
        let node = self.omega0 + node_dot * tk - OMEGA_E * self.toe_week;

        let ((su, cu), (si, ci), (so, co)) = (u.sin_cos(), i.sin_cos(), node.sin_cos());
        let (x, y) = (r * cu, r * su);
        let (xd, yd) = (r_dot * cu - y * u_dot, r_dot * su + x * u_dot);
        let pos = [x * co - y * ci * so, x * so + y * ci * co, y * si];
        let vel = [
            xd * co - yd * ci * so + y * si * so * i_dot - pos[1] * node_dot,
            xd * so + yd * ci * co - y * si * co * i_dot + pos[0] * node_dot,
            yd * si + y * ci * i_dot,
        ];
        let dt = t - self.toc;
        Sat {
            pos,
            vel,
            clock: self.af[0]
                + (self.af[1] + self.af[2] * dt) * dt
                + RELATIVITY * self.e * self.sqrta * se
                - self.tgd,
            drift: self.af[1] + 2.0 * self.af[2] * dt,
        }
    }
}

/// How a receiver at rest sees a satellite.
pub struct View {
    pub range: f64,
    /// Metres a second, growing.
    pub rate: f64,
    pub clock: f64,
    /// Degrees.
    pub elevation: f64,
    pub azimuth: f64,
}

impl Eph {
    pub fn seen_from(&self, rx: Vec3, t_rx: f64) -> View {
        let mut travel = 0.075;
        let mut sat = self.at(t_rx - travel);
        for _ in 0..2 {
            travel = norm(sub(turn(sat.pos, travel), rx)) / C;
            sat = self.at(t_rx - travel);
        }
        let pos = turn(sat.pos, travel);
        let d = sub(pos, rx);
        let range = norm(d);
        let (azimuth, elevation) = az_el(rx, d);
        View {
            range,
            rate: dot(d, turn(sat.vel, travel)) / range,
            clock: sat.clock,
            elevation,
            azimuth,
        }
    }
}

/// Latitude and longitude in degrees, height above the ellipsoid in metres.
pub fn geodetic(p: Vec3) -> Vec3 {
    let e2 = WGS_F * (2.0 - WGS_F);
    let r = p[0].hypot(p[1]);
    let mut lat = p[2].atan2(r * (1.0 - e2));
    let mut h = 0.0;
    for _ in 0..6 {
        let n = WGS_A / (1.0 - e2 * lat.sin().powi(2)).sqrt();
        h = r / lat.cos() - n;
        lat = p[2].atan2(r * (1.0 - e2 * n / (n + h)));
    }
    [lat.to_degrees(), p[1].atan2(p[0]).to_degrees(), h]
}

/// Unit vectors to the east, the north and up at `p`.
pub fn local(p: Vec3) -> [Vec3; 3] {
    let [lat, lon, _] = geodetic(p);
    let ((sa, ca), (so, co)) = (lat.to_radians().sin_cos(), lon.to_radians().sin_cos());
    [
        [-so, co, 0.0],
        [-sa * co, -sa * so, ca],
        [ca * co, ca * so, sa],
    ]
}

fn az_el(rx: Vec3, d: Vec3) -> (f64, f64) {
    let [e, n, u] = local(rx).map(|axis| dot(axis, d));
    (
        e.atan2(n).to_degrees().rem_euclid(360.0),
        u.atan2(e.hypot(n)).to_degrees(),
    )
}

/// The ellipsoid's radius in the direction of `p`.
pub fn earth_radius(p: Vec3) -> f64 {
    let (s, c) = p[2].atan2(p[0].hypot(p[1])).sin_cos();
    let (a, b) = (WGS_A, WGS_A * (1.0 - WGS_F));
    (((a * a * c).powi(2) + (b * b * s).powi(2)) / ((a * c).powi(2) + (b * s).powi(2))).sqrt()
}

/// The delay of the ionosphere as the satellites broadcast it (Klobuchar).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Iono {
    pub alpha: [f64; 4],
    pub beta: [f64; 4],
}

impl Iono {
    /// Metres at L1.
    pub fn delay(&self, geo: Vec3, view: &View, t: f64) -> f64 {
        let poly = |k: &[f64; 4], x: f64| k[0] + x * (k[1] + x * (k[2] + x * k[3]));
        let (el, az) = (view.elevation / 180.0, view.azimuth.to_radians());
        let psi = 0.0137 / (el + 0.11) - 0.022;
        let lat = (geo[0] / 180.0 + psi * az.cos()).clamp(-0.416, 0.416);
        let lon = geo[1] / 180.0 + psi * az.sin() / (lat * PI).cos();
        let magnetic = lat + 0.064 * ((lon - 1.617) * PI).cos();
        let local = (43_200.0 * lon + t).rem_euclid(86_400.0);
        let period = poly(&self.beta, magnetic).max(72_000.0);
        let x = 2.0 * PI * (local - 50_400.0) / period;
        let slant = 1.0 + 16.0 * (0.53 - el).powi(3);
        let day = if x.abs() < 1.57 {
            poly(&self.alpha, magnetic).max(0.0) * (1.0 - x * x / 2.0 + x.powi(4) / 24.0)
        } else {
            0.0
        };
        C * slant * (5e-9 + day)
    }
}

/// Every orbit known, by satellite.
#[derive(Default)]
pub struct Orbits {
    pub gps: BTreeMap<u8, Vec<Eph>>,
    pub iono: Option<Iono>,
}

impl Orbits {
    /// The ephemeris nearest to `t`, if one is fresh and the satellite is
    /// healthy.
    pub fn get(&self, sv: u8, t: f64) -> Option<&Eph> {
        let age = |e: &Eph| (t - e.toe).abs();
        let eph = self
            .gps
            .get(&sv)?
            .iter()
            .min_by(|a, b| age(a).total_cmp(&age(b)))?;
        (age(eph) < MAX_AGE && eph.health == 0).then_some(eph)
    }

    pub fn add(&mut self, sv: u8, eph: Eph) -> bool {
        let list = self.gps.entry(sv).or_default();
        let known = list
            .iter()
            .any(|e| e.iode == eph.iode && (e.toe - eph.toe).abs() < 1.0);
        if !known {
            list.push(eph);
        }
        !known
    }

    /// Adds the GPS part of a RINEX 3 navigation file. `week` is the week
    /// the engine counts from.
    pub fn add_rinex(&mut self, text: &str, week: f64) -> usize {
        let field = |line: &str, at: usize| -> f64 {
            line.get(at..(at + 19).min(line.len()))
                .map(|s| s.trim().replace(['D', 'd'], "E"))
                .and_then(|s| s.parse().ok())
                .unwrap_or(0.0)
        };
        let mut lines = text.lines();
        let mut iono = [None; 2];
        for line in lines.by_ref() {
            for (kind, slot) in ["GPSA", "GPSB"].iter().zip(&mut iono) {
                if line.starts_with(kind) && line.contains("IONOSPHERIC CORR") {
                    let k: [f64; 4] = std::array::from_fn(|i| {
                        line.get(5 + 12 * i..17 + 12 * i)
                            .and_then(|s| s.trim().replace('D', "E").parse().ok())
                            .unwrap_or(0.0)
                    });
                    *slot = Some(k);
                }
            }
            if line.contains("END OF HEADER") {
                break;
            }
        }
        if let [Some(alpha), Some(beta)] = iono {
            self.iono = Some(Iono { alpha, beta });
        }
        let mut added = 0;
        while let Some(head) = lines.next() {
            if !head.starts_with('G') {
                continue;
            }
            let Some(sv) = head.get(1..3).and_then(|s| s.trim().parse::<u8>().ok()) else {
                continue;
            };
            let mut v = Vec::with_capacity(28);
            for line in lines.by_ref().take(7) {
                v.extend((0..4).map(|i| field(line, 4 + 19 * i)));
            }
            if v.len() < 28 || v[7] < 1000.0 {
                continue;
            }
            // Clock and orbit have the same reference time in what the
            // satellites send, but the file keeps the first as a date.
            let clock: Vec<f64> = head
                .get(4..23)
                .unwrap_or("")
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            let [y, mo, d, h, mi, s] = clock[..] else {
                continue;
            };
            let days = days_from_civil(y as i64, mo as i64, d as i64) as f64;
            let toc = days * 86_400.0 + h * 3600.0 + mi * 60.0 + s - 315_964_800.0;
            let eph = Eph {
                iode: v[0] as u16,
                health: v[21] as u8,
                toc: toc - week * WEEK,
                toe: (v[18] - week) * WEEK + v[8],
                toe_week: v[8],
                af: [field(head, 23), field(head, 42), field(head, 61)],
                tgd: v[22],
                crs: v[1],
                dn: v[2],
                m0: v[3],
                cuc: v[4],
                e: v[5],
                cus: v[6],
                sqrta: v[7],
                cic: v[9],
                omega0: v[10],
                cis: v[11],
                i0: v[12],
                crc: v[13],
                w: v[14],
                omegadot: v[15],
                idot: v[16],
            };
            added += usize::from(self.add(sv, eph));
        }
        added
    }
}

/// Days from 1970 (Howard Hinnant's algorithm).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d - 1;
    era * 146_097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719_468
}

/// The ten words of a subframe, 24 data bits each.
pub struct Subframe([u32; 10]);

impl Subframe {
    /// From the core's message: the satellite and its subframe.
    pub fn parse(p: &[u8]) -> Option<(u8, Self)> {
        let raw = p.get(6..46)?;
        let words = std::array::from_fn(|i| {
            let w = &raw[4 * i..];
            u32::from(w[0]) << 16 | u32::from(w[3]) << 8 | u32::from(w[2])
        });
        (words[0] >> 16 == 0x8b).then_some((p[2], Self(words)))
    }

    /// `n` bits from the 1-based bit `start` of the data bits.
    fn bits(&self, start: usize, n: usize) -> u32 {
        (start - 1..start - 1 + n).fold(0, |v, b| v << 1 | self.0[b / 24] >> (23 - b % 24) & 1)
    }
    fn unsigned(&self, start: usize, n: usize, exp: i32) -> f64 {
        f64::from(self.bits(start, n)) * 2f64.powi(exp)
    }
    fn signed(&self, start: usize, n: usize, exp: i32) -> f64 {
        let v = i64::from(self.bits(start, n));
        let v = if v >> (n - 1) != 0 { v - (1 << n) } else { v };
        v as f64 * 2f64.powi(exp)
    }

    pub fn id(&self) -> u32 {
        self.0[1] >> 2 & 7
    }

    /// When the next subframe begins, seconds of the week.
    pub fn next_start(&self) -> Option<f64> {
        let t = f64::from(self.0[1] >> 7) * 6.0;
        (t < WEEK).then_some(t)
    }

    /// The week, from subframe 1. It has ten bits; this era ends in 2038.
    pub fn week(&self) -> f64 {
        f64::from(2048 + self.bits(49, 10))
    }
}

/// The ephemeris in subframes 1 to 3, if they belong together and make sense.
/// The core hands out no parity, so the caller waits for a second copy.
pub fn decode(sf: [&Subframe; 3], week: f64) -> Option<Eph> {
    let [s1, s2, s3] = sf;
    let iode = s2.bits(49, 8);
    if s3.bits(217, 8) != iode || s1.bits(169, 8) != iode {
        return None;
    }
    let toe_week = s2.unsigned(217, 16, 4);
    let now = s1.next_start()?;
    let mut wk = s1.week() - week;
    if toe_week - now > WEEK / 2.0 {
        wk -= 1.0;
    } else if now - toe_week > WEEK / 2.0 {
        wk += 1.0;
    }
    let eph = Eph {
        iode: iode as u16,
        health: s1.bits(65, 6) as u8,
        toc: wk * WEEK + s1.unsigned(177, 16, 4),
        toe: wk * WEEK + toe_week,
        toe_week,
        af: [
            s1.signed(217, 22, -31),
            s1.signed(201, 16, -43),
            s1.signed(193, 8, -55),
        ],
        tgd: s1.signed(161, 8, -31),
        crs: s2.signed(57, 16, -5),
        dn: s2.signed(73, 16, -43) * PI,
        m0: s2.signed(89, 32, -31) * PI,
        cuc: s2.signed(121, 16, -29),
        e: s2.unsigned(137, 32, -33),
        cus: s2.signed(169, 16, -29),
        sqrta: s2.unsigned(185, 32, -19),
        cic: s3.signed(49, 16, -29),
        omega0: s3.signed(65, 32, -31) * PI,
        cis: s3.signed(97, 16, -29),
        i0: s3.signed(113, 32, -31) * PI,
        crc: s3.signed(145, 16, -5),
        w: s3.signed(161, 32, -31) * PI,
        omegadot: s3.signed(193, 24, -43) * PI,
        idot: s3.signed(225, 14, -43) * PI,
    };
    let sane = (5100.0..5200.0).contains(&eph.sqrta)
        && eph.e < 0.05
        && (0.85..1.05).contains(&eph.i0)
        && eph.af[0].abs() < 1e-3;
    sane.then_some(eph)
}
