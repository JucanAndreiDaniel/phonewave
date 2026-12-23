// SPDX-License-Identifier: GPL-2.0-or-later
//! Position from the core's measurements: a first fix from nothing, then a
//! Kalman filter.

use crate::orbit::{
    C, Eph, Iono, L1, Orbits, Vec3, WEEK, dot, earth_radius, geodetic, norm, scale, sub, turn,
};

/// Chips of the C/A code a second.
const CHIP_RATE: f64 = 1.023e6;
/// The core counts time in units of 1.5 s, the "Z count".
const Z: f64 = 1.5;
const MILLISECOND: f64 = 1e-3;
/// A bit of the navigation message.
const BIT: f64 = 0.020;
const WAVELENGTH: f64 = C / L1;

/// A satellite's channel in one epoch.
#[derive(Clone, Debug)]
pub struct Measurement {
    pub sv: u8,
    /// dB-Hz.
    pub cn0: u8,
    state: u8,
    z: u16,
    /// Chips since that Z count.
    chips: f64,
    pub doppler: f64,
}

impl Measurement {
    /// From the core's message, for a GPS satellite.
    pub fn parse(p: &[u8]) -> Option<Self> {
        let u16_at = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
        if p.len() < 33 || p[2] != 1 || !(1..=32).contains(&p[1]) {
            return None;
        }
        Some(Self {
            sv: p[1],
            cn0: p[3],
            state: p[6],
            z: u16_at(23),
            chips: f64::from(p[25]) * 65536.0
                + f64::from(u16_at(27))
                + f64::from(u16_at(29)) / 65536.0,
            doppler: f64::from(u16_at(31) as i16),
        })
    }

    /// Tracked, with its time of transmission known.
    pub fn locked(&self) -> bool {
        self.state == 64
    }

    /// When the signal left, by the satellite's clock. `hint` is within
    /// half a day.
    pub fn sent(&self, hint: f64) -> f64 {
        let week = (hint / WEEK).floor() * WEEK;
        let near = ((hint - week) / Z).round() as i64;
        let z = near - ((near - i64::from(self.z) + 32768).rem_euclid(65536) - 32768);
        week + z as f64 * Z + self.chips / CHIP_RATE
    }
}

/// A time of transmission in the core's format: Z count, chips.
pub fn split_sent(t: f64) -> (u16, u32) {
    let tow = t.rem_euclid(WEEK);
    let z = (tow / Z).floor();
    (z as u64 as u16, ((tow - z * Z) * CHIP_RATE).round() as u32)
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        (v[n / 2 - 1] + v[n / 2]) / 2.0
    }
}

/// `x` folded into half a `period` on either side of 0.
fn fold(x: f64, period: f64) -> f64 {
    (x + period / 2.0).rem_euclid(period) - period / 2.0
}

/// Metres the lower atmosphere adds.
fn troposphere(elevation: f64) -> f64 {
    2.47 / (elevation.max(3.0).to_radians().sin() + 0.0121)
}

/// Least squares by the normal equations: rows of coefficients, value and
/// weight.
#[allow(clippy::needless_range_loop)]
fn least_squares<const N: usize>(rows: &[([f64; N], f64, f64)]) -> Option<[f64; N]> {
    // Metres, seconds and rates differ by orders of magnitude.
    let size: [f64; N] = std::array::from_fn(|i| {
        let s: f64 = rows.iter().map(|(h, _, w)| (h[i] * w).powi(2)).sum();
        s.sqrt()
    });
    if size.iter().any(|s| *s <= 0.0) {
        return None;
    }
    let mut a = [[0.0; N]; N];
    let mut b = [0.0; N];
    for (h, y, w) in rows {
        for i in 0..N {
            let hi = h[i] * w / size[i];
            b[i] += hi * y * w;
            for j in 0..N {
                a[i][j] += hi * h[j] * w / size[j];
            }
        }
    }
    for k in 0..N {
        let pivot = (k..N).max_by(|&i, &j| a[i][k].abs().total_cmp(&a[j][k].abs()))?;
        if a[pivot][k].abs() < 1e-13 {
            return None;
        }
        a.swap(k, pivot);
        b.swap(k, pivot);
        for i in k + 1..N {
            let f = a[i][k] / a[k][k];
            for j in k..N {
                a[i][j] -= f * a[k][j];
            }
            b[i] -= f * b[k];
        }
    }
    let mut x = [0.0; N];
    for k in (0..N).rev() {
        let rest: f64 = (k + 1..N).map(|j| a[k][j] * x[j]).sum();
        x[k] = (b[k] - rest) / a[k][k];
    }
    Some(std::array::from_fn(|i| x[i] / size[i]))
}

struct Seen {
    sent: f64,
    doppler: f64,
    pos: Vec3,
    vel: Vec3,
    clock: f64,
    drift: f64,
}

/// The corrections by whole bits that bring the times of transmission within
/// the spread the visible satellites can have, the tightest first.
fn bit_corrections(sent: &[f64]) -> Vec<Vec<f64>> {
    let reference = median(sent.to_vec());
    let mut all: Vec<Vec<f64>> = vec![Vec::new()];
    for &t in sent {
        let near = ((reference - t) / BIT).round();
        let mut fits: Vec<f64> = (-1..=1)
            .map(|k| (near + f64::from(k)) * BIT)
            .filter(|d| (t + d - reference).abs() <= 0.0195)
            .collect();
        if fits.is_empty() {
            fits.push(0.0);
        }
        all = all
            .into_iter()
            .flat_map(|c| fits.iter().map(move |&d| [c.clone(), vec![d]].concat()))
            .take(256)
            .collect();
    }
    let spread = |c: &Vec<f64>| {
        let t = c.iter().zip(sent).map(|(d, s)| d + s);
        let (lo, hi) = t.fold((f64::MAX, f64::MIN), |(lo, hi), t| (lo.min(t), hi.max(t)));
        hi - lo
    };
    all.sort_by(|a, b| spread(a).total_cmp(&spread(b)));
    all
}

/// A position from three satellites or more and no idea where the receiver
/// is. Beside the ranges it uses the Doppler shifts, which say where the
/// satellites move past, and that phones are near the ground.
pub fn first_fix(all: &[Measurement], orbits: &Orbits, now: f64) -> Option<Vec3> {
    const HEIGHT: f64 = 200.0;
    let mut base: Vec<(&Measurement, &Eph, f64)> = all
        .iter()
        .filter_map(|m| Some((m, orbits.get(m.sv, now)?, m.sent(now))))
        .collect();
    if base.len() < 3 {
        return None;
    }
    let middle = median(base.iter().map(|b| b.2).collect());
    base.retain(|b| (b.2 - middle).abs() < 0.2);
    if base.len() < 3 {
        return None;
    }

    let mut best: Option<(f64, Vec3)> = None;
    let sent: Vec<f64> = base.iter().map(|b| b.2).collect();
    for bits in bit_corrections(&sent) {
        let seen: Vec<Seen> = base
            .iter()
            .zip(&bits)
            .map(|((m, eph, sent), bit)| {
                let sent = sent + bit;
                let sat = eph.at(sent - eph.at(sent).clock);
                Seen {
                    sent,
                    doppler: m.doppler,
                    pos: sat.pos,
                    vel: sat.vel,
                    clock: sat.clock,
                    drift: sat.drift,
                }
            })
            .collect();
        for start in starts(&seen) {
            if let Some((rms, pos)) = descend(&seen, start, HEIGHT)
                && best.is_none_or(|(b, _)| rms < b)
            {
                best = Some((rms, pos));
            }
        }
    }
    best.filter(|(rms, _)| *rms < 100.0).map(|(_, pos)| pos)
}

/// Points on the ground around the one below the satellites' middle.
fn starts(seen: &[Seen]) -> Vec<Vec3> {
    let unit = |v: Vec3| scale(v, 1.0 / norm(v));
    let cross = |a: Vec3, b: Vec3| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let mut up = [0.0; 3];
    for s in seen {
        let u = unit(s.pos);
        up = std::array::from_fn(|i| up[i] + u[i]);
    }
    let up = unit(up);
    let east = unit(cross([0.0, 0.0, 1.0], up));
    let north = cross(up, east);
    let around = (0..6).map(|k| {
        let (s, c) = (f64::from(k) * 1.05).sin_cos();
        let (tilt_s, tilt_c) = 0.5f64.sin_cos();
        std::array::from_fn(|i| tilt_c * up[i] + tilt_s * (c * north[i] + s * east[i]))
    });
    std::iter::once(up)
        .chain(around)
        .map(|u| scale(u, 6_371e3))
        .collect()
}

/// Gauss-Newton from `x`: position, clock offset, clock rate. The weighted
/// residual of the ranges in metres, and the position.
fn descend(seen: &[Seen], mut x: Vec3, height: f64) -> Option<(f64, Vec3)> {
    let t_rx = median(seen.iter().map(|s| s.sent).collect()) + 0.075;
    let (mut b, mut d) = (0.0, 0.0);
    let mut rows = Vec::with_capacity(2 * seen.len() + 1);
    let mut done = false;
    for _ in 0..30 {
        rows.clear();
        for s in seen {
            let travel = t_rx - s.sent + s.clock;
            let (pos, vel) = (turn(s.pos, travel), turn(s.vel, travel));
            let line = sub(pos, x);
            let range = norm(line);
            let u = scale(line, 1.0 / range);
            rows.push((
                [-u[0], -u[1], -u[2], 1.0, 0.0],
                C * travel - range - b,
                1.0 / 30.0,
            ));
            let rate = dot(u, vel);
            let g: Vec3 = std::array::from_fn(|i| -(vel[i] - u[i] * rate) / range);
            let measured = -s.doppler * WAVELENGTH + C * s.drift;
            rows.push(([g[0], g[1], g[2], 0.0, 1.0], measured - rate - d, 0.5));
        }
        let r = norm(x);
        let up = scale(x, 1.0 / r);
        rows.push((
            [up[0], up[1], up[2], 0.0, 0.0],
            earth_radius(x) + height - r,
            1.0 / 500.0,
        ));
        if done {
            break;
        }
        let step = least_squares(&rows)?;
        let len = norm([step[0], step[1], step[2]]);
        let limit = if len > 3e6 { 3e6 / len } else { 1.0 };
        for i in 0..3 {
            x[i] += step[i] * limit;
        }
        b += step[3];
        d += step[4];
        if norm(x) < 1e6 {
            return None;
        }
        done = len < 0.1;
    }
    if !done || !(6.33e6..6.42e6).contains(&norm(x)) {
        return None;
    }
    let ranges = rows.iter().step_by(2).take(seen.len()).map(|r| r.1 * r.1);
    let rates = rows.iter().skip(1).step_by(2).map(|r| (r.1 * 15.0).powi(2));
    let rms = ((ranges.sum::<f64>() + rates.sum::<f64>()) / (2 * seen.len()) as f64).sqrt();
    Some((rms, x))
}

/// The time of the epoch, from satellites seen at a known position.
pub fn epoch_time(all: &[&Measurement], orbits: &Orbits, x: Vec3, hint: f64) -> Option<f64> {
    let times: Vec<f64> = all
        .iter()
        .filter_map(|m| {
            let sent = m.sent(hint);
            let view = orbits.get(m.sv, sent)?.seen_from(x, sent + 0.075);
            Some(sent + view.range / C - view.clock)
        })
        .collect();
    (!times.is_empty()).then(|| median(times))
}

/// Position, velocity, clock offset (m) and clock rate (m/s).
pub struct Filter {
    x: [f64; 8],
    p: [[f64; 8]; 8],
    t: Option<f64>,
}

pub struct Fix {
    pub pos: Vec3,
    pub vel: Vec3,
    /// One standard deviation along the east, the north and up, metres.
    pub sigma: Vec3,
    /// The same of the speed.
    pub sigma_speed: f64,
    pub used: Vec<u8>,
}

impl Filter {
    /// A filter around `pos`, known to `sigma` metres.
    pub fn new(pos: Vec3, sigma: f64) -> Self {
        let mut p = [[0.0; 8]; 8];
        for i in 0..3 {
            p[i][i] = sigma * sigma;
            p[i + 3][i + 3] = 25.0;
        }
        p[6][6] = 1e12;
        p[7][7] = 1e6;
        Self {
            x: [pos[0], pos[1], pos[2], 0.0, 0.0, 0.0, 0.0, 0.0],
            p,
            t: None,
        }
    }

    pub fn position(&self) -> Vec3 {
        [self.x[0], self.x[1], self.x[2]]
    }

    fn predict(&mut self, t: f64) {
        /// Walking pace changes: (m/s²)² a hertz.
        const PUSH: f64 = 0.3;
        let Some(before) = self.t.replace(t) else {
            return;
        };
        let dt = (t - before).clamp(0.0, 30.0);
        // x = F x, P = F P F' with F = 1 but for the rates' terms.
        for (i, rate) in [(0, 3), (1, 4), (2, 5), (6, 7)] {
            self.x[i] += self.x[rate] * dt;
            for j in 0..8 {
                self.p[i][j] += self.p[rate][j] * dt;
            }
        }
        for (i, rate) in [(0, 3), (1, 4), (2, 5), (6, 7)] {
            for row in &mut self.p {
                row[i] += row[rate] * dt;
            }
        }
        for i in 0..3 {
            self.p[i][i] += PUSH * dt.powi(3) / 3.0;
            self.p[i][i + 3] += PUSH * dt * dt / 2.0;
            self.p[i + 3][i] += PUSH * dt * dt / 2.0;
            self.p[i + 3][i + 3] += PUSH * dt;
        }
        // The epoch's time is set anew from the satellites, so the offset is
        // not carried over.
        self.p[6][6] += 1e10;
        self.p[7][7] += 100.0 * dt;
    }

    /// One scalar measurement: `h` its row, `y` its innovation.
    fn correct(&mut self, h: [f64; 8], y: f64, variance: f64) {
        let ph: [f64; 8] =
            std::array::from_fn(|i| (0..8).map(|j| self.p[i][j] * h[j]).sum::<f64>());
        let s: f64 = (0..8).map(|i| h[i] * ph[i]).sum::<f64>() + variance;
        for i in 0..8 {
            self.x[i] += ph[i] / s * y;
            for j in 0..8 {
                self.p[i][j] -= ph[i] * ph[j] / s;
            }
        }
    }

    /// Takes an epoch's locked satellites at its time `t`. None below four.
    pub fn update(
        &mut self,
        all: &[&Measurement],
        orbits: &Orbits,
        iono: Option<Iono>,
        t: f64,
    ) -> Option<Fix> {
        self.predict(t);
        let x = self.position();
        let geo = geodetic(x);
        // Row, range and rate as measured, their variances, satellite.
        let mut rows = Vec::new();
        for m in all {
            let Some(eph) = orbits.get(m.sv, t) else {
                continue;
            };
            let view = eph.seen_from(x, t);
            if view.elevation < 5.0 {
                continue;
            }
            // Only the phase of the code is trusted; the prediction gives
            // the whole milliseconds.
            let offset = self.x[6] / C;
            let expected = t - view.range / C + view.clock;
            let sent = expected - offset + fold(m.sent(t) - expected + offset, MILLISECOND);
            let clock = eph.at(sent).clock;
            let sat = eph.at(sent - clock);
            let travel = t - sent + sat.clock;
            let line = sub(turn(sat.pos, travel), x);
            let u = scale(line, 1.0 / norm(line));
            let range = C * travel
                - troposphere(view.elevation)
                - iono.map_or(0.0, |i| i.delay(geo, &view, t));
            let noise = 10f64.powf((40.0 - f64::from(m.cn0.min(40))) / 10.0);
            let slant = view.elevation.to_radians().sin().powi(-2);
            rows.push((
                m.sv,
                u,
                range - norm(line),
                2.25 * (1.0 + slant) * noise,
                -m.doppler * WAVELENGTH + C * sat.drift - dot(u, turn(sat.vel, travel)),
                0.25 * noise,
            ));
        }
        if rows.len() < 4 {
            return None;
        }
        // Satellites whose range is far from what most say are left out.
        let middle = median(rows.iter().map(|r| r.2).collect());
        let spread = (self.p[0][0] + self.p[1][1] + self.p[2][2]).sqrt();
        rows.retain(|r| (r.2 - middle).abs() < 5.0 * (spread + r.3.sqrt()) + 30.0);
        if rows.len() < 4 {
            return None;
        }
        // The first range would otherwise set the offset by itself.
        self.x[6] = middle;
        for (_, u, range, range_var, rate, rate_var) in &rows {
            let moved = sub(self.position(), x);
            let y = range - (self.x[6] - dot(*u, moved));
            self.correct(
                [-u[0], -u[1], -u[2], 0.0, 0.0, 0.0, 1.0, 0.0],
                y,
                *range_var,
            );
            let vel = [self.x[3], self.x[4], self.x[5]];
            let y = rate - (self.x[7] - dot(*u, vel));
            self.correct([0.0, 0.0, 0.0, -u[0], -u[1], -u[2], 0.0, 1.0], y, *rate_var);
        }
        let axes = crate::orbit::local(self.position());
        let along = |a: Vec3, at: usize| -> f64 {
            let mut v = 0.0;
            for i in 0..3 {
                for j in 0..3 {
                    v += a[i] * self.p[at + i][at + j] * a[j];
                }
            }
            v.max(0.0).sqrt()
        };
        Some(Fix {
            pos: self.position(),
            vel: [self.x[3], self.x[4], self.x[5]],
            sigma: axes.map(|a| along(a, 0)),
            sigma_speed: along(axes[0], 3).hypot(along(axes[1], 3)),
            used: rows.iter().map(|r| r.0).collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_go_both_ways() {
        let t = 216_123.456_789;
        let (z, chips) = split_sent(t);
        let m = Measurement {
            sv: 1,
            cn0: 40,
            state: 64,
            z,
            chips: chips.into(),
            doppler: 0.0,
        };
        assert!((m.sent(t + 3.0) - t).abs() < 1e-6);
        assert!((m.sent(t - 20_000.0) - t).abs() < 1e-6);
    }

    #[test]
    fn solves_a_line() {
        let rows = [
            ([1.0, 0.0], 1.0, 1.0),
            ([1.0, 1e6], 3.0, 1.0),
            ([1.0, 2e6], 5.0, 1.0),
        ];
        let x = least_squares(&rows).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-9 && (x[1] - 2e-6).abs() < 1e-15);
        assert!(least_squares(&[([1.0, 1.0], 1.0, 1.0)]).is_none());
    }

    #[test]
    fn finds_the_bits() {
        let c = bit_corrections(&[10.0, 10.022, 10.004]);
        assert_eq!(c[0].len(), 3);
        assert!((c[0][1] + 0.020).abs() < 1e-12);
    }
}
