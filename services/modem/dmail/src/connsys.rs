//! The GNSS receiver in MediaTek's connectivity subsystem, which the kernel
//! gives as a GNSS device of type MTK. It only measures: the program
//! `connsys-gnss` (services/location/connsys-gnss) drives it and finds the
//! position, and dmail runs that while anyone wants location. As with a
//! receiver of its own (`crate::bcm`), location is then not the modem's.

use std::cell::Cell;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::{Child, Command as Program, Stdio};
use std::rc::Rc;
use std::time::{Duration, Instant};

use async_channel::Receiver;
use async_executor::LocalExecutor;
use async_io::{Async, Timer};
use futures_lite::io::BufReader;
use futures_lite::{AsyncBufReadExt, StreamExt, future};

use crate::bus::{self, Bus, Command, LocationProps};
use crate::location::Report;
use crate::nmea;

const PROGRAM: &str = "/usr/bin/connsys-gnss";
/// The engine goes on this long after the last client left.
const LINGER: Duration = Duration::from_secs(10);
/// It tells something every second.
const WATCHDOG: Duration = Duration::from_secs(20);
/// After a failure the next start waits this long, doubling up to the most.
const RETRY: Duration = Duration::from_secs(2);
const RETRY_MOST: Duration = Duration::from_secs(60);
const L1: f64 = 1_575.42e6;

fn log(what: impl std::fmt::Display) {
    eprintln!("dmail: GNSS: {what}");
}

/// The device of the first such receiver, where the engine is installed.
pub fn find() -> Option<PathBuf> {
    if !Path::new(PROGRAM).exists() {
        return None;
    }
    std::fs::read_dir("/sys/class/gnss")
        .ok()?
        .flatten()
        .find(|e| std::fs::read_to_string(e.path().join("type")).is_ok_and(|t| t.trim() == "MTK"))
        .map(|e| Path::new("/dev").join(e.file_name()))
}

/// Runs the engine for the receiver at `device` and hands it every location
/// command from `commands`; gives the daemon the rest.
pub fn serve(
    ex: &LocalExecutor<'static>,
    device: PathBuf,
    state: PathBuf,
    bus: &Bus,
    feed: &nmea::Feed,
    commands: Receiver<Command>,
) -> Receiver<Command> {
    log(format!("receiver {}", device.display()));
    bus.take_location();
    bus.update_chip_location(|p| *p = LocationProps::with_state("off"));
    let (rest_tx, rest) = async_channel::unbounded();
    let wanted = Rc::new(Cell::new(false));
    let (wake_tx, wake) = async_channel::bounded(1);
    let engine = Engine {
        device,
        state,
        bus: bus.clone(),
        feed: feed.clone(),
        wanted: wanted.clone(),
        wake,
    };
    ex.spawn(engine.run()).detach();
    ex.spawn(async move {
        let mut names = BTreeSet::new();
        while let Ok(command) = commands.recv().await {
            match command {
                Command::LocationStart(name, reply) => {
                    names.insert(name);
                    let _ = reply.try_send(Ok(()));
                }
                Command::LocationStop(name, reply) => {
                    names.remove(&name);
                    let _ = reply.try_send(Ok(()));
                }
                Command::NameLost(name) => {
                    names.remove(&name);
                    // The modem's side keeps names too.
                    if rest_tx.send(Command::NameLost(name)).await.is_err() {
                        return;
                    }
                }
                other => {
                    if rest_tx.send(other).await.is_err() {
                        return;
                    }
                }
            }
            if wanted.get() == names.is_empty() {
                wanted.set(!names.is_empty());
                let _ = wake_tx.try_send(());
            }
        }
    })
    .detach();
    rest
}

/// The engine's process, ended with it.
struct Running(Child);

impl Drop for Running {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct Engine {
    device: PathBuf,
    state: PathBuf,
    bus: Bus,
    feed: nmea::Feed,
    wanted: Rc<Cell<bool>>,
    wake: Receiver<()>,
}

impl Engine {
    async fn run(self) {
        let mut retry = RETRY;
        loop {
            while !self.wanted.get() {
                if self.wake.recv().await.is_err() {
                    return;
                }
            }
            self.bus
                .update_chip_location(|p| *p = LocationProps::with_state("searching"));
            let started = Instant::now();
            let end = self.session(started).await;
            if started.elapsed() > RETRY_MOST {
                retry = RETRY;
            }
            if let Err(e) = end {
                log(format!("{e}; again in {} s", retry.as_secs()));
                Timer::after(retry).await;
                retry = (retry * 2).min(RETRY_MOST);
            }
            if !self.wanted.get() {
                self.bus
                    .update_chip_location(|p| *p = LocationProps::with_state("off"));
            }
        }
    }

    /// Runs the engine until nobody has wanted location for `LINGER`, or it
    /// fails.
    async fn session(&self, started: Instant) -> Result<(), String> {
        let mut child = Program::new(PROGRAM)
            .arg("--device")
            .arg(&self.device)
            .arg("--state")
            .arg(&self.state)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .spawn()
            .map_err(|e| format!("{PROGRAM}: {e}"))?;
        let stdout = child.stdout.take().expect("piped");
        let _running = Running(child);
        let stdout = Async::new(stdout).map_err(|e| format!("{PROGRAM}: {e}"))?;
        let mut lines = BufReader::new(stdout).lines();
        let mut satellites = Vec::new();
        let mut unwanted_since: Option<Instant> = None;
        let mut fixes = 0u64;
        loop {
            let line = future::or(async { Some(lines.next().await) }, async {
                Timer::after(WATCHDOG).await;
                None
            })
            .await;
            let line = match line {
                Some(Some(Ok(line))) => line,
                Some(_) => return Err("the engine ended".into()),
                None => return Err("the engine went quiet".into()),
            };
            match Line::parse(&line) {
                Some(Line::Satellite(s)) => {
                    satellites.push(s);
                    continue;
                }
                Some(Line::Searching) => {
                    let heard = std::mem::take(&mut satellites);
                    self.bus.update_chip_location(|p| {
                        p.satellites_tracked = heard.len() as u32;
                        p.satellites = heard;
                    });
                }
                Some(Line::Fix(report)) => {
                    let heard = std::mem::take(&mut satellites);
                    if fixes == 0 {
                        // No coordinates in the log.
                        log(format!(
                            "first fix after {:.0} s, {} satellites used of {}",
                            started.elapsed().as_secs_f64(),
                            report.used,
                            heard.len(),
                        ));
                    }
                    fixes += 1;
                    self.feed.send(&report);
                    let fix = crate::daemon::bus_fix(&report);
                    self.bus.update_chip_location(|p| {
                        p.state = "fixed".into();
                        if fix.is_some() {
                            p.fix = fix;
                        }
                        p.satellites_used = report.used;
                        p.satellites_tracked = heard.len() as u32;
                        p.satellites = heard;
                    });
                }
                None => log(format!("the engine says {line:?}")),
            }
            while self.wake.try_recv().is_ok() {}
            let now = Instant::now();
            if self.wanted.get() {
                unwanted_since = None;
            } else if now - *unwanted_since.get_or_insert(now) >= LINGER {
                log(format!("session off, {fixes} fixes"));
                return Ok(());
            }
        }
    }
}

/// What the engine prints: a line for each satellite it hears, then one for
/// the epoch.
#[derive(Debug)]
enum Line {
    Satellite(bus::Satellite),
    Searching,
    Fix(Report),
}

impl Line {
    fn parse(line: &str) -> Option<Self> {
        let f: Vec<&str> = line.split(' ').collect();
        match f[..] {
            ["sat", number, cn0, elevation, azimuth, used] => {
                Some(Self::Satellite(bus::Satellite {
                    system: "gps",
                    number: number.parse().ok()?,
                    band: "L1 C/A",
                    frequency: Some(L1),
                    cn0: cn0.parse().ok(),
                    elevation: elevation.parse().ok(),
                    azimuth: azimuth.parse().ok(),
                    tracked: true,
                    used: used == "1",
                    ephemeris: elevation != "-",
                    almanac: false,
                }))
            }
            ["searching"] => Some(Self::Searching),
            [
                "fix",
                time,
                lat,
                lon,
                height,
                error,
                height_error,
                speed,
                speed_error,
                heading,
                used,
            ] => {
                let speed: f32 = speed.parse().ok()?;
                Some(Self::Fix(Report {
                    status: 0,
                    time_ms: Some(time.parse().ok()?),
                    latitude: Some(lat.parse().ok()?),
                    longitude: Some(lon.parse().ok()?),
                    altitude: height.parse().ok(),
                    accuracy: error.parse().ok(),
                    // One standard deviation each way.
                    confidence: Some(63),
                    vertical_accuracy: height_error.parse().ok(),
                    speed: Some(speed),
                    speed_accuracy: speed_error.parse().ok(),
                    // At rest it points anywhere.
                    heading: heading.parse().ok().filter(|_| speed > 1.0),
                    used: used.parse().ok()?,
                    ..Report::default()
                }))
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_engine() {
        let Some(Line::Satellite(s)) = Line::parse("sat 12 44 60 210 1") else {
            panic!()
        };
        assert_eq!((s.number, s.cn0, s.used), (12, Some(44.0), true));
        let Some(Line::Satellite(s)) = Line::parse("sat 7 30 - - 0") else {
            panic!()
        };
        assert_eq!((s.elevation, s.used, s.ephemeris), (None, false, false));
        let fix = "fix 1798022577092 1.5 -2.5 172.5 13.3 10.2 0.35 1.48 7.5 6";
        let Some(Line::Fix(r)) = Line::parse(fix) else {
            panic!()
        };
        assert!(r.is_fix());
        assert_eq!((r.longitude, r.heading, r.used), (Some(-2.5), None, 6));
        assert!(matches!(Line::parse("searching"), Some(Line::Searching)));
        assert!(Line::parse("fix 1 2").is_none());
    }
}
