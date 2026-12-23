// SPDX-License-Identifier: GPL-2.0-or-later
//! connsys-gnss: the engine of the GNSS receiver in MediaTek's connectivity
//! subsystem. The core only measures; this finds the position. See README.md.
//!
//!   connsys-gnss [--device DEV] [--library LIBMNL] [--state DIR]
//!   connsys-gnss --replay LOG [--rinex FILE]
//!
//! Prints an epoch a second until it is stopped.

mod engine;
mod link;
mod orbit;
mod solve;

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::sync::mpsc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use engine::{Crystal, Engine};

/// The merged broadcast ephemerides of the IGS network, from a German federal
/// agency. Plain files; the request says nothing about the phone.
const SERVER: &str = "https://igs.bkg.bund.de/root_ftp/IGS/BRDC";
/// A file younger than this is not fetched again.
const FRESH: Duration = Duration::from_secs(2 * 3600);
/// The error of the crystals, for the first start.
const CRYSTAL: Crystal = Crystal {
    offset: -1759.0,
    slope: 0.38125,
};

fn unix() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn log(what: impl std::fmt::Display) {
    eprintln!("connsys-gnss: {what}");
}

struct Args {
    device: PathBuf,
    library: PathBuf,
    state: PathBuf,
    replay: Option<PathBuf>,
    rinex: Option<PathBuf>,
}

fn args() -> Result<Args, String> {
    let mut a = Args {
        device: "/dev/gnss0".into(),
        library: "/run/stock-firmware/vendor/lib/libmnl.so".into(),
        state: "/var/lib/connsys-gnss".into(),
        replay: None,
        rinex: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(name) = it.next() {
        let value = it.next().ok_or(format!("{name}: what?"))?.into();
        match name.as_str() {
            "--device" => a.device = value,
            "--library" => a.library = value,
            "--state" => a.state = value,
            "--replay" => a.replay = Some(value),
            "--rinex" => a.rinex = Some(value),
            _ => return Err(format!("unknown argument {name}")),
        }
    }
    Ok(a)
}

fn main() -> ExitCode {
    let done = args().and_then(|a| match &a.replay {
        Some(log) => replay(log, a.rinex.as_deref()),
        None => run(&a),
    });
    match done {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            log(e);
            ExitCode::FAILURE
        }
    }
}

/// The year and the day of it at `unix`.
fn day_of_year(unix: f64) -> (i64, i64) {
    let mut day = (unix / 86_400.0) as i64;
    for year in 1970.. {
        let leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
        let len = if leap { 366 } else { 365 };
        if day < len {
            return (year, day + 1);
        }
        day -= len;
    }
    unreachable!()
}

/// The ephemerides of today, or yesterday's just after midnight, kept in
/// `state`.
fn fetch(state: &Path) -> Result<String, String> {
    let kept = state.join("broadcast.rnx.gz");
    let read = || -> Option<String> {
        let out = Command::new("gzip")
            .arg("-dc")
            .arg(&kept)
            .stderr(Stdio::null())
            .output()
            .ok()?;
        (out.status.success()).then(|| String::from_utf8_lossy(&out.stdout).into_owned())
    };
    let age = std::fs::metadata(&kept)
        .and_then(|m| m.modified())
        .ok()
        .and_then(|t| t.elapsed().ok());
    if age.is_some_and(|a| a < FRESH)
        && let Some(text) = read()
    {
        return Ok(text);
    }
    let part = state.join("broadcast.part");
    let mut why = String::new();
    for back in [0.0, 86_400.0] {
        let (year, day) = day_of_year(unix() - back);
        let url = format!("{SERVER}/{year}/{day:03}/BRDC00WRD_S_{year}{day:03}0000_01D_MN.rnx.gz");
        let out = Command::new("curl")
            .args(["--fail", "--silent", "--show-error", "--max-time", "40"])
            .args(["--max-filesize", "8388608", "--output"])
            .arg(&part)
            .arg(&url)
            .stdin(Stdio::null())
            .output()
            .map_err(|e| format!("curl: {e}"))?;
        if out.status.success() {
            std::fs::rename(&part, &kept).map_err(|e| e.to_string())?;
            return read().ok_or("the ephemerides do not unpack".into());
        }
        why = String::from_utf8_lossy(&out.stderr).trim().to_string();
    }
    // Better old ones than none: they may still cover the next hour.
    read().ok_or(why)
}

fn load_crystal(state: &Path) -> Option<Crystal> {
    let text = std::fs::read_to_string(state.join("crystal")).ok()?;
    let mut v = text.split_whitespace().map(str::parse::<f64>);
    let c = Crystal {
        offset: v.next()?.ok()?,
        slope: v.next()?.ok()?,
    };
    (c.offset.abs() < 20_000.0 && c.slope.abs() < 5.0).then_some(c)
}

fn save_crystal(state: &Path, c: Crystal) {
    let part = state.join("crystal.part");
    let text = format!("{:.1} {:.5}\n", c.offset, c.slope);
    if std::fs::write(&part, text).is_ok() {
        let _ = std::fs::rename(part, state.join("crystal"));
    }
}

fn run(a: &Args) -> Result<(), String> {
    std::fs::create_dir_all(&a.state).map_err(|e| format!("{}: {e}", a.state.display()))?;
    let firmware = link::firmware(&a.library)?;
    let (send, orbits) = mpsc::channel();
    let state = a.state.clone();
    std::thread::spawn(move || {
        let _ = send.send(fetch(&state));
    });

    let mut tries = 0;
    let mut chip = loop {
        match link::Chip::start(&a.device, &firmware) {
            Ok(chip) => break chip,
            Err(e) if tries == 2 => return Err(e),
            Err(e) => log(format!("{e}, once more")),
        }
        tries += 1;
        std::thread::sleep(Duration::from_secs(1));
    };
    for (kind, data) in Engine::settings() {
        chip.send(kind, &data)?;
    }
    log("the core runs");

    let mut engine = Engine::new(unix(), load_crystal(&a.state).unwrap_or(CRYSTAL));
    let mut fixes = 0u32;
    let mut out = std::io::stdout();
    loop {
        if let Ok(got) = orbits.try_recv() {
            match got {
                Ok(text) => {
                    let week = engine.week();
                    let n = engine.orbits.add_rinex(&text, week);
                    log(format!("{n} ephemerides"));
                }
                Err(e) => log(format!("no ephemerides ({e}): the satellites send theirs")),
            }
        }
        let Some(frame) = chip.receive(engine::QUIET)? else {
            return Err("the core went quiet".into());
        };
        let Some((answer, report)) = engine.take(&frame, unix()) else {
            continue;
        };
        for (kind, data) in answer {
            chip.send(kind, &data)?;
        }
        if report.contains("fix ") {
            fixes += 1;
            if fixes % 60 == 30 {
                save_crystal(&a.state, engine.crystal);
            }
        }
        // The reader is gone: so is the reason to run.
        if out
            .write_all(report.as_bytes())
            .and_then(|()| out.flush())
            .is_err()
        {
            return Ok(());
        }
    }
}

/// Runs over a log of an earlier session: `TIME c KIND HEX` a line.
fn replay(path: &Path, rinex: Option<&Path>) -> Result<(), String> {
    let read = |p: &Path| std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()));
    let text = read(path)?;
    let mut engine: Option<Engine> = None;
    for line in text.lines() {
        let f: Vec<&str> = line.split(' ').collect();
        let [time, "c", kind, hex] = f[..] else {
            continue;
        };
        let (Ok(time), Ok(kind)) = (time.parse::<f64>(), u16::from_str_radix(kind, 16)) else {
            continue;
        };
        let data = (0..hex.len() / 2)
            .filter_map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).ok())
            .collect();
        if engine.is_none() {
            let mut e = Engine::new(time, CRYSTAL);
            if let Some(p) = rinex {
                let week = e.week();
                log(format!(
                    "{} ephemerides",
                    e.orbits.add_rinex(&read(p)?, week)
                ));
            }
            engine = Some(e);
        }
        let e = engine.as_mut().expect("made above");
        if let Some((_, report)) = e.take(&link::Frame { kind, data }, time) {
            print!("{report}");
        }
    }
    Ok(())
}
