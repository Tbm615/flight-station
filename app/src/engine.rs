//! Starts the simulation engine: on Linux directly, on Windows inside WSL. The app carries the engine with it and
//! puts it in place when it is missing or older than the app.
use crate::net::{Event, Post, alive};
use std::io::Write;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

pub enum Step {
    Busy(String),
    Failed { text: String, setup: bool }, // setup: something has to be installed first
}

pub const VERSION: &str = env!("ENGINE_VERSION");
const FILES: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/engine.tar"));
const LOG: &str = "~/px4_worlds/studio/data/server.log";

/// A command on the Linux side. `--exec`: without it WSL lets a shell change the command first.
fn linux(distro: &str, script: &str) -> Command {
    let mut c;
    if cfg!(windows) {
        c = Command::new("wsl.exe");
        c.env("WSL_UTF8", "1");
        if !distro.is_empty() {
            c.args(["-d", distro]);
        }
        c.args(["--exec", "bash", "-c", script]);
    } else {
        c = Command::new("bash");
        c.args(["-c", script]);
    }
    hidden(&mut c);
    c
}

#[cfg(windows)]
fn hidden(c: &mut Command) {
    use std::os::windows::process::CommandExt;
    c.creation_flags(0x0800_0000); // no console window
}
#[cfg(not(windows))]
fn hidden(_: &mut Command) {}

fn run(distro: &str, script: &str, input: &[u8]) -> Result<String, String> {
    let mut p = linux(distro, script).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().map_err(|e| e.to_string())?;
    let mut i = p.stdin.take().unwrap();
    let data = input.to_vec();
    let w = thread::spawn(move || i.write_all(&data).is_ok());
    let o = p.wait_with_output().map_err(|e| e.to_string())?;
    let _ = w.join();
    let (out, err) = (String::from_utf8_lossy(&o.stdout).trim().to_string(), String::from_utf8_lossy(&o.stderr).trim().to_string());
    if o.status.success() { Ok(out) } else { Err(if err.is_empty() { out } else { err }) }
}

pub fn start(post: Post, distro: String) {
    thread::spawn(move || {
        if let Err((text, setup)) = bring_up(&post, distro) {
            post.send(Event::Engine(Step::Failed { text, setup }));
        }
    });
}

fn bring_up(post: &Post, mut distro: String) -> Result<(), (String, bool)> {
    let busy = |s: &str| post.send(Event::Engine(Step::Busy(s.into())));
    if alive() {
        return Ok(());
    }
    if cfg!(windows) {
        busy("Waking up Linux (WSL)");
        let list = list().map_err(|_| ("The simulation runs in Linux, and Windows Subsystem for Linux (WSL) is not installed on this computer.".to_string(), true))?;
        if distro.is_empty() || !list.contains(&distro) {
            let has = |d: &&String| run(d, "test -d ~/PX4-Autopilot", b"").is_ok();
            distro = list.iter().find(has).cloned().ok_or(("No Linux in WSL has PX4 installed yet.".to_string(), true))?;
        }
    }
    busy("Looking for PX4 and ROS 2");
    let need = run(&distro, "[ -x ~/PX4-Autopilot/build/px4_sitl_default/bin/px4 ] || echo 'PX4 (~/PX4-Autopilot, built for SITL)'; [ -f /opt/ros/jazzy/setup.bash ] || echo 'ROS 2 Jazzy'; [ -f ~/ws_px4/install/local_setup.bash ] || echo 'px4_msgs (~/ws_px4)'; command -v gz >/dev/null || [ -x /usr/bin/gz ] || [ -d /opt/ros/jazzy/opt/gz_tools_vendor ] || echo Gazebo", b"").map_err(|e| (format!("Linux does not answer. {e}"), false))?;
    if !need.is_empty() {
        return Err((format!("Not installed yet: {}.", need.replace('\n', ", ")), true));
    }
    let there = run(&distro, "cat ~/px4_worlds/studio/VERSION 2>/dev/null || true", b"").unwrap_or_default();
    if there != VERSION && std::env::var_os("FLIGHT_STATION_KEEP_ENGINE").is_none() {
        busy("Putting the engine in place");
        run(&distro, "mkdir -p ~/px4_worlds/studio/data && tar xf - -C ~/px4_worlds && chmod +x ~/px4_worlds/*.sh ~/px4_worlds/studio/*.sh", FILES).map_err(|e| (format!("The engine could not be copied. {e}"), false))?;
    }
    busy("Starting the engine");
    // On Windows this hidden process also keeps WSL awake for as long as the engine runs.
    let mut p = linux(&distro, &format!("mkdir -p ~/px4_worlds/studio/data; exec setsid ~/px4_worlds/studio/studio.sh > {LOG} 2>&1")).stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).spawn().map_err(|e| (e.to_string(), false))?;
    let t = Instant::now();
    while t.elapsed() < Duration::from_secs(90) {
        if alive() {
            return Ok(());
        }
        if !cfg!(windows) && t.elapsed() < Duration::from_secs(2) {
            // setsid may return at once on Linux
        } else if matches!(p.try_wait(), Ok(Some(_))) && !alive() {
            break;
        }
        thread::sleep(Duration::from_millis(250));
    }
    let log = run(&distro, &format!("tail -n 12 {LOG}"), b"").unwrap_or_default();
    Err((format!("The engine did not start.\n\n{log}"), false))
}

fn list() -> Result<Vec<String>, String> {
    let mut c = Command::new("wsl.exe");
    c.env("WSL_UTF8", "1").args(["-l", "-q"]);
    hidden(&mut c);
    let o = c.output().map_err(|e| e.to_string())?;
    let l: Vec<String> = String::from_utf8_lossy(&o.stdout).lines().map(|l| l.trim().trim_matches('\0').to_string()).filter(|l| !l.is_empty() && !l.starts_with("docker-desktop")).collect();
    if o.status.success() && !l.is_empty() { Ok(l) } else { Err("none".into()) }
}
