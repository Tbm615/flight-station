//! The line to the simulation engine: a WebSocket for commands and live data, plain HTTP for files. Both only on this computer.
use serde_json::Value;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::Path;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread;
use std::time::Duration;

pub enum Event {
    Online,
    Offline,
    Json(Value),
    Piece(Vec<u8>),   // a piece of the scanned map
    Picture(Vec<u8>), // JPEG from the camera of the drone
    World(String, Result<Vec<u8>, String>),
    Ship(String, Result<Vec<u8>, String>),
    Thumb(String, Vec<u8>),
    Sent(u64, Result<Value, String>), // an upload has finished
    Engine(crate::engine::Step),
}

pub struct Net {
    pub events: Receiver<Event>,
    pub post: Post,
    out: Sender<String>,
}

/// Puts an event in the queue and wakes the window up.
#[derive(Clone)]
pub struct Post(Sender<Event>, eframe::egui::Context);

impl Post {
    pub fn send(&self, e: Event) {
        let _ = self.0.send(e);
        self.1.request_repaint();
    }
    pub fn wake(&self) {
        self.1.request_repaint();
    }
}

pub fn port() -> u16 {
    std::env::var("FLIGHT_STATION_PORT").ok().and_then(|p| p.parse().ok()).unwrap_or(8717)
}

fn dial() -> std::io::Result<TcpStream> {
    let s = TcpStream::connect_timeout(&SocketAddr::from(([127, 0, 0, 1], port())), Duration::from_millis(1500))?;
    s.set_nodelay(true)?;
    Ok(s)
}

pub fn alive() -> bool {
    get("/hello").is_ok()
}

impl Net {
    pub fn new(ctx: &eframe::egui::Context) -> Net {
        let ((tx, events), (out, orders)) = (channel(), channel());
        let post = Post(tx, ctx.clone());
        let p = post.clone();
        thread::spawn(move || {
            loop {
                if let Ok(s) = dial() {
                    let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
                    talk(s, &p, &orders);
                }
                p.send(Event::Offline);
                thread::sleep(Duration::from_millis(700));
            }
        });
        Net { events, post, out }
    }

    pub fn send(&self, v: Value) {
        let _ = self.out.send(v.to_string());
    }

    pub fn world(&self, key: String) {
        let p = self.post.clone();
        thread::spawn(move || {
            let r = get(&format!("/mesh/{key}"));
            p.send(Event::World(key, r));
        });
    }

    pub fn ship(&self, key: String) {
        let p = self.post.clone();
        thread::spawn(move || {
            let r = get(&format!("/drone/{key}"));
            p.send(Event::Ship(key, r));
        });
    }

    pub fn thumb(&self, key: String, path: String) {
        let p = self.post.clone();
        thread::spawn(move || p.send(Event::Thumb(key, get(&path).unwrap_or_default())));
    }

    /// For maps that have no picture yet: gives the engine one.
    pub fn thumb_sender(&self) -> impl Fn(String, Vec<u8>) + Send + 'static + use<> {
        let p = self.out.clone();
        move |key, jpeg| {
            if http("POST", &format!("/thumb/{key}"), "image/jpeg", jpeg.len() as u64, &mut &jpeg[..]).is_ok() {
                let _ = p.send(r#"{"op":"reload"}"#.into());
            }
        }
    }

    /// Lets the user save the template for planners of their own.
    pub fn template(&self) {
        thread::spawn(|| {
            if let (Ok(b), Some(f)) = (get("/template.py"), rfd::FileDialog::new().set_file_name("my_planner.py").save_file()) {
                let _ = std::fs::write(f, b);
            }
        });
    }

    /// Sends a file; the answer comes back as Event::Sent with this id.
    pub fn upload(&self, id: u64, kind: &'static str, fields: Vec<(&'static str, String)>, file: std::path::PathBuf) {
        let p = self.post.clone();
        thread::spawn(move || p.send(Event::Sent(id, upload(kind, &fields, &file))));
    }
}

fn talk(s: TcpStream, p: &Post, orders: &Receiver<String>) {
    use tungstenite::{Error, Message};
    let raw = s.try_clone();
    let Ok((mut ws, _)) = tungstenite::client(format!("ws://127.0.0.1:{}/ws", port()), s) else { return };
    let Ok(raw) = raw else { return };
    while orders.try_recv().is_ok() {} // what was asked before the connection is out of date
    let _ = raw.set_read_timeout(Some(Duration::from_millis(5)));
    p.send(Event::Online);
    loop {
        let mut some = false;
        while let Ok(o) = orders.try_recv() {
            if ws.write(Message::text(o)).is_err() {
                return;
            }
            some = true;
        }
        if some && ws.flush().is_err() {
            return;
        }
        match ws.read() {
            Ok(Message::Text(t)) => {
                if let Ok(v) = serde_json::from_str(&t) {
                    p.send(Event::Json(v));
                }
            }
            Ok(Message::Binary(b)) if b.len() > 1 => p.send(if b[0] == 1 { Event::Piece(b.to_vec()) } else { Event::Picture(b[1..].to_vec()) }),
            Ok(_) => {}
            Err(Error::Io(e)) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(_) => return,
        }
    }
}

// ---- files over HTTP/1.1, as little of it as this needs

fn http(method: &str, path: &str, kind: &str, len: u64, body: &mut dyn Read) -> Result<Vec<u8>, String> {
    let go = |body: &mut dyn Read| -> std::io::Result<(u16, Vec<u8>)> {
        let mut s = dial()?;
        s.set_read_timeout(Some(Duration::from_secs(120)))?;
        let host = format!("127.0.0.1:{}", port());
        write!(s, "{method} {path} HTTP/1.1\r\nHost: {host}\r\nOrigin: http://{host}\r\nConnection: close\r\n")?;
        if method == "POST" {
            write!(s, "Content-Type: {kind}\r\nContent-Length: {len}\r\n")?;
        }
        s.write_all(b"\r\n")?;
        std::io::copy(body, &mut s)?;
        let mut all = vec![];
        s.read_to_end(&mut all)?;
        let cut = all.windows(4).position(|w| w == b"\r\n\r\n").ok_or(std::io::ErrorKind::InvalidData)?;
        let head = String::from_utf8_lossy(&all[..cut]).to_ascii_lowercase();
        let code = head.split(' ').nth(1).and_then(|c| c.parse().ok()).unwrap_or(0);
        let mut data = all.split_off(cut + 4);
        if head.contains("transfer-encoding: chunked") {
            data = unchunk(&data);
        }
        Ok((code, data))
    };
    match go(body) {
        Ok((200, d)) => Ok(d),
        Ok((code, d)) => Err(serde_json::from_slice::<Value>(&d).ok().and_then(|v| v["error"].as_str().map(String::from)).unwrap_or(format!("The engine answered {code}."))),
        Err(e) => Err(format!("No answer from the engine: {e}")),
    }
}

fn unchunk(mut d: &[u8]) -> Vec<u8> {
    let mut out = vec![];
    while let Some(e) = d.windows(2).position(|w| w == b"\r\n") {
        let n = std::str::from_utf8(&d[..e]).ok().and_then(|s| usize::from_str_radix(s.split(';').next().unwrap_or("").trim(), 16).ok()).unwrap_or(0);
        if n == 0 || d.len() < e + 2 + n {
            break;
        }
        out.extend_from_slice(&d[e + 2..e + 2 + n]);
        d = d.get(e + 4 + n..).unwrap_or(&[]);
    }
    out
}

pub fn get(path: &str) -> Result<Vec<u8>, String> {
    http("GET", path, "", 0, &mut std::io::empty())
}

fn upload(kind: &str, fields: &[(&str, String)], file: &Path) -> Result<Value, String> {
    let f = std::fs::File::open(file).map_err(|e| format!("Cannot read {}: {e}", file.display()))?;
    let size = f.metadata().map_err(|e| e.to_string())?.len();
    let edge = "----flight-station-7c1d0e5f2b";
    let name = file.file_name().unwrap_or_default().to_string_lossy().replace(['"', '\r', '\n'], "_");
    let mut head = String::new();
    for (k, v) in fields {
        head += &format!("--{edge}\r\nContent-Disposition: form-data; name=\"{k}\"\r\n\r\n{v}\r\n");
    }
    head += &format!("--{edge}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"{name}\"\r\nContent-Type: application/octet-stream\r\n\r\n");
    let tail = format!("\r\n--{edge}--\r\n");
    let len = head.len() as u64 + size + tail.len() as u64;
    let r = http("POST", &format!("/upload/{kind}"), &format!("multipart/form-data; boundary={edge}"), len, &mut head.as_bytes().chain(f.take(size)).chain(tail.as_bytes()))?;
    serde_json::from_slice::<Value>(&r).map(|v| v["key"].clone()).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    /// Needs an engine that runs: FS_KIND=map FS_FILE=room.stl cargo test -- --ignored --nocapture
    #[test]
    #[ignore]
    fn sends_a_file() {
        let e = |k: &str| std::env::var(k).unwrap_or_default();
        let kind = if e("FS_KIND") == "map" { "map" } else { "algorithm" };
        let r = super::upload(kind, &[("name", "Upload test".into()), ("scale", "1".into()), ("up", "z".into()), ("ground", "1".into())], e("FS_FILE").as_ref());
        println!("{r:?}");
        assert!(r.is_ok());
    }
}
