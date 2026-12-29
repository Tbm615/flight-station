//! Packs the engine into the app, and gives the exe its icon.
use std::fs;
use std::hash::{DefaultHasher, Hasher};
use std::path::{Path, PathBuf};

fn walk(d: &Path, out: &mut Vec<PathBuf>) {
    let Ok(l) = fs::read_dir(d) else { return };
    for e in l.flatten().map(|e| e.path()) {
        let n = e.file_name().unwrap().to_string_lossy().to_string();
        if e.is_dir() {
            if !matches!(n.as_str(), "core" | "data" | "__pycache__" | "target") {
                walk(&e, out);
            }
        } else if !n.ends_with(".pyc") && n != "VERSION" {
            out.push(e);
        }
    }
}

fn entry(tar: &mut Vec<u8>, name: &str, data: &[u8]) {
    let mut h = [0u8; 512];
    let mut put = |at: usize, s: &str| h[at..at + s.len()].copy_from_slice(s.as_bytes());
    assert!(name.len() < 100, "{name}");
    put(0, name);
    put(100, if name.ends_with(".sh") { "0000755\0" } else { "0000644\0" });
    put(108, "0001750\0");
    put(116, "0001750\0");
    put(124, &format!("{:011o}\0", data.len()));
    put(136, "14000000000\0");
    put(148, "        ");
    put(156, "0");
    put(257, "ustar\x0000");
    let sum: u32 = h.iter().map(|b| *b as u32).sum();
    h[148..156].copy_from_slice(format!("{sum:06o}\0 ").as_bytes());
    tar.extend(h);
    tar.extend(data);
    tar.resize(tar.len().div_ceil(512) * 512, 0);
}

fn main() {
    let root = Path::new("../engine");
    println!("cargo:rerun-if-changed={}", root.display());
    let mut files = vec![];
    walk(root, &mut files);
    files.sort();
    let (mut tar, mut hash) = (vec![], DefaultHasher::new());
    for f in &files {
        println!("cargo:rerun-if-changed={}", f.display());
        let name = f.strip_prefix(root).unwrap().to_string_lossy().replace('\\', "/");
        let mut data = fs::read(f).unwrap();
        if !name.ends_with(".so") && data.contains(&b'\r') {
            data.retain(|b| *b != b'\r'); // a checkout on Windows may have changed the line ends
        }
        hash.write(name.as_bytes());
        hash.write(&data);
        entry(&mut tar, &name, &data);
    }
    if !files.iter().any(|f| f.ends_with("studio/flightcore.so")) {
        println!("cargo:warning=engine/studio/flightcore.so is missing: run engine/studio/core/build.sh first, or the engine will not start");
    }
    let v = format!("{}-{:08x}", env!("CARGO_PKG_VERSION"), hash.finish() as u32);
    entry(&mut tar, "studio/VERSION", v.as_bytes());
    tar.resize(tar.len() + 1024, 0);
    fs::write(PathBuf::from(std::env::var("OUT_DIR").unwrap()).join("engine.tar"), tar).unwrap();
    println!("cargo:rustc-env=ENGINE_VERSION={v}");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        let mut r = winresource::WindowsResource::new();
        r.set_icon("assets/icon.ico").set("ProductName", "Flight Station").set("FileDescription", "Flight Station");
        r.compile().unwrap();
    }
}
