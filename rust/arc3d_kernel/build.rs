//! Compiles a hash of the kernel's own source into the module (arc3d_kernel.SOURCE_HASH), so that
//! arc3d_krl/kernel.py and packaging/arc3d.spec can tell a kernel built from this source tree from
//! one built from another (a stale build). kernel.py's source_hash() computes the same: SHA-256 over
//! these files in this order, each as its path, a zero byte, its text with CRLF read as LF, a zero
//! byte (so a checkout with Windows line ends gives the same hash).

use sha2::{Digest, Sha256};
use std::fs;
use std::path::Path;

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut files: Vec<String> = ["Cargo.toml", "Cargo.lock", "build.rs", "pyproject.toml"].iter().map(|s| s.to_string()).collect();
    let mut src: Vec<String> = fs::read_dir(root.join("src"))
        .expect("src/ of the kernel")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".rs"))
        .collect();
    src.sort();
    files.extend(src.into_iter().map(|n| format!("src/{n}")));
    let mut h = Sha256::new();
    for f in &files {
        let text = fs::read(root.join(f)).unwrap_or_else(|e| panic!("{f}: {e}"));
        let mut norm = Vec::with_capacity(text.len());
        let mut i = 0;
        while i < text.len() {
            if text[i] == b'\r' && i + 1 < text.len() && text[i + 1] == b'\n' {
                i += 1;
                continue;
            }
            norm.push(text[i]);
            i += 1;
        }
        h.update(f.as_bytes());
        h.update([0u8]);
        h.update(&norm);
        h.update([0u8]);
        println!("cargo:rerun-if-changed={f}");
    }
    println!("cargo:rerun-if-changed=src");
    let hex: String = h.finalize().iter().map(|b| format!("{b:02x}")).collect();
    println!("cargo:rustc-env=ARC3D_KERNEL_SOURCE={hex}");
}
