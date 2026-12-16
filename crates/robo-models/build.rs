//! Puts every file of `catalog/` into the program.

use std::fmt::Write;

fn main() {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog");
    println!("cargo::rerun-if-changed={folder}");
    let mut files: Vec<_> = std::fs::read_dir(folder)
        .expect("the catalog folder exists")
        .map(|e| e.expect("readable").path())
        .filter(|p| p.extension().is_some_and(|e| e == "toml"))
        .collect();
    files.sort();
    let mut code = String::from("&[\n");
    for f in files {
        let id = f
            .file_stem()
            .expect("has a name")
            .to_string_lossy()
            .into_owned();
        let path = f.canonicalize().expect("exists");
        writeln!(code, "({id:?}, include_str!({path:?})),").expect("fits in memory");
    }
    code.push(']');
    let out = std::env::var("OUT_DIR").expect("set by cargo");
    std::fs::write(format!("{out}/catalog.rs"), code).expect("can write");
}
