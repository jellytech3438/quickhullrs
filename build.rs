use std::{env, path::PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=QHULL_INCLUDE_DIR");
    println!("cargo:rerun-if-changed=src/qhull_context.c");

    let manifest_dir =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("Cargo sets CARGO_MANIFEST_DIR"));
    let include_dir = env::var_os("QHULL_INCLUDE_DIR")
        .map(PathBuf::from)
        .map(|path| {
            if path.join("libqhull_r.h").is_file() {
                path
            } else {
                path.join("libqhull_r")
            }
        })
        .or_else(|| {
            [
                manifest_dir.join("qhull-install/include/libqhull_r"),
                manifest_dir.join("qhull-8.1-alpha1/src/libqhull_r"),
            ]
            .into_iter()
            .find(|path| path.join("libqhull_r.h").is_file())
        })
        .expect(
            "Qhull headers not found; set QHULL_INCLUDE_DIR to the directory containing libqhull_r.h",
        );

    if !include_dir.join("libqhull_r.h").is_file() {
        panic!(
            "Qhull header not found in {}; set QHULL_INCLUDE_DIR to the directory containing libqhull_r.h",
            include_dir.display()
        );
    }

    cc::Build::new()
        .file("src/qhull_context.c")
        .include(include_dir)
        .warnings(true)
        .compile("qhull_context");
}
