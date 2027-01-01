// sense/vsense.cpp with the firmware's headers beside it, by the host's C++ compiler (CXX, else c++) and ar.
use std::{env, path::PathBuf, process::Command};
fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let src = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap()).join("../sense");
    for f in ["vsense.cpp", "vsense.h", "fw/lights.h", "fw/light_code.h", "fw/link_proto.h"] { println!("cargo:rerun-if-changed={}", src.join(f).display()); }
    let cxx = env::var("CXX").unwrap_or_else(|_| "c++".into());
    let obj = out.join("vsense.o");
    let ok = Command::new(&cxx).args(["-std=c++17", "-O2", "-fPIC", "-c"]).arg(src.join("vsense.cpp")).arg("-o").arg(&obj).status().expect("a C++ compiler (CXX or c++)").success();
    assert!(ok, "{cxx} could not compile sense/vsense.cpp");
    let lib = out.join("libvsense_c.a");
    let _ = std::fs::remove_file(&lib);
    assert!(Command::new("ar").arg("crs").arg(&lib).arg(&obj).status().expect("ar").success(), "ar could not make the library");
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=vsense_c");
    println!("cargo:rustc-link-lib={}", if cfg!(target_os = "macos") { "c++" } else { "stdc++" });
}
