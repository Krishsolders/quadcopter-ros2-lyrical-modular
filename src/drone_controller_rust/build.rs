use std::env;
use std::path::Path;

fn main() {
    let ament_prefix = env::var("AMENT_PREFIX_PATH").unwrap_or_else(|_| "/opt/ros/lyrical".into());
    for prefix in ament_prefix.split(':') {
        let lib_dir = Path::new(prefix).join("lib");
        if lib_dir.exists() {
            println!("cargo:rustc-link-search=native={}", lib_dir.display());
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib_dir.display());
        }
    }
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
}
