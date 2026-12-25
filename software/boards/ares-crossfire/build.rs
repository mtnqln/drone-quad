fn main() {
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=device.x");
    if std::env::var("TARGET").as_deref() == Ok("thumbv7m-none-eabi") {
        println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
        println!("cargo:rustc-link-arg=-Tlink.x");
    }
}
