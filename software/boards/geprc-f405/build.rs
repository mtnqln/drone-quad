fn main() {
    println!("cargo:rerun-if-changed=memory.x");
    if std::env::var("TARGET").unwrap() == "thumbv7em-none-eabihf" {
        println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
        println!("cargo:rustc-link-arg=-Tlink.x");
    }
}
