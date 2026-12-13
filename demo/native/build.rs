fn main() {
    println!("cargo:rerun-if-changed=scenes");
    let dir = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    for file in std::fs::read_dir("scenes").unwrap() {
        let file = file.unwrap();
        let raw = std::fs::read(file.path()).unwrap();
        std::fs::write(
            dir.join(file.file_name()),
            miniz_oxide::deflate::compress_to_vec(&raw, 6),
        )
        .unwrap();
    }
}
