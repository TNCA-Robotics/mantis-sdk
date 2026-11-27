fn main() -> std::io::Result<()> {
    println!("cargo:rerun-if-changed=../proto/hardware.proto");
    prost_build::compile_protos(&["../proto/hardware.proto"], &["../proto"])
}
