//! Compiles `proto/apsis.proto` with `protox` (pure Rust, no `protoc`) into `tonic-prost-build` (ADR 0046).

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let descriptors = protox::compile(["proto/apsis.proto"], ["proto"])?;
    tonic_prost_build::configure().compile_fds(descriptors)?;
    println!("cargo:rerun-if-changed=proto/apsis.proto");
    Ok(())
}
