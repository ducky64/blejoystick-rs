//! Build-script helpers (feature `build`): compress vial.json for the Vial definition download.
//! The definition must match the backends' dimensions; nothing checks it.
//!
//! ```ignore
//! // build.rs
//! via_device::build::compress_definition_file("vial.json", "vial.json.lzma");
//! // firmware
//! static DEFINITION: &[u8] = via_device::include_definition!("vial.json.lzma");
//! ```

use std::io::Read;
use std::path::Path;

/// LZMA-compresses a definition, in the LZMA-alone format the Vial GUI decompresses
pub fn compress_definition(json: &[u8]) -> std::io::Result<Vec<u8>> {
    let options = xz2::stream::LzmaOptions::new_preset(9)?;
    let stream = xz2::stream::Stream::new_lzma_encoder(&options)?;
    let mut compressed = Vec::new();
    xz2::read::XzEncoder::new_stream(json, stream).read_to_end(&mut compressed)?;
    Ok(compressed)
}

/// For build scripts: compresses `json_path` into `$OUT_DIR/<out_name>`, for
/// [`crate::include_definition!`]. Panics with a build error.
pub fn compress_definition_file(json_path: impl AsRef<Path>, out_name: &str) {
    let json_path = json_path.as_ref();
    println!("cargo:rerun-if-changed={}", json_path.display());
    let fail = |e: std::io::Error| -> ! { panic!("{}: {e}", json_path.display()) };
    let compressed =
        compress_definition(&std::fs::read(json_path).unwrap_or_else(|e| fail(e))).unwrap_or_else(|e| fail(e));
    let out = Path::new(&std::env::var_os("OUT_DIR").expect("not run from a build script")).join(out_name);
    std::fs::write(out, compressed).unwrap_or_else(|e| fail(e));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lzma_alone_round_trip() {
        let json = br#"{"name":"test"}"#;
        let compressed = compress_definition(json).unwrap();
        assert_eq!(compressed[0], 0x5D); // LZMA-alone header: lc=3, lp=0, pb=2
        let stream = xz2::stream::Stream::new_lzma_decoder(u64::MAX).unwrap();
        let mut decompressed = Vec::new();
        xz2::read::XzDecoder::new_stream(&compressed[..], stream)
            .read_to_end(&mut decompressed)
            .unwrap();
        assert_eq!(decompressed, json);
    }
}
