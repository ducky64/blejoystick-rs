//! Build-script helpers (feature `build`): embed vial.json for the Vial definition download.
//!
//! ```ignore
//! // build.rs
//! vial_device::build::generate_definition("vial.json", "vial");
//! // firmware
//! mod vial_def { vial_device::include_definition!("vial"); }
//! const _: () = assert!(vial_def::ROWS == MyKeymap::ROWS && vial_def::COLS == MyKeymap::COLS);
//! ```

use std::io::Read;
use std::path::Path;

use serde_json::Value;

/// Minifies and LZMA-compresses a vial.json definition, for Vial GUI
pub fn compress_definition(json: &str) -> Result<Vec<u8>, String> {
    let value: Value = serde_json::from_str(json).map_err(|e| format!("invalid JSON: {e}"))?;
    let minified = serde_json::to_vec(&value).map_err(|e| e.to_string())?;

    let options = xz2::stream::LzmaOptions::new_preset(9).map_err(|e| e.to_string())?;
    let stream = xz2::stream::Stream::new_lzma_encoder(&options).map_err(|e| e.to_string())?;
    let mut compressed = Vec::new();
    xz2::read::XzEncoder::new_stream(&minified[..], stream)
        .read_to_end(&mut compressed)
        .map_err(|e| e.to_string())?;
    Ok(compressed)
}

/// Matrix dimensions and encoder count declared by a definition
#[derive(Debug, PartialEq, Eq)]
pub struct Dimensions {
    pub rows: u8,
    pub cols: u8,
    pub encoders: u8,
}

pub fn dimensions(json: &str) -> Result<Dimensions, String> {
    let value: Value = serde_json::from_str(json).map_err(|e| format!("invalid JSON: {e}"))?;
    let dim = |key: &str| {
        value["matrix"][key].as_u64().and_then(|n| u8::try_from(n).ok()).ok_or(format!("missing matrix.{key}"))
    };
    // vial-gui's encoder legend, assuming KLE's default alignment: "idx,dir" first, "e" tenth
    let encoders = value["layouts"]["keymap"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_array)
        .flatten()
        .filter_map(Value::as_str)
        .filter_map(|legend| {
            let labels: Vec<&str> = legend.split('\n').collect();
            (labels.get(9) == Some(&"e")).then(|| labels[0].split(',').next()?.parse::<u8>().ok())?
        })
        .map(|index| index + 1)
        .max()
        .unwrap_or(0);
    Ok(Dimensions { rows: dim("rows")?, cols: dim("cols")?, encoders })
}

/// For build scripts: writes `$OUT_DIR/<name>.lzma` and `$OUT_DIR/<name>.rs` with `ROWS`, `COLS`,
/// `ENCODERS` and `DEFINITION`, for [`crate::include_definition!`]. Panics with a build error.
pub fn generate_definition(json_path: impl AsRef<Path>, name: &str) {
    let json_path = json_path.as_ref();
    println!("cargo:rerun-if-changed={}", json_path.display());
    let fail = |e: String| -> ! { panic!("{}: {e}", json_path.display()) };
    let json = std::fs::read_to_string(json_path).unwrap_or_else(|e| fail(e.to_string()));
    let compressed = compress_definition(&json).unwrap_or_else(|e| fail(e));
    let Dimensions { rows, cols, encoders } = dimensions(&json).unwrap_or_else(|e| fail(e));

    let out = Path::new(&std::env::var_os("OUT_DIR").expect("not run from a build script")).to_owned();
    std::fs::write(out.join(format!("{name}.lzma")), compressed).unwrap();
    let module = format!(
        "pub const ROWS: u8 = {rows};\n\
         pub const COLS: u8 = {cols};\n\
         pub const ENCODERS: u8 = {encoders};\n\
         pub static DEFINITION: &[u8] = include_bytes!(concat!(env!(\"OUT_DIR\"), \"/{name}.lzma\"));\n"
    );
    std::fs::write(out.join(format!("{name}.rs")), module).unwrap();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `LAYOUT_ENCODER`, from vial-gui
    /// [test_keyboard.py#L14-L16](https://github.com/vial-kb/vial-gui/blob/aef8222a2d0429a183b2ed692d5f9efcfd383f08/src/main/python/test/test_keyboard.py#L14-L16)
    const LAYOUT_ENCODER: &str = r#"{"name":"test","vendorId":"0x0000","productId":"0x1111","lighting":"none","matrix":{"rows":1,"cols":1},"layouts":{"keymap":[["0,0\n\n\n\n\n\n\n\n\ne","0,1\n\n\n\n\n\n\n\n\ne"],["0,0"]]}}"#;

    #[test]
    fn dimensions_with_encoder() {
        assert_eq!(dimensions(LAYOUT_ENCODER), Ok(Dimensions { rows: 1, cols: 1, encoders: 1 }));
    }

    #[test]
    fn compressed_round_trip() {
        let stream = xz2::stream::Stream::new_lzma_decoder(u64::MAX).unwrap();
        let mut json = Vec::new();
        xz2::read::XzDecoder::new_stream(&compress_definition(LAYOUT_ENCODER).unwrap()[..], stream)
            .read_to_end(&mut json)
            .unwrap();
        let expected: Value = serde_json::from_str(LAYOUT_ENCODER).unwrap();
        assert_eq!(serde_json::from_slice::<Value>(&json).unwrap(), expected);
    }
}
