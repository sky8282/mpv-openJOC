use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let hrtf_dir = manifest_dir.join("hrtf");
    println!("cargo:rerun-if-changed={}", hrtf_dir.display());

    let mut files: Vec<String> = Vec::new();
    if let Ok(entries) = fs::read_dir(&hrtf_dir) {
        for entry in entries.flatten() {
            let path = entry.path();
            if !path.is_file() {
                continue;
            }
            if let Some(name) = path.file_name().and_then(|s| s.to_str()) {
                if name.to_ascii_lowercase().ends_with(".jochrtf") {
                    println!("cargo:rerun-if-changed={}", path.display());
                    files.push(name.to_string());
                }
            }
        }
    }
    files.sort();

    let mut code = String::new();
    code.push_str("pub const EMBEDDED_HRTFS: &[(&str, &[u8])] = &[\n");
    for name in &files {
        code.push_str(&format!(
            "    ({:?}, include_bytes!(concat!(env!(\"CARGO_MANIFEST_DIR\"), \"/hrtf/\", {:?}))),\n",
            name, name
        ));
    }
    code.push_str("];\n\n");
    code.push_str(
r#"pub fn lookup_embedded_hrtf(query: Option<&str>) -> Option<(&'static str, &'static [u8])> {
    let q = query.map(|s| s.trim()).unwrap_or("");
    if q.is_empty() || q.eq_ignore_ascii_case("default") {
        if let Some(found) = EMBEDDED_HRTFS
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case("D2.jochrtf"))
        {
            return Some(*found);
        }
        return EMBEDDED_HRTFS.first().copied();
    }
    let normalized = q
        .rsplit(|c| c == '/' || c == '\\')
        .next()
        .unwrap_or(q);
    let q_stem = normalized
        .strip_suffix(".jochrtf")
        .or_else(|| normalized.strip_suffix(".JOCHRTF"))
        .unwrap_or(normalized);
    EMBEDDED_HRTFS
        .iter()
        .find(|(name, _)| {
            let stem = name.strip_suffix(".jochrtf").unwrap_or(name);
            name.eq_ignore_ascii_case(normalized) || stem.eq_ignore_ascii_case(q_stem)
        })
        .copied()
}

pub fn embedded_hrtf_names() -> String {
    EMBEDDED_HRTFS
        .iter()
        .map(|(name, _)| *name)
        .collect::<Vec<_>>()
        .join(", ")
}
"#
    );

    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::write(out_dir.join("embedded_hrtf.rs"), code).unwrap();

    let rosella_candidates = [
        manifest_dir.join("ac4ims").join("rosella"),
        manifest_dir.join("rosella"),
        manifest_dir.join("..").join("..").join("rosella"),
    ];
    let mut builtin_room: Option<PathBuf> = None;
    for dir in &rosella_candidates {
        println!("cargo:rerun-if-changed={}", dir.display());
        let p = dir.join("builtin.personalized_headphone");
        if p.is_file() {
            println!("cargo:rerun-if-changed={}", p.display());
            builtin_room = Some(p);
            break;
        }
    }
    let ims_room_code = match builtin_room {
        Some(p) => format!(
            "pub const EMBEDDED_IMS_BUILTIN: Option<&[u8]> = Some(include_bytes!({:?}));\n",
            p.to_string_lossy()
        ),
        None => "pub const EMBEDDED_IMS_BUILTIN: Option<&[u8]> = None;\n".to_string(),
    };
    fs::write(out_dir.join("embedded_ims_room.rs"), ims_room_code).unwrap();

    let ac4ims_dir = manifest_dir.join("ac4ims");
    let cpp_sources = [
        "bitstream.cpp",
        "asf.cpp",
        "envelopes.cpp",
        "extension.cpp",
        "transforms.cpp",
        "renderer.cpp",
        "room.cpp",
        "npz.cpp",
        "decoder.cpp",
        "foundation/mini_json.cpp",
        "ac4ims_capi.cpp",
    ];
    let headers = [
        "ac4ims_capi.h",
        "aspx.h",
        "aspx_tables.h",
        "asf_tables.h",
        "bits.h",
        "dsp.h",
        "ims_tables.h",
        "qmf_tables.h",
        "renderer.h",
        "table_types.h",
        "include/ac4ims/decoder.h",
        "foundation/mini_json.h",
        "bitstream/ac4_tables.h",
        "bitstream/asf_huffman_tables.h",
        "bitstream/aspx_huffman_tables.h",
        "bitstream/ims_huffman_tables.h",
    ];
    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let mut build = cc::Build::new();
    build
        .cpp(true)
        .std("c++20")
        .warnings(false)
        .include(&ac4ims_dir)
        .include(ac4ims_dir.join("include"));
    if target_os != "windows" {
        build.define("AC4IMS_ZLIB", None);
    }
    for src in &cpp_sources {
        let p = ac4ims_dir.join(src);
        println!("cargo:rerun-if-changed={}", p.display());
        build.file(p);
    }
    for hdr in &headers {
        let p = ac4ims_dir.join(hdr);
        println!("cargo:rerun-if-changed={}", p.display());
    }
    build.compile("ac4ims_core");
    if target_os != "windows" {
        println!("cargo:rustc-link-lib=z");
    }
}