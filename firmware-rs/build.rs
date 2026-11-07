//! Selects the memory layout for the processor and checks the combination of the features.

use std::env;
use std::fs;
use std::path::PathBuf;

fn exactly_one(group: &str, features: &[&str]) {
    let found: Vec<&&str> = features
        .iter()
        .filter(|f| env::var(format!("CARGO_FEATURE_{}", f.to_uppercase().replace('-', "_"))).is_ok())
        .collect();
    if found.len() != 1 {
        panic!("Enable exactly one {group} feature of {features:?}, found {found:?}. See build.sh for all the valid combinations.");
    }
}

fn main() {
    exactly_one("protocol", &["candlelight", "slcan"]);
    exactly_one("processor", &["stm32g431", "stm32g473", "stm32g0b1"]);
    exactly_one(
        "board",
        &[
            "board-multiboard",
            "board-jhoinrch",
            "board-openlightlabs",
            "board-oleksii-solo",
            "board-oleksii-dual",
            "board-oleksii-can-bridge",
            "board-weact-v1",
            "board-weact-v2",
            "board-bigtreetech-u2c",
            "board-dsd-tech-c32a",
        ],
    );

    let mcu = if env::var("CARGO_FEATURE_STM32G431").is_ok() {
        "stm32g431"
    } else if env::var("CARGO_FEATURE_STM32G473").is_ok() {
        "stm32g473"
    } else {
        "stm32g0b1"
    };
    let source = format!("memory/{mcu}.x");
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::write(out.join("memory.x"), fs::read(&source).unwrap()).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed={source}");
    println!("cargo:rerun-if-changed=build.rs");
}
