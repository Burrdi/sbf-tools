fn main() {
    // MSVC otherwise omits libFuzzer's main from the static archive for a
    // no_main target when running an uninstrumented local smoke test.
    if std::env::var("CARGO_CFG_TARGET_ENV").as_deref() == Ok("msvc") {
        println!("cargo:rustc-link-arg-bin=stream=/INCLUDE:main");
    }
}
