use std::fs;
use std::path::PathBuf;

fn public_module_names() -> Vec<String> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("src/lib.rs");
    let text = fs::read_to_string(&path).expect("read lib.rs");
    text.lines()
        .filter_map(|line| {
            let rest = line.strip_prefix("pub mod ")?;
            let name = rest.strip_suffix(';')?;
            if name.contains(char::is_whitespace) {
                return None;
            }
            Some(name.to_string())
        })
        .collect()
}

#[test]
fn adjacent_public_modules_are_alphabetical() {
    let names = public_module_names();
    assert!(names.len() > 1, "expected public modules in lib.rs");
    assert!(
        !names.iter().any(|name| name == "test_alloc"),
        "test_alloc is not a public module"
    );
    for pair in names.windows(2) {
        assert!(
            pair[0] < pair[1],
            "pub mod {} is before pub mod {}",
            pair[0],
            pair[1]
        );
    }
}
