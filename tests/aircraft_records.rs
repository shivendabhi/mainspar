//! Checks the published records in `data/aircraft/`.

use std::path::Path;

use toml::{Table, Value};

/// Paths of the values in `table` that do not name a page.
fn without_page(table: &Table, path: &str) -> Vec<String> {
    let mut missing = Vec::new();
    for (key, entry) in table {
        let path = format!("{path}/{key}");
        match entry {
            Value::Table(entry) if entry.contains_key("value") => {
                if !entry.contains_key("page") {
                    missing.push(path);
                }
            }
            Value::Table(inner) => missing.extend(without_page(inner, &path)),
            _ => {}
        }
    }
    missing
}

#[test]
fn every_value_names_its_source_and_page() {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("data/aircraft");
    let mut missing = Vec::new();
    let mut aircraft = 0;
    for entry in std::fs::read_dir(folder).unwrap() {
        let entry = entry.unwrap();
        let name = entry.file_name().into_string().unwrap();
        for file in ["inputs.toml", "measured.toml"] {
            let path = entry.path().join(file);
            let text = std::fs::read_to_string(path).unwrap();
            let record: Table = text
                .parse()
                .unwrap_or_else(|e| panic!("{name}/{file}: {e}"));
            missing.extend(without_page(&record, &format!("{name}/{file}")));
            if file == "inputs.toml" && !record.contains_key("source") {
                missing.push(format!("{name}/{file}/source"));
            }
        }
        aircraft += 1;
    }
    assert!(aircraft > 0);
    assert!(missing.is_empty(), "{missing:#?}");
}

/// The reports belong to their authors. This project publishes numbers from them,
/// with a link and a page, and never the documents.
#[test]
fn the_data_folder_holds_no_reports() {
    let mut folders = vec![Path::new(env!("CARGO_MANIFEST_DIR")).join("data")];
    while let Some(folder) = folders.pop() {
        for entry in std::fs::read_dir(folder).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                folders.push(path);
            } else {
                assert_eq!(path.extension().unwrap(), "toml", "{}", path.display());
            }
        }
    }
}
