//! Lists a `.wpilog`'s entries: name, type, record count, metadata.
//!
//! `cargo run -p wpilog --example list_entries -- path/to/FRC_20261217_200610.wpilog`

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: list_entries <file.wpilog>");
    let log = wpilog::ParsedLog::from_file(&path).expect("read log");
    println!("extra header: {:?}", log.extra_header);
    for e in log.entries() {
        println!(
            "{:<70} {:<28} {:>7}  {}",
            e.name,
            e.type_name,
            e.records.len(),
            e.metadata
        );
    }
}
