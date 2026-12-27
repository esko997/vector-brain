//! Offline conversion only. Reads JSONL from stdin and writes one archive to stdout.
use std::io::{stdin, stdout, Write};

fn main() -> Result<(), String> {
    let epoch = std::env::args()
        .nth(1)
        .and_then(|a| a.parse::<u32>().ok())
        .ok_or("Usage: import_journey <map-epoch> < observations.jsonl > new.json")?;
    let mut output = std::io::BufWriter::new(stdout().lock());
    vector_brain::import_journey(epoch, stdin().lock(), &mut output)?;
    output.flush().map_err(|e| e.to_string())
}
