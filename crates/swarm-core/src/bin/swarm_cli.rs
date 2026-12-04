//! CLI and benchmark binary for swarm-core.

use std::env;

/// Supported CLI subcommands.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CliCommand {
    Demo,
    Bench { steps: usize },
}

/// Parse command-line arguments into a `CliCommand`.
pub fn parse_args<I>(args: I) -> Result<CliCommand, String>
where
    I: IntoIterator<Item = String>,
{
    let mut iter = args.into_iter().skip(1);
    match iter.next().as_deref() {
        Some("demo") | None => Ok(CliCommand::Demo),
        Some("bench") => {
            let steps = match iter.next() {
                Some(raw) => raw.parse::<usize>().map_err(|e| format!("invalid steps: {e}"))?,
                None => 100,
            };
            Ok(CliCommand::Bench { steps })
        }
        Some(other) => Err(format!("unknown subcommand: {other}")),
    }
}

fn main() {
    if let Err(err) = parse_args(env::args()) {
        eprintln!("{err}");
        std::process::exit(1);
    }
}
