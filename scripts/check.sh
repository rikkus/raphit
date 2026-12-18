#!/usr/bin/env bash
# Run the full local verification suite.
set -euo pipefail
cd "$(dirname "$0")/.."

if [ -x ".tools/cargo/bin/cargo" ]; then
  export PATH="$PWD/.tools/cargo/bin:$PATH"
  export CARGO_HOME="$PWD/.tools/cargo"
  export RUSTUP_HOME="$PWD/.tools/rustup"
fi

echo "== rustfmt (check) =="
cargo fmt --all -- --check

echo "== cargo test (default; includes all layout family suites) =="
cargo test --workspace

echo "== cargo build --release =="
cargo build --release -p raphit-cli

echo "== all 32 gallery entries via the manifest test (release) =="
cargo test --release -p raphit --test gallery_manifest -- --ignored --nocapture

echo "== quick CLI integration checks =="
./target/release/raphit list | tail -3
./target/release/raphit audit testdata/graphml/examples/layout/tree1.graphml
echo "All local checks passed."
