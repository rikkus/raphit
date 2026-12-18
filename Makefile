SHELL := /bin/bash

# Local toolchain lives under .tools in this workspace; if it is absent the
# commands fall back to whatever cargo/rust is on PATH.
CARGO := $(shell if [ -x .tools/cargo/bin/cargo ]; then echo "PATH=$(CURDIR)/.tools/cargo/bin:$$PATH CARGO_HOME=$(CURDIR)/.tools/cargo RUSTUP_HOME=$(CURDIR)/.tools/rustup cargo"; else echo cargo; fi)
PY := $(shell if [ -x "/Users/rik/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/bin/python3" ]; then echo "/Users/rik/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/bin/python3"; else echo python3; fi)

.PHONY: all build release test fmt clippy gallery check clean

all: test build

build:
	$(CARGO) build --workspace

release:
	$(CARGO) build --release --workspace

test:
	$(CARGO) test --workspace

fmt:
	$(CARGO) fmt --all

clippy:
	$(CARGO) clippy --workspace --all-targets

gallery: release
	$(PY) scripts/render_gallery.py

check:
	./scripts/check.sh

clean:
	$(CARGO) clean
