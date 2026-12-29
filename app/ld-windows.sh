#!/bin/bash
# Links Windows programs with the linker that comes with Rust. The one of Ubuntu 24.04 (binutils 2.41) writes wrong
# addresses for thread-local data, and every program ends at once. gcc calls this in place of its own linker (-wrapper).
shift; a=()
while [ $# -gt 0 ]; do case "$1" in -plugin) shift;; -plugin-opt=*) ;; *) a+=("$1");; esac; shift; done
exec "$(ls "$(rustc --print sysroot)"/lib/rustlib/*/bin/rust-lld | head -1)" -flavor gnu "${a[@]}"
