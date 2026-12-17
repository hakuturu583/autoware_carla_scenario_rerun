"""Copy Rerun and a few of its dependencies, rewritten for wasm32-unknown-emscripten.

Rerun treats `target_arch = "wasm32"` as "a browser, through wasm-bindgen":
time from `web_time` (JS `Date`), gRPC through `tonic-web-wasm-client`, no
filesystem. Emscripten is wasm32 too, but it is a POSIX platform with a libc,
a filesystem and `std::time`, and none of the wasm-bindgen glue works there.
This rewrites every `target_arch = "wasm32"` / `target_family = "wasm"`
predicate of the Rerun crates and of tokio (sources and Cargo.toml target
tables) to `all(..., target_os = "unknown")`, so that on Emscripten they take
the native path, and makes mio and tokio's `net` build there (FIXUPS). The
network code is only compiled: Rerun's gRPC client is never started by a file
sink.

    python tools/pyodide/vendor_rerun.py OUT_DIR CONFIG

The crates come from cargo's registry (fetched by `cargo metadata`). Writes
CONFIG, a cargo config whose `[patch.crates-io]` table points at the copies
(`tools/pyodide/build.sh` passes `.cargo/config.toml`).
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

PATTERN = re.compile(r'target_(arch|family) = "(wasm32|wasm)"')

# Rewritten with PATTERN.
REWRITE = (
    "rerun", "tokio", "ehttp", "async-channel", "event-listener", "event-listener-strategy",
    "jsonwebtoken", "opentelemetry", "opentelemetry_sdk", "opentelemetry-proto",
)

# crate -> [(file, old, new)]: each `old` must be found.
FIXUPS: dict[str, list[tuple[str, str, str]]] = {
    "mio": [
        # mio refuses every wasm target but WASI. Emscripten has poll(2) and
        # pipe(2): built with `--cfg mio_unsupported_force_poll_poll --cfg
        # mio_unsupported_force_waker_pipe` (build.sh) it works.
        (
            "src/lib.rs",
            '#[cfg(all(target_family = "wasm", not(target_os = "wasi")))]\n'
            'compile_error!("This wasm target is unsupported by mio. '
            'If using Tokio, disable the net feature.");\n',
            "",
        ),
        # accept(2) then fcntl(2), as on the platforms without accept4(2).
        (
            "src/sys/unix/tcp.rs",
            '        target_os = "wasi",\n        target_os = "horizon",\n',
            '        target_os = "wasi",\n        target_os = "horizon",\n'
            '        target_os = "emscripten",\n',
        ),
    ],
    "ring": [
        # SystemRandom through getrandom, which reads getentropy(3) there.
        (
            "src/rand.rs",
            '    target_os = "vita",\n    target_os = "windows",\n',
            '    target_os = "vita",\n    target_os = "windows",\n'
            '    target_os = "emscripten",\n',
        ),
    ],
    "tokio": [
        # No SO_PEERCRED: the peer's credentials are unknown.
        (
            "src/net/unix/ucred.rs",
            '    target_os = "vita",\n    target_os = "hurd"\n',
            '    target_os = "vita",\n    target_os = "hurd",\n'
            '    target_os = "emscripten"\n',
        ),
    ],
}


def rewrite(text: str) -> str:
    return PATTERN.sub(lambda m: f'all({m.group(0)}, target_os = "unknown")', text)


def wanted(name: str) -> bool:
    return name.startswith("re_") or name in REWRITE or name in FIXUPS


def vendor(out: Path, done: dict[str, str]) -> bool:
    """Copy what the current graph needs and is not copied yet; True if any."""
    meta = json.loads(
        subprocess.check_output(
            ["cargo", "metadata", "--format-version", "1",
             "--filter-platform", "wasm32-unknown-emscripten", "--features", "python"]
        )
    )
    added = False
    for pkg in meta["packages"]:
        name = pkg["name"]
        if name in done or not wanted(name):
            continue
        if not (pkg.get("source") or "").startswith("registry+"):
            continue
        src = Path(pkg["manifest_path"]).parent
        dst = out / f"{name}-{pkg['version']}"
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(src, dst)
        if name.startswith("re_") or name in REWRITE:
            for f in dst.rglob("*"):
                if f.suffix in (".rs", ".toml") and f.is_file():
                    text = f.read_text()
                    new = rewrite(text)
                    if new != text:
                        f.write_text(new)
        for rel, old, new in FIXUPS.get(name, []):
            f = dst / rel
            text = f.read_text()
            if old not in text:
                sys.exit(f"{name} {pkg['version']}: {rel} has changed, fix FIXUPS")
            f.write_text(text.replace(old, new))
        done[name] = str(dst)
        added = True
    return added


def main() -> None:
    out = Path(sys.argv[1]).resolve()
    config = Path(sys.argv[2])
    # A configuration the project already had: kept, with the table after it.
    base = Path(sys.argv[3]).read_text() if len(sys.argv) > 3 else ""
    if base and not base.endswith("\n"):
        base += "\n"
    done: dict[str, str] = {}
    # The rewritten crates can need others (ehttp's native backend): go on
    # until the patched graph needs nothing new.
    while True:
        config.write_text(
            base
            + "# Generated by tools/pyodide/vendor_rerun.py.\n[patch.crates-io]\n"
            + "".join(f'{n} = {{ path = "{p}" }}\n' for n, p in sorted(done.items()))
        )
        if not vendor(out, done):
            break
    print(config.read_text(), end="")


if __name__ == "__main__":
    main()
