"""Exercise the two boards' actual wire format without starting the camera."""

import ast
from pathlib import Path
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
vision = root / "STM32/Components/Vision"
entry = root / "K230/main.py"
# Importing main.py would start the camera. Compile only the two pure functions.
tree = ast.parse(entry.read_text(encoding="utf-8"))
tree.body = [fn for fn in tree.body if isinstance(fn, ast.FunctionDef)
             and fn.name in {"_clamp", "build_uart_packet"}]
scope = {"__builtins__": dict(max=max, min=min, int=int, round=round)}
exec(compile(tree, str(entry), "exec"), scope)
encode = scope["build_uart_packet"]

with tempfile.TemporaryDirectory() as work:
    checker = Path(work) / "decode"
    subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-I", str(vision),
                    str(vision / "mw_k230_protocol.c"), str(root / "tests/decode.c"),
                    "-o", str(checker)], check=True)

    def check(packet, expected):
        actual = subprocess.check_output([str(checker)], input=packet).decode().strip()
        if actual != expected:
            raise AssertionError(f"{packet!r}: {actual!r} != {expected!r}")

    sample = encode(12, 345, True, -12.5, -12.0, 56, 98, 4)
    check(sample, "12 345 1 -125 -120 56 98 4")
    check(encode(13, 380, False, 1, 1, 2, 0, 21), "13 380 0 0 0 0 0 21")
    check(encode(65536, 402, True, -150, 135, 2300, 105, -1),
          "0 402 1 -1200 1200 2000 100 0")
    check(sample.replace(b"345", b"346"), "CHECKSUM")
    check(sample[:-1], "LENGTH")
    print("5 UART checks passed")
