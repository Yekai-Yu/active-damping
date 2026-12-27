"""Compile protocol/axle.proto into src/active_damping/comms/axle_pb2.py."""

from __future__ import annotations

from pathlib import Path
import sys

from grpc_tools import protoc


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    proto_dir = root / "protocol"
    out_dir = root / "src" / "active_damping" / "comms"
    out_dir.mkdir(parents=True, exist_ok=True)

    args = [
        "grpc_tools.protoc",
        f"-I{proto_dir}",
        f"--python_out={out_dir}",
        str(proto_dir / "axle.proto"),
    ]
    rc = protoc.main(args)
    if rc != 0:
        print(f"protoc failed with exit code {rc}", file=sys.stderr)
    else:
        print(f"Compiled {proto_dir / 'axle.proto'} -> {out_dir / 'axle_pb2.py'}")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
