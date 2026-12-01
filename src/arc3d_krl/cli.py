"""Command line: python -m arc3d_krl convert part.gcode --config config/mock_cell.toml"""

from __future__ import annotations

import argparse
import importlib
import sys
from pathlib import Path

from . import packs, robots
from .diagnostics import ConversionError
from .export import ExportBlocked, Mode, convert

EXIT_OK, EXIT_ERRORS, EXIT_BLOCKED = 0, 1, 2


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="arc3d-krl", description="NX G-code -> KUKA KRL (offline, unverified)")
    sub = parser.add_subparsers(dest="command", required=True)
    c = sub.add_parser("convert", help="convert a G-code file")
    c.add_argument("gcode", type=Path)
    c.add_argument("--config", type=Path, required=True)
    c.add_argument("--out", type=Path, default=Path("out"))
    c.add_argument("--mode", choices=[m.value for m in Mode], default=Mode.MOCK.value)
    c.add_argument("--name", help="KRL module name (default: A3D_<file stem>)")
    sub.add_parser("mcp", help="serve the converter to an AI assistant (MCP, stdio; docs/MCP.md)")
    args = parser.parse_args(argv)
    if args.command == "mcp":
        return _serve_mcp()
    # robots and torches imported as packs in the app (docs/PACKS.md) are valid catalog_id / torch_model here too
    robots.use_custom_library(packs.Library(packs.default_library_dir()))

    try:
        result = convert(args.gcode, args.config, args.out, Mode(args.mode), args.name)
    except ExportBlocked as exc:
        print("PRODUCTION EXPORT BLOCKED. Nothing was written.", file=sys.stderr)
        for r in exc.reasons:
            print(f"  - {r}", file=sys.stderr)
        return EXIT_BLOCKED
    except ConversionError as exc:
        name = args.config.name if exc.stage == "config" else args.gcode.name
        print(f"{exc.stage}: conversion failed, nothing was written.", file=sys.stderr)
        for d in exc.diagnostics:
            print(d.format(name), file=sys.stderr)
        return EXIT_ERRORS
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return EXIT_ERRORS

    for d in result.report["diagnostics"]:
        print(f"{args.gcode.name}:{d['line']}: {d['severity']} [{d['code']}] {d['message']}")
    print(f"MOCK / PREVIEW output (offline-generated, unverified KRL) -> {result.out_dir}")
    for f in result.files.values():
        print(f"  {f}")
    return EXIT_OK


def _serve_mcp() -> int:
    try:  # by name: the MCP SDK is optional and must not be pulled into the PyInstaller build
        server = importlib.import_module("arc3d_krl.mcp_server")
    except ImportError as exc:
        print(f"error: the MCP server needs the optional 'mcp' dependencies ({exc}).", file=sys.stderr)
        print('  pip install "arc3d-krl[mcp]"   (from a checkout: pip install -e ".[mcp]")', file=sys.stderr)
        return EXIT_ERRORS
    server.main()
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
