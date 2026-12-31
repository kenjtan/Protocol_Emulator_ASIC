#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""SISTER v1.2.2 Capture SRAM Log Analyzer.

Decodes 16-bit Capture SRAM records (`{1b type, 7b dt_sat, 8b payload}`)
produced by `sister_sniffer`, handling `TAG=0xFF` timestamp wraps and
prescaler settings (`/1`, `/8`, `/64`, `/512`).
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
from typing import Any, Sequence

WRAP_TAG = 0xFF
DT_SAT_MAX = 127

# Mapping between CAP_CTRL[9:8] 2-bit code and prescaler divisor.
PRESCALER_DIVS: dict[int, int] = {
    0: 1,
    1: 8,
    2: 64,
    3: 512,
}
PRESCALER_CODES: dict[int, int] = {v: k for k, v in PRESCALER_DIVS.items()}


def prescaler_from_code(code: int) -> int:
    """Convert `CAP_CTRL[9:8]` 2-bit prescaler code (0..3) to divisor (1, 8, 64, 512)."""
    if code not in PRESCALER_DIVS:
        raise ValueError(f"prescaler code must be in 0..3, got {code}")
    return PRESCALER_DIVS[code]


def decode_record(word: int) -> dict[str, Any]:
    """Decode a single 16-bit Capture SRAM word without timestamp accumulation."""
    if not isinstance(word, int) or not (0 <= word <= 0xFFFF):
        raise ValueError(f"Capture record must be a 16-bit unsigned int (0..0xFFFF), got {word!r}")

    rec_type = (word >> 15) & 0x1
    dt_raw = (word >> 8) & 0x7F
    payload = word & 0xFF

    if rec_type == 0:
        kind = "edge"
    elif payload == WRAP_TAG:
        kind = "wrap"
    else:
        kind = "cap"

    return {
        "raw": word,
        "type": rec_type,
        "kind": kind,
        "dt_raw": dt_raw,
        "payload": payload,
    }


def decode_capture(
    words: Sequence[int],
    prescaler: int = 1,
    clk_hz: float = 60_000_000.0,
    fold_wraps: bool = True,
) -> list[dict[str, Any]]:
    """Decode a sequence of 16-bit Capture SRAM words into timestamped events.

    Args:
        words: Sequence of 16-bit raw Capture SRAM records.
        prescaler: Prescaler divisor in ``{1, 8, 64, 512}``. Use
            ``prescaler_from_code(code)`` if converting from ``CAP_CTRL[9:8]``.
        clk_hz: System clock frequency in Hz (default 60 MHz).
        fold_wraps: When ``True`` (default), ``type==1, payload==0xFF`` wrap
            markers are folded into the timestamp and delta of the following
            non-wrap event and omitted from the returned list. When ``False``,
            wrap markers are emitted with ``kind == "wrap"``.

    Returns:
        List of event dictionaries with keys:
        ``index``, ``raw``, ``type``, ``kind``, ``payload``, ``dt_raw``,
        ``dt_ticks``, ``dt_cycles``, ``t_ticks``, ``t_cycles``, ``t_ns``,
        ``saturated``, ``wraps_folded``.
    """
    if prescaler not in PRESCALER_CODES:
        raise ValueError(
            f"prescaler must be one of {tuple(PRESCALER_CODES.keys())}, got {prescaler!r} "
            f"(use prescaler_from_code() for CAP_CTRL[9:8] codes 0..3)"
        )
    if clk_hz <= 0:
        raise ValueError(f"clk_hz must be > 0, got {clk_hz}")

    events: list[dict[str, Any]] = []
    t_ticks = 0
    pending_wrap_ticks = 0
    pending_wraps = 0

    for idx, word in enumerate(words):
        rec = decode_record(word)
        dt_raw = rec["dt_raw"]
        kind = rec["kind"]

        if kind == "wrap" and fold_wraps:
            pending_wrap_ticks += dt_raw
            pending_wraps += 1
            continue

        dt_ticks = pending_wrap_ticks + dt_raw
        t_ticks += dt_ticks
        dt_cycles = dt_ticks * prescaler
        t_cycles = t_ticks * prescaler
        t_ns = (t_cycles * 1_000_000_000.0) / clk_hz

        events.append(
            {
                "index": idx,
                "raw": rec["raw"],
                "type": rec["type"],
                "kind": kind,
                "payload": rec["payload"],
                "dt_raw": dt_raw,
                "dt_ticks": dt_ticks,
                "dt_cycles": dt_cycles,
                "t_ticks": t_ticks,
                "t_cycles": t_cycles,
                "t_ns": t_ns,
                "saturated": (kind != "wrap") and (dt_raw == DT_SAT_MAX),
                "wraps_folded": pending_wraps if fold_wraps else 0,
            }
        )
        pending_wrap_ticks = 0
        pending_wraps = 0

    return events


def format_timeline(events: Sequence[dict[str, Any]]) -> str:
    """Format decoded capture events as a human-readable ASCII table."""
    lines = [
        f"{'IDX':>3}  {'T_NS':>12}  {'T_CYC':>10}  {'DT_CYC':>8}  {'KIND':<4}  {'PAYLOAD':<10}  {'FLAGS'}"
    ]
    for ev in events:
        payload_str = (
            f"0x{ev['payload']:02X} ({ev['payload']:08b})"
            if ev["kind"] == "edge"
            else f"0x{ev['payload']:02X}"
        )
        flags: list[str] = []
        if ev["saturated"]:
            flags.append("SAT")
        if ev["wraps_folded"]:
            flags.append(f"WRAPS={ev['wraps_folded']}")
        lines.append(
            f"{ev['index']:>3}  {ev['t_ns']:>12.2f}  {ev['t_cycles']:>10}  "
            f"{ev['dt_cycles']:>8}  {ev['kind']:<4}  {payload_str:<10}  {','.join(flags)}"
        )
    return "\n".join(lines)


def _parse_word_file(text: str) -> list[int]:
    words: list[int] = []
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].split(";", 1)[0].strip()
        if not line:
            continue
        for tok in line.replace(",", " ").split():
            words.append(int(tok, 16) if not tok.lower().startswith(("0x", "0b", "0o")) else int(tok, 0))
    return words


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Decode a SISTER v1.2.2 Capture SRAM dump.")
    parser.add_argument("input", help="Path to hex capture dump (or '-' for stdin)")
    parser.add_argument(
        "-p",
        "--prescaler",
        type=int,
        choices=(1, 8, 64, 512),
        default=1,
        help="Capture prescaler divisor (default: 1)",
    )
    parser.add_argument(
        "--clk-hz",
        type=float,
        default=60_000_000.0,
        help="System clock frequency in Hz (default: 60000000)",
    )
    parser.add_argument(
        "--keep-wraps",
        action="store_true",
        help="Emit TAG=0xFF wrap markers instead of folding them into timestamps",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        dest="as_json",
        help="Output decoded events as JSON",
    )
    args = parser.parse_args(argv)

    text = sys.stdin.read() if args.input == "-" else pathlib.Path(args.input).read_text(encoding="utf-8")
    words = _parse_word_file(text)
    events = decode_capture(
        words,
        prescaler=args.prescaler,
        clk_hz=args.clk_hz,
        fold_wraps=not args.keep_wraps,
    )

    if args.as_json:
        print(json.dumps(events, indent=2))
    else:
        print(format_timeline(events))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
