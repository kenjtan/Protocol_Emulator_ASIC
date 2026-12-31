#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""SISTER v1.2.2 Assembler.

Compiles `.sister` assembly source text into a list of 16-bit instruction words
matching the SISTER ISA v1.2.2 specification (`docs/architecture.md` Section 5).
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys
from typing import Iterable

MAX_PROGRAM_WORDS = 256

# 3-bit opcode encodings [15:13]
OP_JMP = 0b000
OP_OUT = 0b001
OP_IN = 0b010
OP_SET = 0b011
OP_WAIT_TO = 0b100
OP_FIFO = 0b101
OP_MOV = 0b110
OP_CAP = 0b111

# JMP COND [7:5]
JMP_CONDS: dict[str, int] = {
    "ALWAYS": 0b000,
    "X--": 0b001,
    "Y--": 0b010,
    "X!=Y": 0b011,
    "PIN==1": 0b100,
    "PIN": 0b100,
    "PIN==0": 0b101,
    "!PIN": 0b101,
    "TIMEOUT": 0b110,
    "OSR_EMPTY": 0b111,
}

# OUT DST [7:5]
OUT_DSTS: dict[str, int] = {
    "PINS": 0b000,
    "PINDIRS": 0b001,
    "X": 0b010,
    "Y": 0b011,
    "NULL": 0b100,
}

# IN SRC [7:5]
IN_SRCS: dict[str, int] = {
    "PINS": 0b000,
    "X": 0b001,
    "Y": 0b010,
    "ZERO": 0b011,
}

# OUT / IN shift width -> SH_CODE [1:0]
SHIFT_WIDTH_TO_CODE: dict[int, int] = {
    1: 0b00,
    2: 0b01,
    4: 0b10,
    8: 0b11,
}

# SET DST [7:5]
SET_DSTS: dict[str, int] = {
    "PINS": 0b000,
    "PINDIRS": 0b001,
    "X": 0b010,
    "Y": 0b011,
    "IRQ_SET": 0b100,
    "IRQ_CLR": 0b101,
}

# WAIT_TO SRC [6]
WAIT_SRCS: dict[str, int] = {
    "PIN": 0,
    "IRQ": 1,
}

# MOV DST [7:5] and SRC [2:0]
MOV_REGS: dict[str, int] = {
    "PINS": 0b000,
    "X": 0b001,
    "Y": 0b010,
    "OSR": 0b011,
    "ISR": 0b100,
    "NULL": 0b101,
}

# MOV MOD [4:3]
MOV_MOD_COPY = 0b00
MOV_MOD_INV = 0b01
MOV_MOD_REV = 0b10

_LABEL_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:(.*)$")
_IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
_DELAY_SUFFIX_RE = re.compile(r"\[([^\[\]]*)\]\s*$")
_SIDE_SUFFIX_RE = re.compile(r"(?:^|\s)SIDE(?:\s+|\s*=\s*)([^\s,\[\]]+)\s*$", re.IGNORECASE)


def _strip_comment(line: str) -> str:
    """Remove `;`, `#`, or `//` comments from a source line."""
    earliest = len(line)
    for marker in (";", "#", "//"):
        idx = line.find(marker)
        if idx != -1 and idx < earliest:
            earliest = idx
    return line[:earliest].strip()


def _parse_int(token: str, *, field_name: str, line_no: int) -> int:
    """Parse a signed/unsigned integer literal (dec, 0x, 0b, 0o)."""
    s = token.strip()
    if not s:
        raise ValueError(f"Line {line_no}: empty integer for {field_name}")
    try:
        return int(s, 0)
    except ValueError as exc:
        raise ValueError(f"Line {line_no}: invalid integer '{token}' for {field_name}") from exc


def _try_parse_int(token: str) -> int | None:
    """Return parsed integer or None if token is not an integer literal."""
    s = token.strip()
    if not s:
        return None
    try:
        return int(s, 0)
    except ValueError:
        return None


def _extract_modifiers(text: str, line_no: int) -> tuple[str, int, int]:
    """Strip trailing optional `SIDE <0|1>` and `[<0..15>]` modifiers in either order."""
    side: int | None = None
    delay: int | None = None
    core = text.strip()

    while True:
        m_delay = _DELAY_SUFFIX_RE.search(core)
        if m_delay:
            if delay is not None:
                raise ValueError(f"Line {line_no}: duplicate [DELAY] modifier")
            raw_delay = m_delay.group(1).strip()
            val = _parse_int(raw_delay, field_name="DELAY", line_no=line_no)
            if not (0 <= val <= 15):
                raise ValueError(f"Line {line_no}: DELAY {val} out of range 0..15")
            delay = val
            core = core[: m_delay.start()].strip()
            continue

        m_side = _SIDE_SUFFIX_RE.search(core)
        if m_side:
            if side is not None:
                raise ValueError(f"Line {line_no}: duplicate SIDE modifier")
            val = _parse_int(m_side.group(1), field_name="SIDE", line_no=line_no)
            if val not in (0, 1):
                raise ValueError(f"Line {line_no}: SIDE {val} must be 0 or 1")
            side = val
            core = core[: m_side.start()].strip()
            continue

        break

    if "[" in core or "]" in core:
        raise ValueError(f"Line {line_no}: malformed delay bracket in '{text}'")

    return core, (0 if side is None else side), (0 if delay is None else delay)


def _encode_word(op: int, side: int, delay: int, operand: int) -> int:
    return ((op & 0x7) << 13) | ((side & 0x1) << 12) | ((delay & 0xF) << 8) | (operand & 0xFF)


def _parse_jmp(rest: str, pc: int, labels: dict[str, int], line_no: int) -> int:
    if not rest:
        raise ValueError(f"Line {line_no}: JMP requires a target")

    if "," in rest:
        parts = rest.split(",")
        if len(parts) != 2:
            raise ValueError(f"Line {line_no}: malformed JMP operands '{rest}'")
        cond_key = re.sub(r"\s+", "", parts[0]).upper()
        target_tok = parts[1].strip()
        if cond_key not in JMP_CONDS:
            raise ValueError(f"Line {line_no}: unknown JMP condition '{parts[0].strip()}'")
        cond = JMP_CONDS[cond_key]
    else:
        tokens = rest.split()
        if len(tokens) == 1:
            cond = JMP_CONDS["ALWAYS"]
            target_tok = tokens[0]
        else:
            cond_key = "".join(tokens[:-1]).upper()
            target_tok = tokens[-1]
            if cond_key not in JMP_CONDS:
                raise ValueError(f"Line {line_no}: unknown JMP condition '{' '.join(tokens[:-1])}'")
            cond = JMP_CONDS[cond_key]

    if not target_tok:
        raise ValueError(f"Line {line_no}: missing JMP target")

    rel_int = _try_parse_int(target_tok)
    if rel_int is not None:
        rel = rel_int
    else:
        if not _IDENT_RE.match(target_tok):
            raise ValueError(f"Line {line_no}: invalid JMP target '{target_tok}'")
        if target_tok not in labels:
            raise ValueError(f"Line {line_no}: undefined label '{target_tok}'")
        rel = labels[target_tok] - pc

    if not (-16 <= rel <= 15):
        raise ValueError(
            f"Line {line_no}: JMP REL5 offset {rel} (target '{target_tok}' from PC={pc}) "
            f"out of range -16..+15"
        )

    return (cond << 5) | (rel & 0x1F)


def _split_two_operands(rest: str, mnemonic: str, line_no: int) -> tuple[str, str]:
    parts = [p.strip() for p in rest.split(",")]
    if len(parts) != 2 or not parts[0] or not parts[1]:
        raise ValueError(f"Line {line_no}: {mnemonic} expects 2 comma-separated operands, got '{rest}'")
    return parts[0], parts[1]


def _parse_out(rest: str, line_no: int) -> int:
    dst_tok, width_tok = _split_two_operands(rest, "OUT", line_no)
    dst_key = dst_tok.upper()
    if dst_key not in OUT_DSTS:
        raise ValueError(f"Line {line_no}: invalid OUT destination '{dst_tok}'")
    width = _parse_int(width_tok, field_name="OUT shift width", line_no=line_no)
    if width not in SHIFT_WIDTH_TO_CODE:
        raise ValueError(f"Line {line_no}: OUT shift width {width} not in {{1, 2, 4, 8}}")
    return (OUT_DSTS[dst_key] << 5) | SHIFT_WIDTH_TO_CODE[width]


def _parse_in(rest: str, line_no: int) -> int:
    src_tok, width_tok = _split_two_operands(rest, "IN", line_no)
    src_key = src_tok.upper()
    if src_key not in IN_SRCS:
        raise ValueError(f"Line {line_no}: invalid IN source '{src_tok}'")
    width = _parse_int(width_tok, field_name="IN shift width", line_no=line_no)
    if width not in SHIFT_WIDTH_TO_CODE:
        raise ValueError(f"Line {line_no}: IN shift width {width} not in {{1, 2, 4, 8}}")
    return (IN_SRCS[src_key] << 5) | SHIFT_WIDTH_TO_CODE[width]


def _parse_set(rest: str, line_no: int) -> int:
    dst_tok, imm_tok = _split_two_operands(rest, "SET", line_no)
    dst_key = dst_tok.upper()
    if dst_key not in SET_DSTS:
        raise ValueError(f"Line {line_no}: invalid SET destination '{dst_tok}'")
    imm = _parse_int(imm_tok, field_name="SET IMM5", line_no=line_no)
    if not (0 <= imm <= 31):
        raise ValueError(f"Line {line_no}: SET IMM5 {imm} out of range 0..31")
    return (SET_DSTS[dst_key] << 5) | (imm & 0x1F)


def _parse_wait_to(rest: str, default_to_en: int, line_no: int) -> int:
    # Accept either comma-separated or whitespace-separated:
    #   WAIT_TO <POL>, <PIN|IRQ>, <IDX> [, <TO_EN>]
    #   WAIT_TO <POL> <PIN|IRQ> <IDX> [<TO_EN>]
    tokens = [t for t in re.split(r"[\s,]+", rest.strip()) if t]
    if len(tokens) not in (3, 4):
        raise ValueError(
            f"Line {line_no}: WAIT_TO expects 3 or 4 operands (<POL>, <PIN|IRQ>, <IDX> [, <TO_EN>]), "
            f"got '{rest}'"
        )

    pol = _parse_int(tokens[0], field_name="WAIT_TO POL", line_no=line_no)
    if pol not in (0, 1):
        raise ValueError(f"Line {line_no}: WAIT_TO POL {pol} must be 0 or 1")

    src_key = tokens[1].upper()
    if src_key not in WAIT_SRCS:
        raise ValueError(f"Line {line_no}: WAIT_TO source '{tokens[1]}' must be PIN or IRQ")
    src = WAIT_SRCS[src_key]

    idx = _parse_int(tokens[2], field_name=f"WAIT_TO {src_key} index", line_no=line_no)
    if src == WAIT_SRCS["PIN"]:
        if not (0 <= idx <= 7):
            raise ValueError(f"Line {line_no}: WAIT_TO PIN index {idx} out of range 0..7")
    else:
        if not (0 <= idx <= 3):
            raise ValueError(f"Line {line_no}: WAIT_TO IRQ index {idx} out of range 0..3")

    to_en = default_to_en
    if len(tokens) == 4:
        to_tok = tokens[3].upper()
        if to_tok in ("1", "TIMEOUT", "TO"):
            to_en = 1
        elif to_tok in ("0", "NOTIMEOUT", "NO_TIMEOUT", "NO_TO"):
            to_en = 0
        else:
            raise ValueError(
                f"Line {line_no}: invalid WAIT_TO timeout flag '{tokens[3]}' "
                f"(expected 0, 1, TIMEOUT, or NOTIMEOUT)"
            )

    return (pol << 7) | (src << 6) | (to_en << 5) | (idx & 0x07)


def _parse_fifo(mnemonic: str, rest: str, line_no: int) -> int:
    tokens = [t.upper() for t in re.split(r"[\s,]+", rest.strip()) if t]

    if mnemonic == "PULL":
        dir_bit = 0
        mod_tokens = tokens
    elif mnemonic == "PUSH":
        dir_bit = 1
        mod_tokens = tokens
    else:  # FIFO
        if not tokens or tokens[0] not in ("PULL", "PUSH"):
            raise ValueError(f"Line {line_no}: FIFO requires PULL or PUSH, got '{rest}'")
        dir_bit = 0 if tokens[0] == "PULL" else 1
        mod_tokens = tokens[1:]

    if not mod_tokens:
        blk_bit = 1
    elif len(mod_tokens) == 1 and mod_tokens[0] in ("BLOCK", "BLK", "1"):
        blk_bit = 1
    elif len(mod_tokens) == 1 and mod_tokens[0] in ("NOBLOCK", "NO_BLOCK", "NOBLK", "0"):
        blk_bit = 0
    else:
        raise ValueError(f"Line {line_no}: invalid {mnemonic} modifier '{rest}' (expected BLOCK or NOBLOCK)")

    return (dir_bit << 7) | (blk_bit << 6)


def _parse_mov(rest: str, line_no: int) -> int:
    dst_tok, src_expr = _split_two_operands(rest, "MOV", line_no)
    dst_key = dst_tok.upper()
    if dst_key not in MOV_REGS:
        raise ValueError(f"Line {line_no}: invalid MOV destination '{dst_tok}'")

    expr = src_expr.strip()
    mod = MOV_MOD_COPY
    src_tok = expr

    if expr.startswith("::"):
        mod = MOV_MOD_REV
        src_tok = expr[2:].strip()
    elif expr.startswith("~") or expr.startswith("!"):
        mod = MOV_MOD_INV
        src_tok = expr[1:].strip()
    else:
        m_fn = re.match(r"^(INV|REV)\s*\(\s*([^)]+)\s*\)$", expr, re.IGNORECASE)
        if m_fn:
            mod = MOV_MOD_INV if m_fn.group(1).upper() == "INV" else MOV_MOD_REV
            src_tok = m_fn.group(2).strip()

    src_key = src_tok.upper()
    if src_key not in MOV_REGS:
        raise ValueError(f"Line {line_no}: invalid MOV source '{src_expr}'")

    return (MOV_REGS[dst_key] << 5) | (mod << 3) | MOV_REGS[src_key]


def _parse_cap(rest: str, line_no: int) -> int:
    tok = rest.strip()
    if not tok or "," in tok or len(tok.split()) != 1:
        raise ValueError(f"Line {line_no}: CAP expects a single 8-bit TAG operand, got '{rest}'")
    tag = _parse_int(tok, field_name="CAP TAG", line_no=line_no)
    if not (0 <= tag <= 255):
        raise ValueError(f"Line {line_no}: CAP TAG {tag} out of range 0..255")
    return tag & 0xFF


def assemble_with_labels(src: str) -> tuple[list[int], dict[str, int]]:
    """Assemble `.sister` source text and return ``(words, labels)``."""
    labels: dict[str, int] = {}
    parsed_lines: list[tuple[int, int, str]] = []  # (line_no, pc, instr_text)

    # Pass 1: strip comments, collect label PCs, and collect instruction lines.
    pc = 0
    for line_no, raw_line in enumerate(src.splitlines(), start=1):
        line = _strip_comment(raw_line)
        if not line:
            continue

        while True:
            m_lbl = _LABEL_RE.match(line)
            if not m_lbl:
                break
            lbl_name = m_lbl.group(1)
            if lbl_name in labels:
                raise ValueError(f"Line {line_no}: duplicate label '{lbl_name}'")
            labels[lbl_name] = pc
            line = m_lbl.group(2).strip()
            if not line:
                break

        if not line:
            continue

        if pc >= MAX_PROGRAM_WORDS:
            raise ValueError(
                f"Line {line_no}: program exceeds {MAX_PROGRAM_WORDS}-instruction SRAM capacity"
            )
        parsed_lines.append((line_no, pc, line))
        pc += 1

    # Pass 2: encode each instruction.
    words: list[int] = []
    for line_no, instr_pc, line in parsed_lines:
        core, side, delay = _extract_modifiers(line, line_no)
        if not core:
            raise ValueError(f"Line {line_no}: missing instruction mnemonic in '{line}'")

        parts = core.split(None, 1)
        mnemonic = parts[0].upper()
        rest = parts[1].strip() if len(parts) > 1 else ""

        if mnemonic == "JMP":
            op = OP_JMP
            operand = _parse_jmp(rest, instr_pc, labels, line_no)
        elif mnemonic == "OUT":
            op = OP_OUT
            operand = _parse_out(rest, line_no)
        elif mnemonic == "IN":
            op = OP_IN
            operand = _parse_in(rest, line_no)
        elif mnemonic == "SET":
            op = OP_SET
            operand = _parse_set(rest, line_no)
        elif mnemonic == "WAIT_TO":
            op = OP_WAIT_TO
            operand = _parse_wait_to(rest, default_to_en=1, line_no=line_no)
        elif mnemonic == "WAIT":
            op = OP_WAIT_TO
            operand = _parse_wait_to(rest, default_to_en=0, line_no=line_no)
        elif mnemonic in ("PULL", "PUSH", "FIFO"):
            op = OP_FIFO
            operand = _parse_fifo(mnemonic, rest, line_no)
        elif mnemonic == "MOV":
            op = OP_MOV
            operand = _parse_mov(rest, line_no)
        elif mnemonic == "NOP":
            if rest:
                raise ValueError(f"Line {line_no}: NOP takes no operands, got '{rest}'")
            op = OP_MOV
            operand = (MOV_REGS["Y"] << 5) | (MOV_MOD_COPY << 3) | MOV_REGS["Y"]
        elif mnemonic == "CAP":
            op = OP_CAP
            operand = _parse_cap(rest, line_no)
        else:
            raise ValueError(f"Line {line_no}: unknown instruction mnemonic '{parts[0]}'")

        words.append(_encode_word(op, side, delay, operand))

    return words, labels


def assemble(src: str) -> list[int]:
    """Assemble `.sister` source text into a list of 16-bit instruction words."""
    words, _ = assemble_with_labels(src)
    return words


def assemble_file(path: str | pathlib.Path) -> list[int]:
    """Read a `.sister` file from disk and assemble it into 16-bit instruction words."""
    return assemble(pathlib.Path(path).read_text(encoding="utf-8"))


def _format_words(words: Iterable[int], fmt: str) -> str:
    word_list = list(words)
    if fmt == "hex":
        return "\n".join(f"0x{w:04X}" for w in word_list) + ("\n" if word_list else "")
    if fmt == "mem":
        return "\n".join(f"{w:04X}" for w in word_list) + ("\n" if word_list else "")
    if fmt == "py":
        items = ", ".join(f"0x{w:04X}" for w in word_list)
        return f"[{items}]\n"
    raise ValueError(f"Unsupported format: {fmt}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Assemble a SISTER v1.2.2 .sister program.")
    parser.add_argument("input", help="Path to .sister source file (or '-' for stdin)")
    parser.add_argument("-o", "--output", help="Output file path (default: stdout)")
    parser.add_argument(
        "-f",
        "--format",
        choices=("hex", "mem", "py", "bin"),
        default="hex",
        help="Output format: hex (0xXXXX), mem (XXXX), py ([0xXXXX, ...]), or bin (big-endian bytes)",
    )
    args = parser.parse_args(argv)

    if args.input == "-":
        src = sys.stdin.read()
    else:
        src = pathlib.Path(args.input).read_text(encoding="utf-8")

    try:
        words = assemble(src)
    except ValueError as err:
        print(f"Assembly error: {err}", file=sys.stderr)
        return 1

    if args.format == "bin":
        data = b"".join(w.to_bytes(2, "big") for w in words)
        if args.output:
            pathlib.Path(args.output).write_bytes(data)
        else:
            sys.stdout.buffer.write(data)
    else:
        text = _format_words(words, args.format)
        if args.output:
            pathlib.Path(args.output).write_text(text, encoding="utf-8")
        else:
            sys.stdout.write(text)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
