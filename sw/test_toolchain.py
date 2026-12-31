"""Blind QA audit test suite for SISTER v1.2.2 Python toolchain.

All expected 16-bit instruction encodings and Capture SRAM decodings are derived
independently from docs/architecture.md (v1.2.2) and sw/README.md.
"""

from __future__ import annotations

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from sw.assembler import assemble, assemble_file, assemble_with_labels
from sw.log_analyzer import (
    PRESCALER_CODES,
    PRESCALER_DIVS,
    decode_capture,
    decode_record,
    format_timeline,
    prescaler_from_code,
)

# ---------------------------------------------------------------------------
# Independent Golden Bitfield Helpers (derived strictly from architecture.md)
# ---------------------------------------------------------------------------

OP_JMP = 0b000
OP_OUT = 0b001
OP_IN = 0b010
OP_SET = 0b011
OP_WAIT_TO = 0b100
OP_FIFO = 0b101
OP_MOV = 0b110
OP_CAP = 0b111


def pack_instr(op: int, operand: int, side: int = 0, delay: int = 0) -> int:
    assert 0 <= op <= 7
    assert 0 <= side <= 1
    assert 0 <= delay <= 15
    assert 0 <= operand <= 0xFF
    return (op << 13) | (side << 12) | (delay << 8) | operand


def pack_cap(rec_type: int, dt_raw: int, payload: int) -> int:
    assert rec_type in (0, 1)
    assert 0 <= dt_raw <= 127
    assert 0 <= payload <= 0xFF
    return (rec_type << 15) | (dt_raw << 8) | payload


# ===========================================================================
# 1. Golden Cross-Checks (Stage 1 Proven Words + README Examples)
# ===========================================================================


class TestGoldenCrossChecks:
    @pytest.mark.parametrize(
        ("src", "expected"),
        [
            ("SET PINDIRS, 1", 0x6021),
            ("SET PINS, 1", 0x6001),
            ("CAP 0x42", 0xE042),
            ("JMP ALWAYS, 0", 0x0000),
            # Additional README canonical examples
            ("NOP", 0xC042),
            ("PULL", 0xA040),
            ("MOV ISR, OSR", 0xC083),
            ("PUSH SIDE 1 [2]", 0xB2C0),
            ("JMP TIMEOUT, -1", 0x00DF),
        ],
    )
    def test_stage1_and_canonical_words(self, src: str, expected: int) -> None:
        words = assemble(src)
        assert words == [expected], (
            f"{src!r}: expected [0x{expected:04X}], got {[f'0x{w:04X}' for w in words]}"
        )

    def test_readme_complete_loop_snippet(self) -> None:
        src = """
        loop:
            PULL                  ; DIR=0, BLK=1 -> 0xA040
            MOV ISR, OSR          ; DST=ISR, SRC=OSR -> 0xC083
            PUSH SIDE 1 [2]       ; DIR=1, BLK=1, SIDE=1, DELAY=2 -> 0xB2C0
            CAP 0x42              ; TAG=0x42 -> 0xE042
            JMP loop              ; label: REL5 = 0 - 4 = -4 -> 0x001C
            JMP TIMEOUT, -1       ; signed relative offset (-16..+15) -> 0x00DF
        """
        words, labels = assemble_with_labels(src)
        assert labels == {"loop": 0}
        assert words == [0xA040, 0xC083, 0xB2C0, 0xE042, 0x001C, 0x00DF]


# ===========================================================================
# 2. Assembler: Exhaustive Opcode Encoding Tests
# ===========================================================================


class TestAssemblerJMP:
    @pytest.mark.parametrize(
        ("cond_text", "cond_code"),
        [
            ("ALWAYS", 0b000),
            ("X--", 0b001),
            ("Y--", 0b010),
            ("X!=Y", 0b011),
            ("X != Y", 0b011),
            ("PIN==1", 0b100),
            ("PIN", 0b100),
            ("PIN==0", 0b101),
            ("!PIN", 0b101),
            ("TIMEOUT", 0b110),
            ("OSR_EMPTY", 0b111),
        ],
    )
    @pytest.mark.parametrize("rel5", [-16, -1, 0, 1, 15])
    def test_all_conditions_and_signed_rel5_edges(
        self, cond_text: str, cond_code: int, rel5: int
    ) -> None:
        src = f"JMP {cond_text}, {rel5}"
        expected = pack_instr(OP_JMP, (cond_code << 5) | (rel5 & 0x1F))
        assert assemble(src) == [expected]

    def test_jmp_implicit_always_numeric(self) -> None:
        for rel5 in (-16, -1, 0, 15):
            expected = pack_instr(OP_JMP, (0b000 << 5) | (rel5 & 0x1F))
            assert assemble(f"JMP {rel5}") == [expected]

    def test_jmp_all_rel5_values_minus16_to_plus15(self) -> None:
        for rel5 in range(-16, 16):
            expected = pack_instr(OP_JMP, (0b001 << 5) | (rel5 & 0x1F))
            assert assemble(f"JMP X--, {rel5}") == [expected]

    def test_jmp_label_exact_edges(self) -> None:
        # Backward -16: label at PC=0, 16 NOPs (PC=0..15), JMP at PC=16 -> REL5 = 0 - 16 = -16
        back_lines = ["start:"] + ["NOP"] * 16 + ["JMP X--, start"]
        words, labels = assemble_with_labels("\n".join(back_lines))
        assert labels == {"start": 0}
        assert len(words) == 17
        assert words[-1] == pack_instr(OP_JMP, (0b001 << 5) | ((-16) & 0x1F))

        # Backward -1: label at PC=0 (NOP), JMP at PC=1 -> REL5 = -1
        words = assemble("prev: NOP\nJMP Y--, prev")
        assert words[1] == pack_instr(OP_JMP, (0b010 << 5) | ((-1) & 0x1F))

        # Self-jump 0: label on same instruction -> REL5 = 0
        words = assemble("here: JMP here")
        assert words == [pack_instr(OP_JMP, 0)]

        # Forward +15: JMP at PC=0, 14 NOPs (PC=1..14), target at PC=15 -> REL5 = +15
        fwd_lines = ["JMP PIN==1, end"] + ["NOP"] * 14 + ["end: CAP 0x01"]
        words, labels = assemble_with_labels("\n".join(fwd_lines))
        assert labels == {"end": 15}
        assert words[0] == pack_instr(OP_JMP, (0b100 << 5) | 15)


class TestAssemblerOUTAndIN:
    @pytest.mark.parametrize(
        ("dst_name", "dst_code"),
        [
            ("PINS", 0b000),
            ("PINDIRS", 0b001),
            ("X", 0b010),
            ("Y", 0b011),
            ("NULL", 0b100),
        ],
    )
    @pytest.mark.parametrize(("width", "sh_code"), [(1, 0b00), (2, 0b01), (4, 0b10), (8, 0b11)])
    def test_out_all_dst_and_widths(
        self, dst_name: str, dst_code: int, width: int, sh_code: int
    ) -> None:
        expected = pack_instr(OP_OUT, (dst_code << 5) | sh_code)
        assert assemble(f"OUT {dst_name}, {width}") == [expected]

    @pytest.mark.parametrize(
        ("src_name", "src_code"),
        [
            ("PINS", 0b000),
            ("X", 0b001),
            ("Y", 0b010),
            ("ZERO", 0b011),
        ],
    )
    @pytest.mark.parametrize(("width", "sh_code"), [(1, 0b00), (2, 0b01), (4, 0b10), (8, 0b11)])
    def test_in_all_src_and_widths(
        self, src_name: str, src_code: int, width: int, sh_code: int
    ) -> None:
        expected = pack_instr(OP_IN, (src_code << 5) | sh_code)
        assert assemble(f"IN {src_name}, {width}") == [expected]


class TestAssemblerSET:
    @pytest.mark.parametrize(
        ("dst_name", "dst_code"),
        [
            ("PINS", 0b000),
            ("PINDIRS", 0b001),
            ("X", 0b010),
            ("Y", 0b011),
            ("IRQ_SET", 0b100),
            ("IRQ_CLR", 0b101),
        ],
    )
    def test_set_all_destinations(self, dst_name: str, dst_code: int) -> None:
        imm_values = [0, 1, 2, 3] if dst_name.startswith("IRQ_") else [0, 1, 15, 31]
        for imm5 in imm_values:
            expected = pack_instr(OP_SET, (dst_code << 5) | imm5)
            assert assemble(f"SET {dst_name}, {imm5}") == [expected]

    def test_set_full_imm5_range(self) -> None:
        for imm5 in range(32):
            expected = pack_instr(OP_SET, (0b010 << 5) | imm5)
            assert assemble(f"SET X, {imm5}") == [expected]


class TestAssemblerWAITTO:
    @pytest.mark.parametrize("pol", [0, 1])
    @pytest.mark.parametrize("idx", range(8))
    @pytest.mark.parametrize(
        ("to_suffix", "to_en"),
        [
            ("", 1),
            (", 1", 1),
            (", TIMEOUT", 1),
            (", 0", 0),
            (", NOTIMEOUT", 0),
        ],
    )
    def test_wait_to_pin_all_combos(
        self, pol: int, idx: int, to_suffix: str, to_en: int
    ) -> None:
        src = f"WAIT_TO {pol}, PIN, {idx}{to_suffix}"
        expected = pack_instr(OP_WAIT_TO, (pol << 7) | (0 << 6) | (to_en << 5) | idx)
        assert assemble(src) == [expected]

    @pytest.mark.parametrize("pol", [0, 1])
    @pytest.mark.parametrize("idx", range(4))
    @pytest.mark.parametrize(
        ("to_suffix", "to_en"),
        [
            ("", 1),
            (", 1", 1),
            (", TIMEOUT", 1),
            (", 0", 0),
            (", NOTIMEOUT", 0),
        ],
    )
    def test_wait_to_irq_all_combos(
        self, pol: int, idx: int, to_suffix: str, to_en: int
    ) -> None:
        src = f"WAIT_TO {pol}, IRQ, {idx}{to_suffix}"
        expected = pack_instr(OP_WAIT_TO, (pol << 7) | (1 << 6) | (to_en << 5) | idx)
        assert assemble(src) == [expected]

    @pytest.mark.parametrize("pol", [0, 1])
    @pytest.mark.parametrize(("src_name", "src_bit", "idx"), [("PIN", 0, 5), ("IRQ", 1, 2)])
    def test_wait_alias_and_space_separated(
        self, pol: int, src_name: str, src_bit: int, idx: int
    ) -> None:
        # WAIT alias defaults TO_EN=0
        expected_wait = pack_instr(OP_WAIT_TO, (pol << 7) | (src_bit << 6) | (0 << 5) | idx)
        assert assemble(f"WAIT {pol}, {src_name}, {idx}") == [expected_wait]
        assert assemble(f"WAIT {pol} {src_name} {idx}") == [expected_wait]

        # Space-separated WAIT_TO defaults TO_EN=1
        expected_wait_to = pack_instr(OP_WAIT_TO, (pol << 7) | (src_bit << 6) | (1 << 5) | idx)
        assert assemble(f"WAIT_TO {pol} {src_name} {idx}") == [expected_wait_to]


class TestAssemblerFIFO:
    @pytest.mark.parametrize(
        ("mnemonic", "dir_bit", "blk_bit"),
        [
            ("PULL", 0, 1),
            ("PULL BLOCK", 0, 1),
            ("PULL NOBLOCK", 0, 0),
            ("PUSH", 1, 1),
            ("PUSH BLOCK", 1, 1),
            ("PUSH NOBLOCK", 1, 0),
            ("FIFO PULL", 0, 1),
            ("FIFO PULL BLOCK", 0, 1),
            ("FIFO PULL NOBLOCK", 0, 0),
            ("FIFO PUSH", 1, 1),
            ("FIFO PUSH BLOCK", 1, 1),
            ("FIFO PUSH NOBLOCK", 1, 0),
        ],
    )
    def test_fifo_all_variants(self, mnemonic: str, dir_bit: int, blk_bit: int) -> None:
        expected = pack_instr(OP_FIFO, (dir_bit << 7) | (blk_bit << 6))
        assert assemble(mnemonic) == [expected]


class TestAssemblerMOV:
    MOV_REGS = [
        ("PINS", 0b000),
        ("X", 0b001),
        ("Y", 0b010),
        ("OSR", 0b011),
        ("ISR", 0b100),
        ("NULL", 0b101),
    ]

    MOV_MODS = [
        ("", "", 0b00),
        ("~", "", 0b01),
        ("!", "", 0b01),
        ("INV(", ")", 0b01),
        ("::", "", 0b10),
        ("REV(", ")", 0b10),
    ]

    @pytest.mark.parametrize(("dst_name", "dst_code"), MOV_REGS)
    @pytest.mark.parametrize(("mod_pre", "mod_post", "mod_code"), MOV_MODS)
    @pytest.mark.parametrize(("src_name", "src_code"), MOV_REGS)
    def test_mov_all_dst_mod_src_combos(
        self,
        dst_name: str,
        dst_code: int,
        mod_pre: str,
        mod_post: str,
        mod_code: int,
        src_name: str,
        src_code: int,
    ) -> None:
        src = f"MOV {dst_name}, {mod_pre}{src_name}{mod_post}"
        expected = pack_instr(OP_MOV, (dst_code << 5) | (mod_code << 3) | src_code)
        assert assemble(src) == [expected]


class TestAssemblerCAP:
    @pytest.mark.parametrize(
        ("literal", "tag"),
        [
            ("0", 0x00),
            ("0x42", 0x42),
            ("0b10101010", 0xAA),
            ("0o77", 0x3F),
            ("254", 0xFE),
            ("0xFF", 0xFF),
        ],
    )
    def test_cap_tags_and_literals(self, literal: str, tag: int) -> None:
        expected = pack_instr(OP_CAP, tag)
        assert assemble(f"CAP {literal}") == [expected]


# ===========================================================================
# 3. Assembler: SIDE, DELAY, Syntax Features, Capacity
# ===========================================================================


class TestAssemblerModifiersAndSyntax:
    @pytest.mark.parametrize("side", [0, 1])
    @pytest.mark.parametrize("delay", range(16))
    def test_side_and_delay_all_values(self, side: int, delay: int) -> None:
        expected = pack_instr(OP_OUT, (0b000 << 5) | 0b00, side=side, delay=delay)
        assert assemble(f"OUT PINS, 1 SIDE {side} [{delay}]") == [expected]
        assert assemble(f"OUT PINS, 1 [{delay}] SIDE {side}") == [expected]
        assert assemble(f"OUT PINS, 1 SIDE={side} [{delay}]") == [expected]

    @pytest.mark.parametrize(
        ("base_src", "op", "operand"),
        [
            ("JMP ALWAYS, 0", OP_JMP, 0x00),
            ("OUT X, 4", OP_OUT, (0b010 << 5) | 0b10),
            ("IN PINS, 8", OP_IN, (0b000 << 5) | 0b11),
            ("SET Y, 17", OP_SET, (0b011 << 5) | 17),
            ("WAIT_TO 1, PIN, 3", OP_WAIT_TO, (1 << 7) | (0 << 6) | (1 << 5) | 3),
            ("PULL NOBLOCK", OP_FIFO, 0x00),
            ("MOV X, ~Y", OP_MOV, (0b001 << 5) | (0b01 << 3) | 0b010),
            ("NOP", OP_MOV, (0b010 << 5) | (0b00 << 3) | 0b010),
            ("CAP 0x55", OP_CAP, 0x55),
        ],
    )
    def test_side_and_delay_across_all_opcodes(
        self, base_src: str, op: int, operand: int
    ) -> None:
        expected = pack_instr(op, operand, side=1, delay=15)
        assert assemble(f"{base_src} SIDE 1 [15]") == [expected]
        assert assemble(f"{base_src} [15] SIDE 1") == [expected]

    def test_comments_case_insensitivity_and_case_sensitive_labels(self) -> None:
        src = """
        ; semicolon comment
        # hash comment
        // slash comment
        Loop:
            set pindirs, 1 ; inline semicolon
        loop:
            cap 0x10       # inline hash
            jmp Loop       // jumps to PC=0 (REL5 = 0 - 2 = -2)
            jmp loop       ; jumps to PC=1 (REL5 = 1 - 3 = -2)
        """
        words, labels = assemble_with_labels(src)
        assert labels == {"Loop": 0, "loop": 1}
        assert words == [
            pack_instr(OP_SET, (0b001 << 5) | 1),
            pack_instr(OP_CAP, 0x10),
            pack_instr(OP_JMP, (-2) & 0x1F),
            pack_instr(OP_JMP, (-2) & 0x1F),
        ]

    def test_program_max_256_instructions(self) -> None:
        words = assemble("\n".join(["NOP"] * 256))
        assert len(words) == 256
        assert all(w == 0xC042 for w in words)

    def test_multiple_labels_same_pc_and_signed_plus_literals(self) -> None:
        src = """
        lbl_a:
        ; comment between labels
        lbl_b:
            SET X, 0x1F
            SET Y, 0b10101
            SET PINS, 0o7
            JMP ALWAYS, +15
            JMP +3
            JMP lbl_a
            JMP lbl_b
        """
        words, labels = assemble_with_labels(src)
        assert labels == {"lbl_a": 0, "lbl_b": 0}
        assert words == [
            pack_instr(OP_SET, (0b010 << 5) | 31),
            pack_instr(OP_SET, (0b011 << 5) | 21),
            pack_instr(OP_SET, (0b000 << 5) | 7),
            pack_instr(OP_JMP, 15),
            pack_instr(OP_JMP, 3),
            pack_instr(OP_JMP, (-5) & 0x1F),
            pack_instr(OP_JMP, (-6) & 0x1F),
        ]

    def test_lowercase_mnemonics_conditions_and_modifiers(self) -> None:
        src = """
        jmp x != y, -1 side 1 [3]
        mov x, inv(osr) [1] side 0
        mov y, rev(isr) side=1 [2]
        wait_to 1, irq, 2, notimeout side 1 [4]
        wait 0, pin, 7 [5]
        pull noblock side 1 [6]
        """
        words = assemble(src)
        assert words == [
            pack_instr(OP_JMP, (0b011 << 5) | ((-1) & 0x1F), side=1, delay=3),
            pack_instr(OP_MOV, (0b001 << 5) | (0b01 << 3) | 0b011, side=0, delay=1),
            pack_instr(OP_MOV, (0b010 << 5) | (0b10 << 3) | 0b100, side=1, delay=2),
            pack_instr(OP_WAIT_TO, (1 << 7) | (1 << 6) | (0 << 5) | 2, side=1, delay=4),
            pack_instr(OP_WAIT_TO, (0 << 7) | (0 << 6) | (0 << 5) | 7, side=0, delay=5),
            pack_instr(OP_FIFO, 0x00, side=1, delay=6),
        ]

    def test_assemble_file(self, tmp_path: pathlib.Path) -> None:
        prog = tmp_path / "sample.sister"
        prog.write_text("SET PINDIRS, 1\nSET PINS, 1\nCAP 0x42\n", encoding="utf-8")
        assert assemble_file(prog) == [0x6021, 0x6001, 0xE042]

    def test_assembler_cli_formats(self, tmp_path: pathlib.Path) -> None:
        import subprocess

        prog = tmp_path / "cli.sister"
        prog.write_text("SET PINDIRS, 1\nCAP 0x42\n", encoding="utf-8")
        repo_root = pathlib.Path(__file__).resolve().parents[1]

        res_hex = subprocess.run(
            [sys.executable, "-m", "sw.assembler", str(prog), "--format", "hex"],
            cwd=repo_root,
            capture_output=True,
            text=True,
            check=True,
        )
        assert [ln.strip().lower() for ln in res_hex.stdout.strip().splitlines()] == [
            "0x6021",
            "0xe042",
        ]

        res_mem = subprocess.run(
            [sys.executable, "-m", "sw.assembler", str(prog), "--format", "mem"],
            cwd=repo_root,
            capture_output=True,
            text=True,
            check=True,
        )
        assert [ln.strip().lower() for ln in res_mem.stdout.strip().splitlines()] == [
            "6021",
            "e042",
        ]

        out_bin = tmp_path / "out.bin"
        subprocess.run(
            [
                sys.executable,
                "-m",
                "sw.assembler",
                str(prog),
                "--format",
                "bin",
                "-o",
                str(out_bin),
            ],
            cwd=repo_root,
            check=True,
        )
        assert out_bin.read_bytes() == bytes([0x60, 0x21, 0xE0, 0x42])


# ===========================================================================
# 4. Assembler: Negative Bounds Checks (MUST Raise ValueError)
# ===========================================================================


class TestAssemblerNegativeBounds:
    @pytest.mark.parametrize(
        "bad_src",
        [
            # JMP offset out of [-16, +15]
            "JMP ALWAYS, -17",
            "JMP ALWAYS, 16",
            "JMP X--, -100",
            "JMP TIMEOUT, 32",
            "JMP -17",
            "JMP 16",
            # Undefined label
            "JMP no_such_label",
            "JMP X!=Y, missing_target",
            # Invalid OUT shift count
            "OUT PINS, 0",
            "OUT PINS, 3",
            "OUT PINS, 5",
            "OUT PINS, 16",
            "OUT X, -1",
            # Invalid IN shift count
            "IN PINS, 0",
            "IN PINS, 3",
            "IN PINS, 16",
            "IN Y, -1",
            # Invalid SET IMM5
            "SET PINS, -1",
            "SET PINS, 32",
            "SET X, -1",
            "SET Y, 32",
            "SET PINDIRS, 33",
            # Invalid DELAY
            "NOP [16]",
            "SET PINS, 1 [16]",
            "CAP 0x01 [31]",
            "NOP [-1]",
            # Invalid SIDE
            "NOP SIDE 2",
            "NOP SIDE -1",
            # Invalid CAP TAG
            "CAP 256",
            "CAP -1",
            "CAP 0x100",
            # Invalid WAIT_TO IRQ index / PIN index / POL
            "WAIT_TO 1, IRQ, 4",
            "WAIT_TO 0, IRQ, 4",
            "WAIT_TO 1, IRQ, -1",
            "WAIT_TO 1, PIN, 8",
            "WAIT_TO 0, PIN, -1",
            "WAIT_TO 2, PIN, 0",
            "WAIT_TO -1, PIN, 0",
            # Duplicate label
            "dup:\nNOP\ndup:\nNOP",
            # Unknown mnemonic / operand
            "FOOBAR 1, 2",
            "OUT ZERO, 1",
            "IN NULL, 1",
            "MOV FOO, X",
        ],
    )
    def test_invalid_instruction_raises_value_error(self, bad_src: str) -> None:
        with pytest.raises(ValueError):
            assemble(bad_src)

    def test_jmp_label_offset_out_of_bounds_raises_value_error(self) -> None:
        # Backward -17: label at PC=0, 17 NOPs (PC=0..16), JMP at PC=17 -> REL5 = -17
        too_far_back = "\n".join(["start:"] + ["NOP"] * 17 + ["JMP start"])
        with pytest.raises(ValueError):
            assemble(too_far_back)

        # Forward +16: JMP at PC=0, 15 NOPs (PC=1..15), label at PC=16 -> REL5 = +16
        too_far_fwd = "\n".join(["JMP end"] + ["NOP"] * 15 + ["end: NOP"])
        with pytest.raises(ValueError):
            assemble(too_far_fwd)

    def test_program_exceeding_256_instructions_raises_value_error(self) -> None:
        with pytest.raises(ValueError):
            assemble("\n".join(["NOP"] * 257))


# ===========================================================================
# 5. Log Analyzer: Record Decoding, Wraps, Saturation, Prescaler Timing Math
# ===========================================================================


class TestLogAnalyzerRecordDecoding:
    def test_prescaler_constants_and_conversion(self) -> None:
        assert PRESCALER_DIVS == {0: 1, 1: 8, 2: 64, 3: 512}
        assert PRESCALER_CODES == {1: 0, 8: 1, 64: 2, 512: 3}
        for code, div in PRESCALER_DIVS.items():
            assert prescaler_from_code(code) == div
        for bad_code in (-1, 4, 8):
            with pytest.raises(ValueError):
                prescaler_from_code(bad_code)

    @pytest.mark.parametrize(
        ("word", "expected"),
        [
            (
                pack_cap(0, 0, 0x00),
                {"raw": 0x0000, "type": 0, "kind": "edge", "dt_raw": 0, "payload": 0x00},
            ),
            # Critical: type=0 with payload=0xFF is a bus edge (all pins high), NOT a wrap!
            (
                pack_cap(0, 42, 0xFF),
                {"raw": 0x2AFF, "type": 0, "kind": "edge", "dt_raw": 42, "payload": 0xFF},
            ),
            (
                pack_cap(1, 5, 0x42),
                {"raw": 0x8542, "type": 1, "kind": "cap", "dt_raw": 5, "payload": 0x42},
            ),
            (
                pack_cap(1, 127, 0xFE),
                {"raw": 0xFFFE, "type": 1, "kind": "cap", "dt_raw": 127, "payload": 0xFE},
            ),
            (
                pack_cap(1, 127, 0xFF),
                {"raw": 0xFFFF, "type": 1, "kind": "wrap", "dt_raw": 127, "payload": 0xFF},
            ),
        ],
    )
    def test_decode_record_schema(self, word: int, expected: dict) -> None:
        assert decode_record(word) == expected


class TestLogAnalyzerCaptureStream:
    EXPECTED_KEYS = {
        "index",
        "raw",
        "type",
        "kind",
        "payload",
        "dt_raw",
        "dt_ticks",
        "dt_cycles",
        "t_ticks",
        "t_cycles",
        "t_ns",
        "saturated",
        "wraps_folded",
    }

    def test_empty_capture(self) -> None:
        assert decode_capture([]) == []

    def test_bus_edges_and_cap_tags_mixed_stream(self) -> None:
        # Includes simultaneous arbiter-drain events (dt_raw=0) and type=0 payload=0xFF
        words = [
            pack_cap(0, 0, 0x01),     # idx 0: initial bus edge
            pack_cap(1, 10, 0x42),    # idx 1: Core 0 CAP tag 0x42 at t=10
            pack_cap(1, 0, 0x99),     # idx 2: Core 1 CAP drained same tick (dt=0, t=10)
            pack_cap(0, 0, 0xFF),     # idx 3: bus edge 0xFF drained same tick (NOT a wrap!)
            pack_cap(0, 127, 0x55),   # idx 4: saturated bus edge (dt=127, t=137)
            pack_cap(1, 127, 0xFE),   # idx 5: saturated CAP tag 0xFE (dt=127, t=264)
        ]
        events = decode_capture(words, prescaler=1, clk_hz=60_000_000.0)
        assert len(events) == 6
        for ev in events:
            assert set(ev.keys()) == self.EXPECTED_KEYS

        # idx 0
        assert events[0]["index"] == 0
        assert events[0]["raw"] == words[0]
        assert events[0]["type"] == 0
        assert events[0]["kind"] == "edge"
        assert events[0]["payload"] == 0x01
        assert events[0]["dt_raw"] == 0
        assert events[0]["dt_ticks"] == 0
        assert events[0]["dt_cycles"] == 0
        assert events[0]["t_ticks"] == 0
        assert events[0]["t_cycles"] == 0
        assert events[0]["t_ns"] == pytest.approx(0.0)
        assert events[0]["saturated"] is False
        assert events[0]["wraps_folded"] == 0

        # idx 1: CAP 0x42
        assert events[1]["index"] == 1
        assert events[1]["type"] == 1
        assert events[1]["kind"] == "cap"
        assert events[1]["payload"] == 0x42
        assert events[1]["dt_ticks"] == 10
        assert events[1]["t_ticks"] == 10
        assert events[1]["t_cycles"] == 10
        assert events[1]["t_ns"] == pytest.approx(10 * 1e9 / 60_000_000.0)
        assert events[1]["saturated"] is False

        # idx 2 & 3: dt=0 simultaneous events, including type=0 payload=0xFF
        assert events[2]["kind"] == "cap"
        assert events[2]["payload"] == 0x99
        assert events[2]["t_ticks"] == 10
        assert events[3]["type"] == 0
        assert events[3]["kind"] == "edge"
        assert events[3]["payload"] == 0xFF
        assert events[3]["t_ticks"] == 10
        assert events[3]["wraps_folded"] == 0

        # idx 4 & 5: saturated non-wrap events
        assert events[4]["kind"] == "edge"
        assert events[4]["dt_raw"] == 127
        assert events[4]["saturated"] is True
        assert events[4]["t_ticks"] == 137

        assert events[5]["kind"] == "cap"
        assert events[5]["payload"] == 0xFE
        assert events[5]["dt_raw"] == 127
        assert events[5]["saturated"] is True
        assert events[5]["t_ticks"] == 264

    def test_wrap_folding_and_raw_wrap_mode(self) -> None:
        words = [
            pack_cap(0, 5, 0x01),     # idx 0: t=5
            pack_cap(1, 127, 0xFF),   # idx 1: wrap #1 (+127)
            pack_cap(1, 127, 0xFF),   # idx 2: wrap #2 (+127)
            pack_cap(0, 15, 0x03),    # idx 3: dt_ticks=127+127+15=269, t=274
            pack_cap(1, 100, 0xFF),   # idx 4: wrap #3 (+100)
            pack_cap(1, 127, 0xAA),   # idx 5: saturated CAP after wrap: dt_ticks=227, t=501
            pack_cap(1, 127, 0xFF),   # idx 6: trailing wrap (not emitted when fold_wraps=True)
        ]

        # Default fold_wraps=True
        folded = decode_capture(words, prescaler=8, clk_hz=60_000_000.0, fold_wraps=True)
        assert len(folded) == 3

        assert folded[0]["index"] == 0
        assert folded[0]["dt_ticks"] == 5
        assert folded[0]["t_ticks"] == 5
        assert folded[0]["wraps_folded"] == 0

        assert folded[1]["index"] == 3
        assert folded[1]["raw"] == words[3]
        assert folded[1]["type"] == 0
        assert folded[1]["kind"] == "edge"
        assert folded[1]["payload"] == 0x03
        assert folded[1]["dt_raw"] == 15
        assert folded[1]["dt_ticks"] == 269
        assert folded[1]["dt_cycles"] == 269 * 8
        assert folded[1]["t_ticks"] == 274
        assert folded[1]["t_cycles"] == 274 * 8
        assert folded[1]["t_ns"] == pytest.approx(274 * 8 * 1e9 / 60_000_000.0)
        assert folded[1]["saturated"] is False
        assert folded[1]["wraps_folded"] == 2

        assert folded[2]["index"] == 5
        assert folded[2]["kind"] == "cap"
        assert folded[2]["payload"] == 0xAA
        assert folded[2]["dt_raw"] == 127
        assert folded[2]["dt_ticks"] == 227
        assert folded[2]["dt_cycles"] == 227 * 8
        assert folded[2]["t_ticks"] == 501
        assert folded[2]["t_cycles"] == 501 * 8
        assert folded[2]["t_ns"] == pytest.approx(501 * 8 * 1e9 / 60_000_000.0)
        assert folded[2]["saturated"] is True
        assert folded[2]["wraps_folded"] == 1

        # Raw mode: fold_wraps=False
        raw_events = decode_capture(words, prescaler=8, clk_hz=60_000_000.0, fold_wraps=False)
        assert len(raw_events) == 7
        assert [e["kind"] for e in raw_events] == [
            "edge",
            "wrap",
            "wrap",
            "edge",
            "wrap",
            "cap",
            "wrap",
        ]
        assert all(e["wraps_folded"] == 0 for e in raw_events)
        # Wraps must have saturated=False even when dt_raw == 127 (per sw/README.md)
        for wrap_idx in (1, 2, 4, 6):
            assert raw_events[wrap_idx]["saturated"] is False
        assert raw_events[3]["t_ticks"] == 274
        assert raw_events[5]["t_ticks"] == 501
        assert raw_events[5]["saturated"] is True
        assert raw_events[6]["t_ticks"] == 628

    def test_only_wraps_folded_returns_empty(self) -> None:
        words = [pack_cap(1, 127, 0xFF), pack_cap(1, 127, 0xFF)]
        assert decode_capture(words, fold_wraps=True) == []
        unfolded = decode_capture(words, fold_wraps=False)
        assert len(unfolded) == 2
        assert unfolded[1]["t_ticks"] == 254

    def test_leading_wrap_and_wrap_count_reset(self) -> None:
        words = [
            pack_cap(1, 127, 0xFF),  # idx 0: leading wrap
            pack_cap(0, 5, 0x01),    # idx 1: dt_ticks=132, wraps_folded=1
            pack_cap(1, 4, 0x42),    # idx 2: no preceding wrap -> wraps_folded=0, dt_ticks=4, t=136
        ]
        events = decode_capture(words, prescaler=1, clk_hz=60_000_000.0)
        assert len(events) == 2
        assert events[0]["index"] == 1
        assert events[0]["dt_ticks"] == 132
        assert events[0]["t_ticks"] == 132
        assert events[0]["wraps_folded"] == 1
        assert events[1]["index"] == 2
        assert events[1]["dt_ticks"] == 4
        assert events[1]["t_ticks"] == 136
        assert events[1]["wraps_folded"] == 0

    def test_log_analyzer_cli_json(self, tmp_path: pathlib.Path) -> None:
        import json
        import subprocess

        dump = tmp_path / "dump.hex"
        words = [
            pack_cap(0, 0, 0x01),
            pack_cap(1, 127, 0xFF),
            pack_cap(1, 3, 0x42),
        ]
        dump.write_text("\n".join(f"0x{w:04X}" for w in words) + "\n", encoding="utf-8")
        repo_root = pathlib.Path(__file__).resolve().parents[1]

        res = subprocess.run(
            [
                sys.executable,
                "-m",
                "sw.log_analyzer",
                str(dump),
                "-p",
                "64",
                "--clk-hz",
                "60000000",
                "--json",
            ],
            cwd=repo_root,
            capture_output=True,
            text=True,
            check=True,
        )
        parsed = json.loads(res.stdout)
        assert len(parsed) == 2
        assert parsed[1]["kind"] == "cap"
        assert parsed[1]["payload"] == 0x42
        assert parsed[1]["dt_ticks"] == 130
        assert parsed[1]["t_cycles"] == 130 * 64
        assert parsed[1]["wraps_folded"] == 1

        res_keep = subprocess.run(
            [
                sys.executable,
                "-m",
                "sw.log_analyzer",
                str(dump),
                "-p",
                "64",
                "--keep-wraps",
                "--json",
            ],
            cwd=repo_root,
            capture_output=True,
            text=True,
            check=True,
        )
        parsed_keep = json.loads(res_keep.stdout)
        assert len(parsed_keep) == 3
        assert parsed_keep[1]["kind"] == "wrap"

    @pytest.mark.parametrize("prescaler", [1, 8, 64, 512])
    @pytest.mark.parametrize("clk_hz", [60_000_000.0, 50_000_000.0])
    def test_prescaler_timing_math_all_divisors(
        self, prescaler: int, clk_hz: float
    ) -> None:
        words = [
            pack_cap(0, 1, 0x10),     # dt=1, t=1
            pack_cap(1, 127, 0xFF),   # wrap +127
            pack_cap(1, 3, 0x20),     # dt=130, t=131
        ]
        events = decode_capture(words, prescaler=prescaler, clk_hz=clk_hz)
        assert len(events) == 2

        # Event 0: 1 prescaled tick
        assert events[0]["dt_ticks"] == 1
        assert events[0]["dt_cycles"] == prescaler
        assert events[0]["t_ticks"] == 1
        assert events[0]["t_cycles"] == prescaler
        assert events[0]["t_ns"] == pytest.approx(prescaler * 1e9 / clk_hz)

        # Event 1: 130 prescaled ticks delta, 131 cumulative
        assert events[1]["dt_ticks"] == 130
        assert events[1]["dt_cycles"] == 130 * prescaler
        assert events[1]["t_ticks"] == 131
        assert events[1]["t_cycles"] == 131 * prescaler
        assert events[1]["t_ns"] == pytest.approx(131 * prescaler * 1e9 / clk_hz)

    @pytest.mark.parametrize("bad_prescaler", [0, 2, 3, 4, 16, 128, 1024, -1])
    def test_invalid_prescaler_raises_value_error(self, bad_prescaler: int) -> None:
        with pytest.raises(ValueError):
            decode_capture([pack_cap(0, 0, 0x00)], prescaler=bad_prescaler)

    def test_format_timeline_smoke(self) -> None:
        events = decode_capture(
            [pack_cap(0, 0, 0x01), pack_cap(1, 10, 0x42)],
            prescaler=1,
        )
        text = format_timeline(events)
        assert isinstance(text, str)
        assert len(text.strip()) > 0
        assert isinstance(format_timeline([]), str)
