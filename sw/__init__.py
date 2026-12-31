# SPDX-License-Identifier: Apache-2.0
"""SISTER v1.2.2 Python Toolchain Package.

Provides:
- ``sw.assembler``: ``.sister`` assembly language compiler to 16-bit machine words.
- ``sw.host_driver``: Mode-0 Host SPI driver (``SisterHostDriver``) and CSR/CMD constants.
- ``sw.log_analyzer``: 16-bit Capture SRAM decoder and timeline formatter.
"""

from .assembler import assemble, assemble_file, assemble_with_labels
from .host_driver import SisterHostDriver
from .log_analyzer import (
    PRESCALER_CODES,
    PRESCALER_DIVS,
    decode_capture,
    decode_record,
    format_timeline,
    prescaler_from_code,
)

__all__ = [
    "assemble",
    "assemble_file",
    "assemble_with_labels",
    "SisterHostDriver",
    "PRESCALER_CODES",
    "PRESCALER_DIVS",
    "decode_capture",
    "decode_record",
    "format_timeline",
    "prescaler_from_code",
]
