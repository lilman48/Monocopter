"""The Python log decoder must read exactly what the firmware writes.

Builds records with the firmware's own C++ code (sealRecord, LogRecord) and
decodes them with tools/decode_log.py.
"""

from __future__ import annotations

import importlib.util
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
CXX = shutil.which("g++") or shutil.which("clang++")

spec = importlib.util.spec_from_file_location("decode_log", REPO / "tools" / "decode_log.py")
decode_log = importlib.util.module_from_spec(spec)
spec.loader.exec_module(decode_log)

WRITER = r"""
#include <stdio.h>
#include "log_format.h"
int main(int, char** argv) {
  FILE* f = fopen(argv[1], "wb");
  for (int k = 0; k < 50; ++k) {
    mono::LogRecord r = {};
    r.state = 1; r.mode = 1; r.rc_lq = 100; r.t_us = 1000000u + 10000u * k;
    for (int i = 0; i < 13; ++i) r.x[i] = 0.01f * i + k;
    r.x[2] = 0.02f * k;  // height climbs
    r.u[4] = 2300.0f;
    r.sp[2] = 0.5f; r.vbat = 16.2f; r.throttle = 0.55f; r.loop_us = 42;
    mono::sealRecord(r);
    fwrite(&r, sizeof(r), 1, f);
    if (k == 20) fputc(0x55, f);  // a stray byte: the decoder must resync
  }
  fwrite("\x43\x4d\x01", 3, 1, f);  // a record cut off by a battery pull
  fclose(f);
}
"""


@pytest.mark.skipif(CXX is None, reason="no C++ compiler")
def test_decoder_reads_firmware_records(tmp_path):
    src = tmp_path / "writer.cpp"
    src.write_text(WRITER)
    exe = tmp_path / "writer"
    subprocess.run([CXX, "-std=c++17", f"-I{REPO / 'firmware/lib/core/src'}", str(src),
                    "-o", str(exe)], check=True)
    log = tmp_path / "LOG00001.BIN"
    subprocess.run([str(exe), str(log)], check=True)

    cols, skipped = decode_log.decode(log.read_bytes())
    assert len(cols["t"]) == 50
    assert skipped >= 1
    assert cols["t"][-1] == pytest.approx(0.49)
    np.testing.assert_allclose(cols["z"], 0.02 * np.arange(50), atol=1e-6)
    assert cols["omega_cmd"][0] == pytest.approx(2300)
    assert decode_log.main([str(log), "--no-plot"]) == 0
