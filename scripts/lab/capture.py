#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""capture.py <profile.txt> <log> <deadline_s>: one run of apps/lte_sockets with the console port kept open: load the
SIM (board.sim_load's exchange; nothing read before "SoftSIM profile loaded" is ever written anywhere), then every
console line to <log> with the seconds since the SIM was in, until the app's last line ("internal heap:") or the
deadline. Prints the app's own lines (lte_sockets / lte_netif) as they come. Exit 0 = the app ended by itself."""
import re, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import board as BOARD  # noqa: E402
from board import strip_ansi, wait_for  # noqa: E402

profile = Path(sys.argv[1]).read_bytes().rstrip(b'\r\n')
deadline_s = float(sys.argv[3])
assert re.fullmatch(rb'[0-9a-fA-F]+', profile) and len(profile) % 2 == 0 and len(profile) <= 512
with BOARD.Port(timeout=0.2, write_timeout=3) as dev, open(sys.argv[2], 'w') as log:
    dev.reset_input_buffer()
    dev.write(BOARD.INTERRUPT + b'\r')
    wait_for(dev, (BOARD.PROMPT.encode(),), lines=False)
    dev.reset_input_buffer()
    dev.write(f'softsim load {len(profile)}\r'.encode())
    wait_for(dev, (b'SoftSIM ready',))
    dev.write(profile + b'\n')
    if wait_for(dev, (b'SoftSIM profile loaded', b'SoftSIM profile rejected')) != b'SoftSIM profile loaded':
        sys.exit('SIM rejected')
    t0 = time.monotonic()
    log.write(f'# SIM loaded {time.strftime("%F %T")}\n')
    buf, done_at, low = b'', None, profile.lower()
    while time.monotonic() - t0 < deadline_s and (done_at is None or time.monotonic() < done_at):
        buf += dev.read(4096)
        *lines, buf = buf.split(b'\n')
        for raw in lines:
            line = strip_ansi(raw).rstrip(b'\r')
            if low in line.lower() or low[:32] in line.lower(): line = b'<redacted>'
            text = line.decode('utf8', 'replace')
            log.write(f'{time.monotonic() - t0:8.3f} {text}\n')
            if re.search(r'\b(lte_sockets|lte_netif): ', text): print(f'{time.monotonic() - t0:8.3f} {text}', flush=True)
            if 'internal heap:' in text and done_at is None: done_at = time.monotonic() + 2
    print(f'run ended after {time.monotonic() - t0:.1f} s: {"app done" if done_at else "DEADLINE"}', flush=True)
    sys.exit(0 if done_at else 2)
