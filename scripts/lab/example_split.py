#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""example_split.py <fly_dir> ...: the yardstick for the example app (apps/lte_sockets runs, .build/runs/fly_*/run*.log).
Per run: steps passed (address, lookup, udp, tcp), time to the TCP step; pooled: seconds by kind (failed sign-ins,
sign-ins that worked, links up until they ended ok / silent), failed sign-in reasons, sign-ins after a link end."""
import re, sys, glob, collections
tot = collections.Counter(); reasons = collections.Counter(); after = collections.Counter(); ends = collections.Counter()
steps = collections.Counter(); runs = 0; tcp_t = []
for d in sys.argv[1:]:
    for f in sorted(glob.glob(d.rstrip('/') + '/run*.log')):
        runs += 1; t_sign = t_ip = last_end = None; got_tcp = None
        for l in open(f, errors='replace'):
            m = re.match(r'\s*([\d.]+) .*lte_sockets: (.*)', l)
            if not m: continue
            t = float(m.group(1)); s = m.group(2)
            st = re.match(r'step (\w+)( on a new socket after the link loss)?: OK', s)
            if st: steps[st.group(1) + ('_after_loss' if st.group(2) else '')] += 1
            if st and st.group(1) == 'tcp' and got_tcp is None: got_tcp = t
            if s.startswith('signing in'): t_sign = t
            elif s.startswith('sign-in failed') or s.startswith('LTE connected'):
                ok = s.startswith('LTE connected')
                r = 'OK' if ok else re.match(r'sign-in failed: (.*?) \(', s).group(1)
                tot['sign-ins that worked' if ok else 'failed sign-ins'] += t - (t_sign if t_sign is not None else t)
                if not ok: reasons[r] += 1
                near = last_end is not None and t_sign is not None and t_sign - last_end < 15
                after[('within 15 s of a link end' if near else 'other', 'address' if ok else 'failed')] += 1
                if ok: t_ip = t
            elif s.startswith('link ended'):
                r = re.match(r'link ended: (.*?) \(', s).group(1); ends[r] += 1
                if t_ip is not None: tot['link up, ended: ' + r] += t - t_ip
                last_end = t; t_ip = None
        tcp_t.append(got_tcp)
print(f'{runs} runs; steps passed: ' + ', '.join(f'{k} {steps[k]}' for k in ('address', 'lookup', 'udp', 'tcp', 'udp_after_loss')))
done = sorted(x for x in tcp_t if x is not None)
print('time to the TCP step (s):', ' '.join(f'{x:.0f}' for x in done), f'| not reached {len(tcp_t) - len(done)}')
s = sum(tot.values()) or 1
for k, v in tot.most_common(): print(f'  {v:6.0f} s {100 * v / s:3.0f} %  {k}')
print('failed sign-ins by reason:', dict(reasons.most_common()))
print('sign-ins:', dict(after)); print('link ends:', dict(ends))
