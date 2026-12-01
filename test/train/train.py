#!/usr/bin/env python3
"""Training und Kreuzvalidierung des Personen-Modells (presence_model.h).

Stand 01.12.2026 (Claude). Methodik: Projekt-Doc "KLD7-Projektstand.md",
Befund "01.12.2026: Neutraining Detektor v1".

Ablauf (siehe LIESMICH.txt):
  1. FRAM-Zeilen aller Tage zeitlich sortiert -> fram.csv
     HMO2-Zeilen (Hue Sued) aller Tage          -> hmo2.csv
  2. featdump (featdump.cpp) rechnet mit dem echten presence_detector.h die
     21 Merkmale je Sekunde -> feat.bin
  3. python3 train.py --fram fram.csv --hmo2 hmo2.csv --feat feat.bin
         --tag0 2026-11-10 --tage 21 [--cv] [--out presence_model.h]

Labels:
  - Hue-Ausloesungen (HMO2 off->on) werden klassifiziert: Fahrzeug, wenn
    im Fenster -6...+4 s mind. 15 Punkte mit |v| >= 15 km/h liegen; Person,
    wenn im Fenster -15...+5 s mind. 30 langsame Punkte (|v| 0,8-10 km/h,
    r < 10 m, y >= 2,5 m) liegen; sonst unklar.
  - positiv: Sekunden -10...+5 s um eine Hue-Personen-Ausloesung mit
    mindestens einem Zonenpunkt im 3-s-Fenster
  - negativ: Sekunden mit Punkten, in denen Hue im Umkreis +-30 s nicht an
    war (Stichprobe 35 %)
Kreuzvalidierung: 7 Bloecke zu 3 Tagen. Kennzahlen wie auswertung.py.
"""
import argparse
import calendar
import re

import numpy as np

FEAT = ['nz', 'nzf', 'nfr', 'nall', 'nf', 'nfz', 'mmax', 'xr', 'xm', 'xsd', 'ym', 'mm', 'zfrac', 'zff',
        'nf10', 'nf_back', 'since_fast', 'nz6', 'nz_act6', 'nzh', 'nstreet']
RE_PT = re.compile(r'\[(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\]')


def ep(ts):
    """'YYYY-mm-dd HH:MM:SS.ffffff' Ortszeit -> Sekunden (Ortszeit als UTC, wie harness)."""
    return calendar.timegm((int(ts[0:4]), int(ts[5:7]), int(ts[8:10]), int(ts[11:13]), int(ts[14:16]), 0)) \
        + float(ts[17:])


def load_points(fn, t0, n):
    fast = np.zeros(n, np.int32); slown = np.zeros(n, np.int32); broad = np.zeros(n, np.int32)
    for line in open(fn):
        p = line.split('; ', 12)
        if p[0] != 'FRAM' or len(p) < 12:
            continue
        s = int(ep(p[1]) - t0)
        if s < 0 or s >= n:
            continue
        for m in RE_PT.finditer(p[11]):
            r = float(m.group(1)) / 100; v = abs(float(m.group(2))); a = np.radians(float(m.group(3)))
            x = r * np.sin(a); y = r * np.cos(a)
            if v >= 15: fast[s] += 1
            if 0.8 <= v <= 10 and r < 10 and y >= 2.5: slown[s] += 1
            if 0.8 <= v <= 10 and 2.5 <= y <= 10.5 and -12 <= x <= 3: broad[s] += 1
    return fast, slown, broad


def load_hue(fn, t0, n):
    rows = [l.rstrip('\r\n').split('; ') for l in open(fn) if l.startswith('HMO2')]
    t = np.array([ep(r[1]) for r in rows]) - t0
    s = np.array([r[2] == 'on' for r in rows])
    o = np.argsort(t, kind='stable'); t, s = t[o], s[o]
    on = np.zeros(n, bool); cur = False; last = 0
    for ti, si in zip(t, s):
        i = int(max(0, min(n, np.floor(ti)))); on[last:i] = cur; cur = si; last = i
    on[last:] = cur
    trig = t[s & ~np.r_[False, s[:-1]]]
    return on, trig[(trig >= 60) & (trig < n - 60)]


def load_feat(fn, t0, n):
    a = np.fromfile(fn, dtype=np.float64).reshape(-1, 25)
    s = (a[:, 0] - t0).astype(int); m = (s >= 0) & (s < n)
    F = np.zeros((n, 21)); F[s[m]] = a[m, 4:]
    return F


def hyst(p, on, off, k=4):
    a = np.zeros(p.size, bool); st = False; c = 0
    for i in range(p.size):
        if not st:
            if p[i] >= on: st = True; c = 0
        else:
            c = c + 1 if p[i] < off else 0
            if c >= k: st = False
        a[i] = st
    return a


def episodes(a):
    d = np.diff(np.r_[0, a.astype(np.int8), 0]); return np.where(d == 1)[0], np.where(d == -1)[0]


def metrics(det, pt, hue_on, broad, ndays):
    n = det.size
    s0, s1 = episodes(det); k = s0 >= 60; s0, s1 = s0[k], s1[k]
    cs = np.r_[0, np.cumsum(det)]
    hit = np.array([cs[int(t) + 6] - cs[int(t) - 15] > 0 for t in pt])
    lat = []
    for t, h in zip(pt, hit):
        if h:
            j = np.where((s0 <= int(t) + 5) & (s1 >= int(t) - 15))[0]
            lat.append(s0[j[0]] - t)
    lat = np.array(lat)
    hc = np.r_[0, np.cumsum(hue_on)]
    noh = sum(hc[min(n, b + 10)] - hc[max(0, a - 10)] == 0 for a, b in zip(s0, s1))
    L = []
    for a in s0:
        s, first, gap = a - 1, None, 0
        while s > a - 60:
            if broad[s] >= 3: first, gap = s, 0
            else:
                gap += 1
                if gap > 2: break
            s -= 1
        if first is not None: L.append(a - first)
    L = np.array(L)
    return dict(hit=hit.mean(), noh=noh / ndays, lat0=(lat <= 0).mean(), lat2=(lat <= 2).mean(), z3=(L <= 3).mean())


def labels(F, pt, hue_on, rng, negfrac):
    n = len(F)
    pos = np.zeros(n, bool)
    for t in pt:
        i = int(t); pos[max(0, i - 10):i + 6] = True
    pos &= F[:, 0] > 0
    hc = np.r_[0, np.cumsum(hue_on)]; idx = np.arange(n)
    near = (hc[np.minimum(n, idx + 31)] - hc[np.maximum(0, idx - 30)]) > 0
    neg = (~near) & (F[:, 3] > 0) & (rng.random(n) < negfrac)
    return pos, neg


def fit(X, y, seed):
    from sklearn.ensemble import RandomForestRegressor
    m = RandomForestRegressor(n_estimators=10, max_depth=5, min_samples_leaf=30, random_state=seed, n_jobs=-1)
    return m.fit(X.astype(np.float32), y)


def export(m, fn, info):
    nodes, off = [], []
    for est in m.estimators_:
        tr = est.tree_; off.append(len(nodes))
        for i in range(tr.node_count):
            f = int(tr.feature[i]) if tr.children_left[i] != -1 else -1
            nodes.append((f, float(tr.threshold[i]) if f >= 0 else 0.0,
                          int(tr.children_left[i]), int(tr.children_right[i]), float(tr.value[i].ravel()[0])))
    with open(fn, 'w', newline='\r\n') as o:
        o.write(f'// Automatisch erzeugt von test/train/train.py am {info["datum"]} - nicht von Hand aendern.\n')
        o.write(f'// Random Forest: 10 Baeume, Tiefe 5, min_samples_leaf 30, trainiert auf FRAM-Logs {info["zeitraum"]}.\n')
        o.write(f'// Merkmale aus presence_detector.h mit Personenzone {info["zone"]}.\n')
        o.write('// Vergleich wie sklearn: (double)(float)x <= threshold -> links.\n')
        o.write('#pragma once\n#include <cstdint>\n\nnamespace esphome {\nnamespace kld7 {\nnamespace presence_model {\n\n')
        o.write('static const int NUM_FEATURES = 21;\n')
        o.write('// Reihenfolge der Merkmale: ' + ', '.join(FEAT) + '\n')
        o.write('struct Node { int8_t feature; double threshold; int16_t left; int16_t right; double value; };\n\n')
        o.write(f'static const int NUM_TREES = {len(off)};\n')
        o.write('static const int TREE_OFFSET[NUM_TREES] = {' + ', '.join(map(str, off)) + '};\n')
        o.write(f'static const Node NODES[{len(nodes)}] = {{\n')
        for f, th, l, r, v in nodes:
            o.write(f'  {{{f}, {th!r}, {l}, {r}, {v!r}}},\n')
        o.write('};\n\ninline double predict(const double* x) {\n  double sum = 0.0;\n'
                '  for (int t = 0; t < NUM_TREES; t++) {\n    const Node* tree = NODES + TREE_OFFSET[t];\n'
                '    int i = 0;\n    while (tree[i].feature >= 0) {\n'
                '      i = ((double)(float) x[tree[i].feature] <= tree[i].threshold) ? tree[i].left : tree[i].right;\n'
                '    }\n    sum += tree[i].value;\n  }\n  return sum / NUM_TREES;\n}\n\n'
                '}  // namespace presence_model\n}  // namespace kld7\n}  // namespace esphome\n')
    return len(nodes)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fram', required=True); ap.add_argument('--hmo2', required=True)
    ap.add_argument('--feat', required=True); ap.add_argument('--tag0', required=True)
    ap.add_argument('--tage', type=int, required=True)
    ap.add_argument('--cv', action='store_true'); ap.add_argument('--out')
    ap.add_argument('--on', type=float, nargs='*', default=[0.85, 0.88, 0.90, 0.92, 0.94])
    ap.add_argument('--seed', type=int, default=1); ap.add_argument('--zone', default='?')
    a = ap.parse_args()
    t0 = calendar.timegm(tuple(map(int, a.tag0.split('-'))) + (0, 0, 0)); n = a.tage * 86400
    fast, slown, broad = load_points(a.fram, t0, n)
    hue_on, trig = load_hue(a.hmo2, t0, n)
    cf = np.r_[0, np.cumsum(fast)]; cs = np.r_[0, np.cumsum(slown)]
    cls = np.array(['F' if cf[int(t) + 5] - cf[int(t) - 6] >= 15 else
                    'P' if cs[int(t) + 6] - cs[int(t) - 15] >= 30 else 'U' for t in trig])
    pt = trig[cls == 'P']
    print(f'Hue-Ausloesungen {len(trig)}: Person {len(pt)}, Fahrzeug {(cls == "F").sum()}, unklar {(cls == "U").sum()}')
    F = load_feat(a.feat, t0, n)
    rng = np.random.default_rng(a.seed)
    pos, neg = labels(F, pt, hue_on, rng, 0.35)
    day = np.arange(n) // 86400
    if a.cv:
        p = np.zeros(n)
        for k in range(0, a.tage, 3):
            te = (day >= k) & (day < k + 3); tr = ~te & (pos | neg)
            m = fit(F[tr], pos[tr].astype(float), a.seed)
            i = np.where(te & (F[:, 3] > 0))[0]; p[i] = m.predict(F[i].astype(np.float32))
        for on in a.on:
            r = metrics(hyst(p, on, on / 2), pt, hue_on, broad, a.tage)
            print(f'CV PERSON_ON {on:.2f} OFF {on / 2:.3f}: Treffer {100 * r["hit"]:.1f} %, ohne Hue {r["noh"]:.1f}/Tag, '
                  f'an bis Hue {100 * r["lat0"]:.0f} %, bis Hue+2 {100 * r["lat2"]:.0f} %, <=3 s ab Zonensignal {100 * r["z3"]:.0f} %')
    if a.out:
        tr = pos | neg
        m = fit(F[tr], pos[tr].astype(float), a.seed)
        import datetime
        last = datetime.date(*map(int, a.tag0.split('-'))) + datetime.timedelta(days=a.tage - 1)
        k = export(m, a.out, dict(datum=datetime.date.today().strftime('%d.%m.%Y'),
                                  zeitraum=f'{a.tag0[8:10]}.{a.tag0[5:7]}.-{last:%d.%m.%Y}', zone=a.zone))
        print(f'{a.out}: {k} Knoten')


if __name__ == '__main__':
    main()
