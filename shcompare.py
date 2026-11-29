#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Momchil Uzunov
"""
shcompare.py — compares a sondeshow log (SondeHub format, one JSON per line) with the data
SondeHub has for the same sonde (from the other receivers).

    python3 shcompare.py sondehub.log [more logs...]
    python3 shcompare.py log --ref Y1623224.json      # an already downloaded file, no network
    python3 shcompare.py log --save                   # keeps the downloaded data next to the log
    python3 shcompare.py log --csv out.csv            # every matched frame, field by field

SondeHub keeps one record per second (from whichever receiver came first), so the frames are
matched by "datetime", rounded to the second. If almost nothing matches, offsets of ±5 s are
tried — that shows a timing error (e.g. GPS vs UTC, 18 s, is tried too).

Only the serial number is sent to SondeHub — nothing from the log (position, callsign) leaves the computer.
"""
import argparse, csv, gzip, json, math, os, sys, urllib.parse, urllib.request
from collections import Counter, defaultdict
from datetime import datetime, timezone

API = "https://api.v2.sondehub.org/sonde/"

# field: (tolerance, unit, kind) — kind: num, angle, exact
FIELDS = {
    "pos":      (20,   "m",   "num"),     # horizontal distance between lat/lon
    "alt":      (10,   "m",   "num"),
    "vel_h":    (1.0,  "m/s", "num"),
    "vel_v":    (1.0,  "m/s", "num"),
    "heading":  (10,   "°",   "angle"),
    "temp":     (1.0,  "°C",  "num"),
    "humidity": (5,    "%",   "num"),
    "batt":     (0.15, "V",   "num"),
    "sats":     (0,    "",    "exact"),
    "frame":    (0,    "",    "exact"),
    "burst_timer": (110, "s", "exact"),   # RS41 sends it once every ~51 frames -> up to 2 cycles behind
}
INFO_FIELDS = ("frequency",)              # depends on the receiver — for information only
SKIP_KEYS = {"uploader_callsign", "uploader_position", "uploader_antenna", "uploader_alt",
             "software_name", "software_version", "time_received", "position", "snr", "rssi",
             "rs41_subframe"}


def ts(s):
    """ISO time -> seconds since 1970 (float)."""
    s = s.strip().replace("Z", "+00:00")
    if "." in s:                                   # fromisoformat wants at most 6 fraction digits
        a, b = s.split(".", 1)
        frac, tz = (b.split("+", 1) + [""])[:2] if "+" in b else (b, "")
        s = a + "." + frac[:6].ljust(6, "0") + ("+" + tz if tz else "")
    d = datetime.fromisoformat(s)
    if d.tzinfo is None:
        d = d.replace(tzinfo=timezone.utc)
    return d.timestamp()


def fmt_t(t):
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%d %H:%M:%S")


def dist_m(a1, o1, a2, o2):
    r = math.pi / 180
    x = (o2 - o1) * r * math.cos((a1 + a2) / 2 * r)
    y = (a2 - a1) * r
    return math.hypot(x, y) * 6371000


def load_log(path):
    """log -> {serial number: [records]}; skips unreadable lines."""
    out, bad = defaultdict(list), 0
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                d = json.loads(line)
                d["_t"] = ts(d["datetime"])
                out[d["serial"]].append(d)
            except (ValueError, KeyError, TypeError):
                bad += 1
    if bad:
        print(f"  {bad} unreadable lines in {path}")
    return out


def fetch(serial):
    req = urllib.request.Request(API + urllib.parse.quote(serial),
                                 headers={"User-Agent": "sondeshow-shcompare",
                                          "Accept-Encoding": "gzip"})
    with urllib.request.urlopen(req, timeout=180) as r:   # follows the redirect to S3 by itself
        data = r.read()
        if r.headers.get("Content-Encoding") == "gzip" or data[:2] == b"\x1f\x8b":
            data = gzip.decompress(data)
    return json.loads(data)


def load_ref(path):
    op = gzip.open if path.endswith(".gz") else open
    with op(path, "rt", encoding="utf-8") as f:
        txt = f.read()
    try:
        d = json.loads(txt)
    except ValueError:                                     # JSON per line too
        d = [json.loads(l) for l in txt.splitlines() if l.strip()]
    return d if isinstance(d, list) else [d]


def diff(field, a, b):
    """our a minus their b; None if one of them lacks it."""
    if field == "pos":
        if None in (a.get("lat"), a.get("lon"), b.get("lat"), b.get("lon")):
            return None
        return dist_m(a["lat"], a["lon"], b["lat"], b["lon"])
    x, y = a.get(field), b.get(field)
    if not isinstance(x, (int, float)) or not isinstance(y, (int, float)):
        return None
    if FIELDS.get(field, (0, 0, ""))[2] == "angle":
        return (x - y + 540) % 360 - 180
    return x - y


def best_shift(ours, ref_by_s):
    """offset (s) at which the most frames match almost exactly (within 3 m) by position.
    The sonde moves slowly, so a coarse threshold (50 m) would accept the neighbouring second too."""
    best = (0, -1)
    for sh in [0] + [x for x in range(-5, 6) if x] + [-18, 18]:
        n = 0
        for d in ours:
            r = ref_by_s.get(round(d["_t"]) + sh)
            x = diff("pos", d, r) if r else None
            if x is not None and x < 3:
                n += 1
        if n > best[1] * 1.5 + 5:             # another offset wins only clearly
            best = (sh, n)
    return best


def compare(serial, ours, ref, csv_w):
    print(f"\n=== {serial}  ({ours[0].get('type', '?')})")
    ours.sort(key=lambda d: d["_t"])
    ref = [r for r in ref if r.get("serial") == serial and r.get("datetime")]
    for r in ref:
        r["_t"] = ts(r["datetime"])
    ref.sort(key=lambda d: d["_t"])
    if not ref:
        print("  SondeHub has no data for this sonde.")
        return False
    t0, t1 = ours[0]["_t"], ours[-1]["_t"]
    print(f"  our log:   {len(ours)} frames, {fmt_t(t0)} … {fmt_t(t1)} UTC")
    print(f"  SondeHub:  {len(ref)} frames, {fmt_t(ref[0]['_t'])} … {fmt_t(ref[-1]['_t'])} UTC")

    # repeats in our log
    secs = Counter(round(d["_t"]) for d in ours)
    dup = sum(c - 1 for c in secs.values() if c > 1)
    if dup:
        print(f"  WARNING: {dup} frames with a repeated time in our log")

    ref_by_s = {}
    for r in ref:
        ref_by_s.setdefault(round(r["_t"]), r)

    sh, n = best_shift(ours, ref_by_s)
    if sh:
        print(f"  WARNING: our time is offset by {-sh:+d} s from SondeHub "
              f"({n} frames match with the offset) — comparing with the offset")

    pairs = []
    for d in ours:
        r = ref_by_s.get(round(d["_t"]) + sh)
        if r:
            pairs.append((d, r))
    in_range = [r for r in ref if t0 - 1 <= r["_t"] - sh <= t1 + 1]
    print(f"  matched by time: {len(pairs)} of our {len(ours)}; "
          f"SondeHub has {len(in_range)} frames in our interval")
    if not pairs:
        print("  No common frames — nothing to compare.")
        return False
    dts = [d["_t"] - r["_t"] for d, r in pairs]
    print(f"  fractional time difference: mean {sum(dts)/len(dts):+.3f} s, "
          f"max. {max(dts, key=abs):+.3f} s")
    srcs = Counter(r.get("software_name", "?") for _, r in pairs)
    print("  compared against: " + ", ".join(f"{k} {v}" for k, v in srcs.most_common()))

    # fields the others send and we do not (and the other way round)
    k_ours = Counter(k for d, _ in pairs for k in d if not k.startswith("_"))
    k_ref = Counter(k for _, r in pairs for k in r if not k.startswith("_"))
    miss = [(k, c) for k, c in k_ref.items() if k not in SKIP_KEYS and k_ours[k] < c * 0.5]
    extra = [k for k in k_ours if k not in SKIP_KEYS and k not in k_ref]
    if miss:
        print("  fields in SondeHub that we lack (or rarely have): "
              + ", ".join(f"{k} ({c})" for k, c in sorted(miss)))
    if extra:
        print("  fields only we have: " + ", ".join(sorted(extra)))
    for k in ("manufacturer", "type", "subtype", "ref_datetime", "ref_position"):
        a = Counter(d.get(k) for d, _ in pairs if d.get(k) is not None)
        b = Counter(r.get(k) for _, r in pairs if r.get(k) is not None)
        if a and b and a.most_common(1)[0][0] != b.most_common(1)[0][0]:
            print(f"  WARNING: {k}: ours {a.most_common(1)[0][0]!r}, "
                  f"SondeHub {b.most_common(1)[0][0]!r}")

    print(f"\n  {'field':<12}{'n':>6}{'median':>10}{'med.|Δ|':>10}{'max.|Δ|':>10}"
          f"{'over tol.':>12}  tolerance")
    all_ok = True
    worst, notes = {}, []
    sw = lambda r: f"{r.get('software_name', '?')} {r.get('software_version', '')}".strip()
    for f, (tol, unit, kind) in FIELDS.items():
        ds = [(diff(f, d, r), d, r) for d, r in pairs]
        ds = [x for x in ds if x[0] is not None]
        if not ds:
            continue
        v = sorted(x[0] for x in ds)
        over = [x for x in ds if abs(x[0]) > tol]
        med = v[len(v) // 2]
        amed = sorted(abs(x) for x in v)[len(v) // 2]
        mx = max(ds, key=lambda x: abs(x[0]))
        bad = len(over) > 0.02 * len(ds)
        mark = ""
        if bad:
            # whether the differences are only against some programs (a different way of counting)
            per = defaultdict(lambda: [0, 0])
            for x, _, r in ds:
                per[sw(r)][0] += 1
                per[sw(r)][1] += abs(x) > tol
            good = [k for k, (n, o) in per.items() if n >= 30 and o <= 0.02 * n]
            if good:
                mark = "  (only against some programs)"
                notes.append(f"{f}: matches " + ", ".join(f"{k} ({per[k][0]})" for k in sorted(good))
                             + "; differs from " + ", ".join(
                                 f"{k} ({100*o/n:.0f}% of {n})" for k, (n, o) in sorted(per.items())
                                 if k not in good and o))
            else:
                mark = "  <-"
                all_ok = False
        elif over:
            mark = "  (single)"
        prec = 0 if kind == "exact" else 2
        print(f"  {f:<12}{len(ds):>6}{med:>10.{prec}f}{amed:>10.{prec}f}{abs(mx[0]):>10.{prec}f}"
              f"{len(over):>8} ({100*len(over)/len(ds):4.1f}%)  {tol:g} {unit}{mark}")
        if over:
            worst[f] = sorted(over, key=lambda x: -abs(x[0]))[:3]
    for f in INFO_FIELDS:
        v = [x for x in (diff(f, d, r) for d, r in pairs) if x is not None]
        if v:
            print(f"  {f:<12}{len(v):>6}{sorted(v)[len(v)//2]*1e3:>9.1f}k"
                  f"   (the frequency depends on the receiver — for information only, in kHz)")

    for n in notes:
        print("  " + n)
    if worst:
        print("\n  largest differences (ours / SondeHub):")
        for f, lst in worst.items():
            for dd, d, r in lst:
                if f == "pos":
                    a = f"{d['lat']:.5f},{d['lon']:.5f}"
                    b = f"{r['lat']:.5f},{r['lon']:.5f}"
                else:
                    a, b = d.get(f), r.get(f)
                print(f"    {f:<10} {d['datetime'][:19]}  {a} / {b}  Δ={dd:+.2f}"
                      f"  [{r.get('software_name', '?')}]")

    # gaps: frames in SondeHub in our interval that we do not have
    have = set(round(d["_t"]) + sh for d in ours)
    gaps, run = [], None
    for r in in_range:
        s = round(r["_t"])
        if s in have:
            if run:
                gaps.append(run); run = None
        else:
            run = [run[0], s] if run else [s, s]
    if run:
        gaps.append(run)
    long_gaps = [g for g in gaps if g[1] - g[0] >= 30]
    if long_gaps:
        print(f"\n  longer gaps on our side (≥30 s) while SondeHub has frames: {len(long_gaps)}")
        for g in long_gaps[:10]:
            print(f"    {fmt_t(g[0])} … {fmt_t(g[1])[11:]}  ({g[1]-g[0]+1} s)")

    if csv_w:
        for d, r in pairs:
            row = [serial, d["datetime"], r.get("software_name", "")]
            for f in FIELDS:
                x = diff(f, d, r)
                row.append("" if x is None else f"{x:.3f}")
            csv_w.writerow(row)

    print("\n  RESULT: " + ("matches SondeHub within the tolerances." if all_ok
                         else "some fields differ beyond the tolerance (marked with <-)."))
    return all_ok


def main():
    ap = argparse.ArgumentParser(description="Compares a sondeshow log with the data in SondeHub.")
    ap.add_argument("logs", nargs="+", help="sondeshow log file(s) (JSON per line)")
    ap.add_argument("--ref", help="an already downloaded JSON from SondeHub (instead of downloading)")
    ap.add_argument("--save", action="store_true", help="keeps the downloaded data as <serial>.sondehub.json next to the log")
    ap.add_argument("--csv", help="writes the differences for every frame to CSV")
    a = ap.parse_args()

    csv_f = open(a.csv, "w", newline="", encoding="utf-8") if a.csv else None
    csv_w = csv.writer(csv_f) if csv_f else None
    if csv_w:
        csv_w.writerow(["serial", "datetime", "ref_software"] + [f"d_{f}" for f in FIELDS])

    ok = True
    for path in a.logs:
        print(f"\n### {path}")
        for serial, ours in load_log(path).items():
            cache = os.path.join(os.path.dirname(os.path.abspath(path)), f"{serial}.sondehub.json")
            try:
                if a.ref:
                    ref = load_ref(a.ref)
                elif os.path.exists(cache):
                    print(f"  using {cache}")
                    ref = load_ref(cache)
                else:
                    print(f"  downloading {serial} from SondeHub …")
                    ref = fetch(serial)
                    if a.save:
                        with open(cache, "w", encoding="utf-8") as f:
                            json.dump(ref, f)
            except Exception as e:
                print(f"  {serial}: cannot get the data from SondeHub: {e}")
                ok = False
                continue
            ok &= compare(serial, ours, ref, csv_w)
    if csv_f:
        csv_f.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
