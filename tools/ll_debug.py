#!/usr/bin/env python3
"""Laptop-side Limelight debug monitor (no dependencies, stdlib only).

Talks to the Limelight REST API directly on port 5807 (same endpoint the FTC
Limelight3A driver uses), so you can verify the camera, pipeline, tag IDs, tx/ty
angles and latency before the robot is even plugged in.

  python3 ll_debug.py                 # live view, 10 Hz
  python3 ll_debug.py --once          # one snapshot, exit code 0/1
  python3 ll_debug.py --json          # raw /results JSON
  python3 ll_debug.py --tag 35        # only report this tag id
  python3 ll_debug.py --calibrate 24  # tag is 24 in away right now -> print distance scale
"""

import argparse
import json
import math
import sys
import time
import urllib.error
import urllib.request

DEFAULT_HOSTS = ["172.29.0.1:5807", "limelight.local:5807"]


def get(host, path, timeout=2.0):
    with urllib.request.urlopen("http://%s%s" % (host, path), timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", "replace"))


def pick_host(explicit):
    hosts = [explicit] if explicit else DEFAULT_HOSTS
    for h in hosts:
        try:
            get(h, "/status")
            return h
        except Exception:
            continue
    return None


def tags_from(results, want_tag):
    tags = []
    for t in results.get("Fiducial", []) or []:
        if want_tag and int(t.get("fID", -1)) != want_tag:
            continue
        tags.append(t)
    tags.sort(key=lambda t: t.get("ta", 0), reverse=True)
    return tags


def check(results, status):
    """Return list of (ok, message) health checks."""
    out = []
    fid = results.get("Fiducial") or []
    out.append((bool(fid), "tags detected: %d" % len(fid)))
    out.append((results.get("pTYPE") == "pipe_fiducial",
                "pipeline type: %s (want pipe_fiducial)" % results.get("pTYPE")))
    fps = status.get("fps", 0)
    out.append((fps > 10, "fps: %.1f (want > 10)" % fps))
    temp = status.get("temp", 0)
    out.append((temp < 80, "temp: %.1f C" % temp))
    tl = results.get("tl", 0)
    out.append((tl < 120, "total latency: %.1f ms" % tl))
    # MegaTag / 3D pose needs the camera-intrinsics calibration done on the Limelight
    per_tag = results.get("Fiducial") or []
    has_3d = any(t.get("t6d_ts") for t in per_tag)
    if per_tag:
        out.append((has_3d,
                    "3D tag pose: %s" % ("available" if has_3d else
                                        "EMPTY - run the Limelight camera calibration + field map if you want botpose")))
    return out


def evaluate(host, seconds):
    """Grade detection quality: how reliably each tag is seen, and how noisy its angle is.

    Lighting problems show up as tags that appear in only part of the frames (flicker) or an
    area that jumps around. A solid setup sees the same tag in >90% of frames with a stable ta.
    """
    counts = {}
    areas = {}
    angles = {}
    frames = 0
    t0 = time.time()
    while time.time() - t0 < seconds:
        try:
            res = get(host, "/results")
        except Exception as e:
            print("poll failed: %s" % e)
            time.sleep(0.2)
            continue
        frames += 1
        for t in res.get("Fiducial", []) or []:
            tid = int(t.get("fID", -1))
            counts[tid] = counts.get(tid, 0) + 1
            areas.setdefault(tid, []).append(t.get("ta", 0))
            angles.setdefault(tid, []).append(t.get("tx", 0))
        time.sleep(0.1)   # 10 Hz: the LL HTTP server stalls above ~20 Hz

    try:
        st = get(host, "/status", timeout=3.0)
    except Exception:
        st = {}
    print("frames polled: %d over %.1f s   fps: %.1f   temp: %.1f C" %
          (frames, seconds, st.get("fps", 0), st.get("temp", 0)))
    print()
    print("%-6s %-10s %-16s %-16s %s" % ("tag", "seen", "ta mean+-sd", "tx mean+-sd", "verdict"))
    for tid in sorted(counts, key=lambda k: -counts[k]):
        seen = 100.0 * counts[tid] / max(frames, 1)
        a = areas[tid]
        x = angles[tid]
        am = sum(a) / len(a)
        asd = (sum((v - am) ** 2 for v in a) / len(a)) ** 0.5
        xm = sum(x) / len(x)
        xsd = (sum((v - xm) ** 2 for v in x) / len(x)) ** 0.5
        if seen < 60:
            verdict = "FLICKER - raise exposure/gain or lower black level"
        elif asd > am * 0.25:
            verdict = "NOISY AREA - exposure too low or tag is at the frame edge"
        elif xsd > 1.5:
            verdict = "jumpy angle - motion blur or turret oscillation"
        else:
            verdict = "solid"
        print("%-6d %-10s %-16s %-16s %s" %
              (tid, "%.0f%%" % seen, "%.4f+-%.4f" % (am, asd), "%.1f+-%.1f" % (xm, xsd), verdict))

    print()
    print("definition of good: every tag you care about >90% of frames, ta sd < 10%, tx sd < 1 deg")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", help="host:port, default autodetect (172.29.0.1:5807, limelight.local:5807)")
    ap.add_argument("--once", action="store_true", help="single snapshot then exit")
    ap.add_argument("--json", action="store_true", help="dump raw /results JSON")
    ap.add_argument("--tag", type=int, default=0, help="only report this AprilTag id")
    ap.add_argument("--hz", type=float, default=10.0, help="poll rate")
    ap.add_argument("--calibrate", type=float, default=0,
                    help="known distance in inches to the biggest tag right now")
    ap.add_argument("--evaluate", type=float, default=0, metavar="SECONDS",
                    help="watch for N seconds and grade detection quality in this lighting")
    args = ap.parse_args()

    host = pick_host(args.host)
    if not host:
        print("no Limelight found. Tried %s" % ", ".join(DEFAULT_HOSTS))
        print("check: same subnet? curl http://<ll-ip>:5807/status")
        return 2

    if args.json:
        print(json.dumps(get(host, "/results"), indent=1))
        return 0

    if args.calibrate:
        res = get(host, "/results")
        tags = tags_from(res, args.tag)
        if not tags:
            print("no tag visible, cannot calibrate")
            return 1
        ta = tags[0]["ta"]
        # ta (percent of image area) falls off as 1/d^2  =>  d = K / sqrt(ta)
        k = args.calibrate * math.sqrt(ta)
        print("distance scale K = %.3f   (distance_in = K / sqrt(ta))" % k)
        print("put DIST_K = %.3f in ll_debug.py to use it" % k)
        return 0

    if args.evaluate:
        return evaluate(host, args.evaluate)

    print("limelight: %s" % host)
    print("%-8s %-5s %-7s %-7s %-7s %-7s %s" %
          ("tag", "ta%", "tx", "ty", "age_ms", "fps", "latency_ms"))
    last_ts = None
    try:
        while True:
            try:
                res = get(host, "/results")
                st = get(host, "/status")
            except Exception as e:
                print("poll failed: %s" % e)
                time.sleep(1)
                continue

            tags = tags_from(res, args.tag)
            ts = res.get("ts")
            advancing = last_ts is None or ts != last_ts
            last_ts = ts

            if tags:
                t = tags[0]
                print("%-8d %-5.2f %-7.2f %-7.2f %-7s %-7.1f %.1f%s" % (
                    int(t.get("fID", -1)), t.get("ta", 0), t.get("tx", 0), t.get("ty", 0),
                    "-", st.get("fps", 0), res.get("tl", 0), "" if advancing else "  STALE"))
            else:
                print("%-8s %-5s %-7s %-7s %-7s %-7.1f %.1f%s" % (
                    "-", "-", "-", "-", "-", st.get("fps", 0), res.get("tl", 0),
                    "" if advancing else "  STALE"))

            if args.once:
                for ok, msg in check(res, st):
                    print(("PASS " if ok else "FAIL ") + msg)
                return 0 if all(ok for ok, _ in check(res, st)) else 1

            time.sleep(1.0 / max(args.hz, 0.5))
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
