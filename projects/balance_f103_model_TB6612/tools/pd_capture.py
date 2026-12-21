"""Read-only ST-LINK acquisition for the pinned TB6612 balance Debug image. Python 3.9+."""
import argparse
import csv
import hashlib
import json
import math
import os
import struct
import subprocess
from datetime import datetime
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1] / "measurements" / "PD30"
NO_CUTOFF_SHA = "e9ad7f8eee566b46284f25a64f0128511d4d8412c585d98db40ed3862ad1aa62"
GUARD_SHA = "91e9967bd02e41ecb2d2d0cc4fd8ed5a5c3d333033550c78dd3c4c6f5e3a958f"
DIRECTION_SHA = "d0c7e8b719ef8e02eb26de1c9f3994fd140233f50bb54ff72c6678e43396c28a"
STARTUP_SHA = "2d5c537de3325be56569fdfb87a0386dccb1ec5f1ef016f04b4dcb24c3c3e699"
INDEPENDENT_SHA = "18f21d72b3eb0f3586d2c908b0c13e13eb8fe3f3129c6cfd0b72997944739e72"
SYNC_SHA = "f1124c4051c6f61ac79a00e60de66f585a5ddf76269b2697795d751ef960c54c"
SHA = "32b2ad1090d4feabcdeb63a7c5cdc99f5b8167d13264d05a6dfb513ab72fe81b"
REMOTE_SHA = "d624d0fd606ebadc4fb38fc6ca7ca4ded71327b4e0be7555003e47c6bbcae4c2"
TRIM_SHA = "c75e26ae896a07e3d8aedf01828a5c9dcbf954340aba8afd8e56862b73f5171e"
SN = "35FF6906504E343415141243"
FIELDS = "tick_ms seq deg dps rpm target_deg request base_pwm state trial left_rpm right_rpm left_pwm right_pwm".split()
# Byte offsets from 0x20000000, extracted from this exact Debug ELF with nm -n.
LEGACY_POS = {"tick":508, "enabled":3280, "test":7708, "state":3396, "pwm":7710,
       "left":3208, "right":3212, "cal":2424, "valid":3220, "angle":3204,
       "trim":7716, "target":7712, "errors":3256, "pid":3284, "speed":3340, "head":7704,
       "trace":3480, "wheel":6552, "samples":3252}


POS = {'tick': 516,
 'enabled': 3332,
 'test': 7760,
 'state': 3448,
 'pwm': 7762,
 'left': 3260,
 'right': 3264,
 'cal': 2432,
 'valid': 3272,
 'angle': 3256,
 'trim': 7768,
 'target': 7764,
 'errors': 3308,
 'pid': 3336,
 'speed': 3392,
 'head': 7756,
 'trace': 3532,
 'wheel': 6604,
 'samples': 3304}
REMOTE_POS = {'tick': 516,
 'enabled': 3316,
 'test': 7744,
 'state': 3432,
 'pwm': 7746,
 'left': 3244,
 'right': 3248,
 'cal': 2432,
 'valid': 3256,
 'angle': 3240,
 'trim': 7752,
 'target': 7748,
 'errors': 3292,
 'pid': 3320,
 'speed': 3376,
 'head': 7740,
 'trace': 3516,
 'wheel': 6588,
 'samples': 3288}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_board(folder, phase, *, previous=False, guard=False, no_cutoff=False):
    # No reset, erase, serial command, or target write.
    base = Path(os.environ["LOCALAPPDATA"]) / "stm32cube/bundles/programmer"
    cli = base / "2.24.0+st.1/bin/STM32_Programmer_CLI.exe"
    image = folder / (phase + "-flash.bin")
    ram = folder / (phase + "-ram.bin")
    require(not image.exists() and not ram.exists(), "Use a fresh capture directory")
    size, expected = (64236, NO_CUTOFF_SHA) if no_cutoff else (64284, GUARD_SHA) if guard else (63588, TRIM_SHA) if previous else (58920, SHA)
    cmd = [str(cli), "-c", "port=SWD", "sn="+SN, "mode=HOTPLUG", "freq=100",
           "-u", "0x08000000", str(size), image.name, "-u", "0x20000000", "8192", ram.name]
    with (folder / (phase + ".log")).open("xb") as log:
        subprocess.run(cmd, cwd=folder, stdout=log, stderr=subprocess.STDOUT,
                       timeout=35, check=True)
    require(digest(image.read_bytes()) == expected, "Firmware mismatch. Stop; do not flash.")
    return ram.read_bytes()


def status(buf, offsets=POS):
    require(len(buf) == 8192, "Incomplete RAM")
    def get(k, fmt):
        v = struct.unpack_from("<"+fmt, buf, offsets[k])
        return v[0] if len(v) == 1 else list(v)
    s = {k:get(k, "B") for k in ("enabled","test","state","cal","valid")}
    s.update({k:get(k, "I") for k in ("tick","errors","head","samples")})
    s.update({k:get(k, "f") for k in ("angle","target","left","right","trim")})
    s["relative_deg"] = s["angle"] - s["trim"]
    s.update(pid=get("pid","3f"), speed=get("speed","3f"), pwm=get("pwm","h"))
    return s


def validate(s):
    require(not any(s[k] for k in ("enabled","test","state","pwm","left","right")),
            "Not idle, wheels moving or protection active")
    require(s["cal"] == s["valid"] == 1 and s["samples"] and math.isfinite(s["angle"]),
            "IMU not ready")
    allowed = [(36,0,1.5),(40,0,1.5),(55,0,1.5),(60,0,2.5),(60,0,3),(60,0,2.7),(54,2,2.8),(56,2,2.8)]
    require(any(all(math.isclose(x,y,abs_tol=1e-6) for x,y in zip(s["pid"],g)) for g in allowed)
            and -12 <= s["trim"] <= 12 and s["target"] == s["trim"],
            "Check upright PID and balance trim")


def export(buf, before, direction, folder):
    s = status(buf)
    validate(before)
    validate(s)
    require(s["pid"] == before["pid"] and s["trim"] == before["trim"], "PID or trim changed")
    require(s["errors"] == before["errors"] and s["samples"] > before["samples"],
            "IMU error, reset or no new samples")
    n = s["head"]
    require(2 <= n <= 96, "Missing or incomplete trial")
    rows = [struct.unpack_from("<II5fhBB",buf,POS["trace"]+32*i) +
            struct.unpack_from("<ffhh",buf,POS["wheel"]+12*i) for i in range(n)]
    ticks = [r[0] for r in rows]
    require(before["tick"] < ticks[0] < ticks[-1] <= s["tick"], "Old trace or reset")
    require(all(r[1]==i and r[8:10]==(1,1) and r[5] == before["trim"] and
                max(abs(r[7]),abs(r[12]),abs(r[13]))<=100 and all(map(math.isfinite,r))
                for i,r in enumerate(rows)), "Unexpected trace format, target or limits")
    with (folder/"trace.csv").open("x", encoding="utf-8", newline="") as f:
        writer=csv.writer(f)
        writer.writerow(FIELDS + ["relative_deg"])
        writer.writerows((*r,r[2]-s["trim"]) for r in rows)
    dt=[b-a for a,b in zip(ticks,ticks[1:])]
    require(min(dt)>0, "Non-increasing ticks")
    result=dict(direction=direction, pid=s["pid"], trim=s["trim"], frames=n, first_tick=ticks[0],
                span_ms=ticks[-1]-ticks[0], max_dt_ms=max(dt),
                mean_deg=round(mean(r[2] for r in rows),3),
                base_pwm_range=[min(r[7] for r in rows),max(r[7] for r in rows)],
                ram_sha256=digest(buf), firmware_sha256=SHA)
    # Use sample-hold weights over the final 100 ms including the final frame.
    end=ticks[-1]+5
    require(end-ticks[0]>=100, "Short trial")
    for j,key in enumerate(("left","right")):
        v=[r[10+j] for r in rows]
        sign=1 if direction=="forward" else -1
        tail=[max(0,b-max(a,end-100)) for a,b in zip(ticks,ticks[1:]+[end])]
        result[key]=dict(tail_rpm=round(sum(x*w for x,w in zip(v,tail))/100,2),
            first_3rpm_ms=next((t-ticks[0] for x,t in zip(v,ticks) if sign*x>=3),None),
            boost_ms=sum(d for d,r in zip(dt+[5],rows) if r[12+j]!=r[7]),
            tail_same_direction=all(sign*x>0 for x,w in zip(v,tail) if w))
    save(folder/"metrics.json",result)
    return result


def save(path,data):
    with path.open("x", encoding="utf-8") as f:
        json.dump(data,f,indent=2,allow_nan=False)


def continuous(buf, image, folder):
    """Export stopped B-mode records in chronological order after ring wrap."""
    sha = digest(image)
    require(sha in (SHA, REMOTE_SHA, SYNC_SHA, INDEPENDENT_SHA, DIRECTION_SHA, STARTUP_SHA, TRIM_SHA, GUARD_SHA, NO_CUTOFF_SHA), "Unknown firmware")
    offsets = POS if sha == SHA else REMOTE_POS if sha == REMOTE_SHA else LEGACY_POS
    s = status(buf, offsets)
    require(not any(s[k] for k in ("enabled","test","pwm")) and s["state"] in (0,2),
            "Stop before recording")
    s.update(sha256=sha, ram_sha256=digest(buf))
    if sha in (NO_CUTOFF_SHA, GUARD_SHA):
        ptr, tick, angle, left, right = struct.unpack_from("<IIfff",buf,7724)
        if ptr:
            offset = ptr - 0x08000000
            require(0 <= offset < len(image), "Invalid fault pointer")
            reason = image[offset:offset+16].split(b"\0")[0].decode("ascii")
            s["fault"] = dict(reason=reason,tick=tick,angle=angle,left=left,right=right)
    n = s["head"]
    rows = []
    for seq in range(max(0,n-96),n):
        i = seq % 96
        r = (struct.unpack_from("<II5fhBB",buf,offsets["trace"]+32*i) +
             struct.unpack_from("<ffhh",buf,offsets["wheel"]+12*i))
        require(r[1]==seq and r[8:10]==(1,0) and all(map(math.isfinite,r)),
                "Not a valid B trace")
        require(not rows or r[0] > rows[-1][0], "Invalid timestamps")
        rows.append(r)
    require(rows or s.get("fault"), "No continuous run or fault recorded")
    save(folder/"status.json",s)
    with (folder/"trace.csv").open("x", encoding="utf-8",newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS + ["relative_deg","target_relative_deg"])
        for r in rows:
            writer.writerow((*r,r[2]-s["trim"],r[5]-s["trim"]))
    return s


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase",choices=["before","after","last"])
    parser.add_argument("item",nargs="?",help="direction for before, run ID for after, guard for 90 rpm firmware, previous for trim firmware")
    args=parser.parse_args()
    if args.phase=="last":
        require(args.item in (None,"previous","guard","nocut"),"Expected last, last guard, last nocut or last previous")
        run=ROOT/"continuous"/(datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_B")
        run.mkdir(parents=True,exist_ok=False)
        print("RUN",run.name,flush=True)
        buf=read_board(run,"last",previous=args.item=="previous",guard=args.item=="guard",no_cutoff=args.item=="nocut")
        print(continuous(buf,(run/"last-flash.bin").read_bytes(),run))
        return
    require(args.item,"Missing direction or run ID")
    if args.phase=="before":
        require(args.item in ("forward","reverse"),"Choose forward or reverse")
        run=ROOT/"runs"/(datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_"+args.item)
        run.mkdir(parents=True,exist_ok=False)
        print("RUN",run.name,flush=True)
        s=status(read_board(run,"before"))
        save(run/"before.json",s)
        print(s)
        validate(s)
        lo,hi=(1.7,2.1) if args.item=="forward" else (-2.2,-1.8)
        require(abs(s["angle"])<=12 and lo<=s["relative_deg"]<=hi,"Adjust angle with motor power off. Repeat before.")
        save(run/"ready.json",dict(direction=args.item,sha=SHA,pid=s["pid"],trim=s["trim"]))
    else:
        run=(ROOT/"runs"/args.item).resolve()
        require(run.parent==(ROOT/"runs").resolve(),"Invalid run ID")
        meta=json.loads((run/"ready.json").read_text())
        require(meta["sha"]==SHA,"Version mismatch")
        before=status((run/"before-ram.bin").read_bytes())
        buf=read_board(run,"after")
        save(run/"after.json",status(buf))
        print(export(buf,before,meta["direction"],run))


if __name__=="__main__":
    try:
        main()
    except (OSError,ValueError,subprocess.SubprocessError) as e:
        raise SystemExit("STOP: "+str(e))
