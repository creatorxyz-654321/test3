#!/usr/bin/env python3
"""
ifp_to_mmdb.py  --  Stage 4 offline tool: GTA SA IFP (ANP3) -> MotionMatching.mmdb

Usage:
    python ifp_to_mmdb.py out.mmdb clipsA.ifp [clipsB.ifp ...] [--rate 30] [--yaw-sign 1]
                          [--loop name1,name2,...] [--list]

What it does
  * reads every animation of every ANP3 .ifp
  * finds the root-motion node (the lowest bone id that carries translation keys)
  * resamples it at --rate Hz and computes, per frame, the features described in
    mm_database.h (local velocity, future root displacement at +0.2/0.4/0.6 s, heading change)
  * writes the binary database the runtime loads

ANP3 layout used (from the public GTA SA modding documentation; verified only against
this repo's own synthetic test files, NOT against a real IFP -- if a real file fails
to parse, send the first 128 bytes of it):
  file : "ANP3", u32 fileSize, char name[24], u32 numAnims
  anim : char name[24], u32 numNodes, u32 dataSize, u32 unk
  node : char name[24], u32 frameType (3 = rot, 4 = rot+trans), u32 numFrames, u32 boneId
  frame: i16 qx,qy,qz,qw (/4096), u16 time (/60 s) [, i16 tx,ty,tz (/1024)]   (type 4 only)
"""
import struct, sys, math, os, argparse

FEAT_DIM = 9

def cstr(b):
    return b.split(b'\0', 1)[0].decode('latin-1')

def parse_anp3(data):
    if data[:4] != b'ANP3':
        raise ValueError('not an ANP3 file (magic %r)' % data[:4])
    _size, = struct.unpack_from('<I', data, 4)
    _name = cstr(data[8:32])
    nanims, = struct.unpack_from('<I', data, 32)
    pos = 36
    anims = []
    for _ in range(nanims):
        name = cstr(data[pos:pos+24]); pos += 24
        nnodes, dsize, unk = struct.unpack_from('<III', data, pos); pos += 12
        nodes = []
        for _n in range(nnodes):
            nname = cstr(data[pos:pos+24]); pos += 24
            ftype, nframes, bone = struct.unpack_from('<III', data, pos); pos += 12
            frames = []
            for _f in range(nframes):
                if ftype == 3:
                    qx, qy, qz, qw, t = struct.unpack_from('<hhhhH', data, pos); pos += 10
                    frames.append((t / 60.0, (qx/4096.0, qy/4096.0, qz/4096.0, qw/4096.0), None))
                elif ftype == 4:
                    qx, qy, qz, qw, t, tx, ty, tz = struct.unpack_from('<hhhhHhhh', data, pos); pos += 16
                    frames.append((t / 60.0, (qx/4096.0, qy/4096.0, qz/4096.0, qw/4096.0),
                                   (tx/1024.0, ty/1024.0, tz/1024.0)))
                else:
                    raise ValueError('unsupported frame type %d in %s/%s' % (ftype, name, nname))
            nodes.append(dict(name=nname, type=ftype, bone=bone, frames=frames))
        anims.append(dict(name=name, nodes=nodes))
    return anims

def lerp(a, b, t): return a + (b - a) * t

def sample_trans(frames, t):
    if t <= frames[0][0]: return frames[0][2]
    if t >= frames[-1][0]: return frames[-1][2]
    for i in range(len(frames) - 1):
        t0, t1 = frames[i][0], frames[i+1][0]
        if t0 <= t <= t1:
            u = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            a, b = frames[i][2], frames[i+1][2]
            return tuple(lerp(a[k], b[k], u) for k in range(3))
    return frames[-1][2]

YAW_OFFSET = 0.0   # radians; real ped.ifp root bones carry a constant ~90 deg orientation (not a heading)

def quat_yaw(q, sign):
    x, y, z, w = q
    return sign * (math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)) - YAW_OFFSET)

def sample_yaw(frames, t, sign):
    if t <= frames[0][0]: return quat_yaw(frames[0][1], sign)
    if t >= frames[-1][0]: return quat_yaw(frames[-1][1], sign)
    for i in range(len(frames) - 1):
        t0, t1 = frames[i][0], frames[i+1][0]
        if t0 <= t <= t1:
            u = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            a, b = quat_yaw(frames[i][1], sign), quat_yaw(frames[i+1][1], sign)
            d = (b - a + math.pi) % (2*math.pi) - math.pi
            return a + d * u
    return quat_yaw(frames[-1][1], sign)

def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi

def clip_features(anim, rate, yaw_sign, looping):
    # root node = lowest bone id among nodes that have translation keys
    cand = [n for n in anim['nodes'] if n['type'] == 4 and len(n['frames']) >= 2]
    if not cand:
        return None
    root = min(cand, key=lambda n: n['bone'])
    fr = root['frames']
    dur = fr[-1][0]
    if dur < 0.2:
        return None
    n = max(2, int(round(dur * rate)))
    dt = 1.0 / rate
    pos = [sample_trans(fr, i * dt) for i in range(n)]
    yaw = [sample_yaw(fr, i * dt, yaw_sign) for i in range(n)]
    base = pos[0]

    def pos_at(i):
        if i < n: return pos[i]
        if not looping: return pos[n-1]
        k = i // n; j = i % n
        return tuple(pos[j][c] + (pos[n-1][c] - pos[0][c]) * k for c in range(3))

    def yaw_at(i):
        if i < n: return yaw[i]
        if not looping: return yaw[n-1]
        k = i // n; j = i % n
        return yaw[j] + wrap(yaw[n-1] - yaw[0]) * k

    feats = []
    for i in range(n):
        p0 = pos_at(i); y0 = yaw_at(i)
        c, s = math.cos(-y0), math.sin(-y0)   # world -> local (x right, y forward)
        def loc(p):
            dx, dy = p[0] - p0[0], p[1] - p0[1]
            return (dx * c - dy * s, dx * s + dy * c)
        v_next = loc(pos_at(i + 1))
        vel = (v_next[0] * rate, v_next[1] * rate)
        f = [vel[0], vel[1]]
        for tmark in (0.2, 0.4, 0.6):
            f += list(loc(pos_at(i + int(round(tmark * rate)))))
        f.append(wrap(yaw_at(i + int(round(0.4 * rate))) - y0))
        feats.append(f)
    return dict(name=anim['name'], feats=feats, duration=n / rate)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('ifps', nargs='*')
    ap.add_argument('--rate', type=float, default=30.0)
    ap.add_argument('--yaw-sign', type=float, default=1.0)
    ap.add_argument('--loop', default='', help='comma list of clip names that loop (default: all)')
    ap.add_argument('--yaw-offset-deg', type=float, default=90.0, help='constant root yaw baked into the clips (90 for ped.ifp)')
    ap.add_argument('--only', default='', help='comma list of clip names to keep (case-insensitive)')
    ap.add_argument('--list', action='store_true', help='only list clips and exit')
    a = ap.parse_args()
    global YAW_OFFSET
    YAW_OFFSET = math.radians(a.yaw_offset_deg)
    only = set(x.lower() for x in a.only.split(',') if x)
    loops = set(x for x in a.loop.split(',') if x)
    clips = []
    for path in a.ifps:
        for an in parse_anp3(open(path, 'rb').read()):
            if only and an['name'].lower() not in only: continue
            if a.list:
                rootn = [n for n in an['nodes'] if n['type'] == 4]
                print('%-24s nodes=%d rootTrans=%s' % (an['name'], len(an['nodes']), bool(rootn)))
                continue
            looping = (not loops) or (an['name'] in loops)
            c = clip_features(an, a.rate, a.yaw_sign, looping)
            if c is None:
                print('skipped (no usable root translation): %s' % an['name']); continue
            c['looping'] = 1 if looping else 0
            clips.append(c)
    if a.list: return
    if not clips: sys.exit('no usable clips')
    allf = [f for c in clips for f in c['feats']]
    nf = len(allf)
    mean = [sum(f[k] for f in allf) / nf for k in range(FEAT_DIM)]
    std = [math.sqrt(sum((f[k]-mean[k])**2 for f in allf) / nf) for k in range(FEAT_DIM)]
    weight = [1.0, 1.0, 0.7, 0.7, 0.7, 0.7, 0.5, 0.5, 0.6]
    with open(a.out, 'wb') as o:
        o.write(b'MMDB' + struct.pack('<IIIIf', 1, len(clips), nf, FEAT_DIM, a.rate) + struct.pack('<II', 0, 0))
        o.write(struct.pack('<%df' % FEAT_DIM, *mean))
        o.write(struct.pack('<%df' % FEAT_DIM, *std))
        o.write(struct.pack('<%df' % FEAT_DIM, *weight))
        first = 0
        for c in clips:
            nm = c['name'].encode('latin-1')[:31].ljust(32, b'\0')
            o.write(nm + struct.pack('<IIfI', first, len(c['feats']), c['duration'], c['looping']))
            first += len(c['feats'])
        for c in clips:
            for f in c['feats']:
                o.write(struct.pack('<%df' % FEAT_DIM, *f))
    print('wrote %s: %d clips, %d frames' % (a.out, len(clips), nf))
    for c in clips:
        # v11: total yaw of the clip (sum of the +0.4 s heading features chained along it) = what the runtime turn query uses
        step = max(1, int(round(0.4 * a.rate))); n = len(c['feats']); i = 0; tot = 0.0
        while True:
            tot += c['feats'][i][8]
            if i + step >= n - 1: break
            i += step
        print('  %-24s %4d frames %.2fs loop=%d totalYaw=%+.0f deg%s' % (c['name'], n, c['duration'], c['looping'], math.degrees(tot),
              '  <- turn-in-place candidate' if (not c['looping'] and abs(math.degrees(tot)) >= 25) else ''))

if __name__ == '__main__':
    main()
