#!/usr/bin/env python3
"""
Raspberry Pi Camera Module 3 (IMX708) on the Pi 5, read straight from V4L2.

Ubuntu's libcamera (0.2) cannot drive the Pi 5 camera pipeline, so this
configures the media graph itself and streams RAW frames from
/dev/video0 (rp1-cfe-csi2_ch0): 2304x1296 binned mode, 10-bit packed RGGB.
Each frame becomes a 1152x648 8-bit grey image (2x2 Bayer bin, black level
removed, gamma 1/2.2). A slow software auto-exposure keeps the floor mid-grey.

    cam = PiCam(); cam.start()
    t, grey = cam.latest()      # (monotonic time, np.uint8 [648, 1152]) or (None, None)
    cam.stop()

Lens: f = 1693 px at 2304 wide -> 846.5 px at 1152 wide, centre (576, 324).
"""

import ctypes
import math
import fcntl
import mmap
import os
import select
import struct
import threading
import time

import numpy as np

W, H, CODE = 2304, 1296, 0x300f        # MEDIA_BUS_FMT_SRGGB10_1X10
OUT_W, OUT_H = W // 2, H // 2
F_PX = 846.5                            # focal length at OUT_W
EXP_CID, GAIN_CID = 0x00980911, 0x009e0903
BLACK = 16                              # 64 / 4 on the 8-bit MSBs
AE_TARGET = 95.0                        # mean of the gamma image, floor part


def _ioc(d, t, nr, sz):
    return (d << 30) | (sz << 16) | (ord(t) << 8) | nr


_SUBFMT = '<II' + 'IIIIIHHHH10H' + 'I7I'


def _sfmt(fd, pad, w, h, code):
    b = bytearray(struct.pack(_SUBFMT, 1, pad, w, h, code, 1, *([0] * 23)))
    fcntl.ioctl(fd, _ioc(3, 'V', 5, struct.calcsize(_SUBFMT)), b)
    v = struct.unpack(_SUBFMT, b)
    return v[2], v[3], v[4]


def _gfmt(fd, pad):
    b = bytearray(struct.pack(_SUBFMT, 1, pad, *([0] * 27)))
    fcntl.ioctl(fd, _ioc(3, 'V', 4, struct.calcsize(_SUBFMT)), b)
    v = struct.unpack(_SUBFMT, b)
    return v[2], v[3], v[4]


def _find_subdev(name):
    for d in sorted(os.listdir('/sys/class/video4linux')):
        p = f'/sys/class/video4linux/{d}/name'
        if d.startswith('v4l-subdev') and open(p).read().strip().startswith(name):
            return f'/dev/{d}'
    raise RuntimeError(f'no subdev named {name}')


class PiCam:

    def __init__(self, video='/dev/video0', media='/dev/media0'):
        self.video, self.media = video, media
        self.lock = threading.Lock()
        self.frame = None
        self.t = None
        self.n = 0
        self.running = False
        self.thread = None
        self.error = None
        self.exp = self.gain = None
        lut = 255.0 * (np.arange(256) / 239.0).clip(0, 1) ** (1 / 2.2)
        self.lut = lut.astype(np.uint8)

    # ---------------- setup ----------------
    def _links(self):
        m = os.open(self.media, os.O_RDWR)
        try:
            b = bytearray(72)
            fcntl.ioctl(m, _ioc(3, '|', 4, 72), b)
            v = struct.unpack('<QIIQIIQIIQIIQ', b)
            E = ctypes.create_string_buffer(96 * v[1])
            b = bytearray(struct.pack('<QIIQIIQIIQIIQ', 0, v[1], 0, ctypes.addressof(E),
                                      0, 0, 0, 0, 0, 0, 0, 0, 0))
            fcntl.ioctl(m, _ioc(3, '|', 4, 72), b)
            ent = {}
            for i in range(v[1]):
                eid, name = struct.unpack_from('<I64s', E.raw, i * 96)
                ent[name.split(b'\0')[0].decode()] = eid
            ld = '<IHxxI2I' + 'IHxxI2I' + 'I2I'

            def link(se, sp, de, dp, fl):
                fcntl.ioctl(m, _ioc(3, '|', 3, struct.calcsize(ld)),
                            bytearray(struct.pack(ld, se, sp, 0, 0, 0, de, dp, 0, 0, 0, fl, 0, 0)))
            link(ent['csi2'], 4, ent['pisp-fe'], 0, 0)
            link(ent['csi2'], 4, ent['rp1-cfe-csi2_ch0'], 0, 1)
        finally:
            os.close(m)

    def _ctrl(self, cid, val):
        fcntl.ioctl(self.sen, _ioc(3, 'V', 28, 8), bytearray(struct.pack('<Ii', cid, int(val))))

    def _range(self, cid):
        q = bytearray(68)
        struct.pack_into('<I', q, 0, cid)
        fcntl.ioctl(self.sen, _ioc(3, 'V', 36, 68), q)
        return struct.unpack_from('<iii', q, 40)

    def start(self, timeout=5.0):
        self._links()
        self.sen = os.open(_find_subdev('imx708'), os.O_RDWR)
        csi = os.open(_find_subdev('csi2'), os.O_RDWR)
        w, h, _ = _sfmt(self.sen, 0, W, H, CODE)
        _sfmt(csi, 0, w, h, CODE)
        _sfmt(csi, 4, w, h, CODE)
        mw, mh, mc = _gfmt(self.sen, 1)
        _sfmt(csi, 1, mw, mh, mc)
        _sfmt(csi, 5, mw, mh, mc)
        os.close(csi)
        self.fd = os.open(self.video, os.O_RDWR)
        self.bpl = (w * 10 // 8 + 15) // 16 * 16
        f = bytearray(208)
        struct.pack_into('<I', f, 0, 1)
        struct.pack_into('<IIIII', f, 8, w, h, struct.unpack('<I', b'pRAA')[0], 1, self.bpl)
        fcntl.ioctl(self.fd, _ioc(3, 'V', 5, 208), f)
        self.w, self.h = w, h
        self.bpl = struct.unpack_from('<I', f, 24)[0]
        self.erng, self.grng = self._range(EXP_CID), self._range(GAIN_CID)
        self.exp = min(self.erng[1], 1300)
        self.gain = self.grng[0] * 2
        self._ctrl(EXP_CID, self.exp)
        self._ctrl(GAIN_CID, self.gain)
        r = bytearray(20)
        struct.pack_into('<III', r, 0, 4, 1, 1)
        fcntl.ioctl(self.fd, _ioc(3, 'V', 8, 20), r)
        self.maps = []
        for i in range(struct.unpack_from('<I', r, 0)[0]):
            q = bytearray(88)
            struct.pack_into('<II', q, 0, i, 1)
            struct.pack_into('<I', q, 60, 1)
            fcntl.ioctl(self.fd, _ioc(3, 'V', 9, 88), q)
            off, ln = struct.unpack_from('<I', q, 64)[0], struct.unpack_from('<I', q, 72)[0]
            self.maps.append(mmap.mmap(self.fd, ln, offset=off))
            fcntl.ioctl(self.fd, _ioc(3, 'V', 15, 88), q)
        fcntl.ioctl(self.fd, _ioc(1, 'V', 18, 4), struct.pack('<I', 1))
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        t0 = time.monotonic()
        while self.n < 8 and time.monotonic() - t0 < timeout:     # let AE settle a little
            if self.error:
                raise RuntimeError(self.error)
            time.sleep(0.05)
        if self.n == 0:
            raise RuntimeError('camera: no frames')

    # ---------------- streaming ----------------
    def _convert(self, buf):
        h, w = self.h, self.w
        raw = np.frombuffer(buf, np.uint8, self.bpl * h).reshape(h, self.bpl)[:, :w * 5 // 4]
        px = raw.reshape(h, -1, 5)[:, :, :4].reshape(h, w).astype(np.uint16)
        s = px[0::2, 0::2] + px[0::2, 1::2] + px[1::2, 0::2] + px[1::2, 1::2]
        g = np.clip((s >> 2).astype(np.int16) - BLACK, 0, 255).astype(np.uint8)
        return self.lut[g]

    def _ae(self, grey):
        m = float(grey[OUT_H // 2:].mean())          # floor part of the image
        if m < 1:
            m = 1
        s = float(np.clip((AE_TARGET / m) ** 2.2, 0.7, 1.4))   # linear-light ratio, damped
        if abs(s - 1) < 0.08:
            return
        ne = self.exp * s
        g = self.gain
        if ne > self.erng[1]:
            g = min(self.grng[1], g * ne / self.erng[1])
            ne = self.erng[1]
        elif s < 1 and g > self.grng[0]:
            g = max(self.grng[0], g * s)
            ne = self.exp
        self.exp, self.gain = int(max(self.erng[0], ne)), int(g)
        self._ctrl(EXP_CID, self.exp)
        self._ctrl(GAIN_CID, self.gain)

    def _loop(self):
        try:
            while self.running:
                if not select.select([self.fd], [], [], 2.0)[0]:
                    self.error = 'camera: frame timeout'
                    return
                q = bytearray(88)
                struct.pack_into('<I', q, 4, 1)
                struct.pack_into('<I', q, 60, 1)
                fcntl.ioctl(self.fd, _ioc(3, 'V', 17, 88), q)
                i = struct.unpack_from('<I', q, 0)[0]
                t = time.monotonic()
                grey = self._convert(self.maps[i])
                fcntl.ioctl(self.fd, _ioc(3, 'V', 15, 88), q)
                with self.lock:
                    self.frame, self.t = grey, t
                    self.n += 1
                if self.n % 6 == 0:
                    self._ae(grey)
        except Exception as e:      # reported through latest()/error
            self.error = f'camera: {e}'

    def latest(self):
        with self.lock:
            return self.t, self.frame

    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=3)
        try:
            fcntl.ioctl(self.fd, _ioc(1, 'V', 19, 4), struct.pack('<I', 1))
        except Exception:
            pass
        for m in getattr(self, 'maps', []):
            try:
                m.close()
            except Exception:
                pass
        for fd in ('fd', 'sen'):
            try:
                os.close(getattr(self, fd))
            except Exception:
                pass


if __name__ == '__main__':
    import sys
    import cv2
    cam = PiCam()
    cam.start()
    t0, n0 = time.monotonic(), cam.n
    time.sleep(3)
    fps = (cam.n - n0) / (time.monotonic() - t0)
    t, g = cam.latest()
    print(f'{fps:.1f} fps, exp {cam.exp} gain {cam.gain}, mean {g.mean():.0f}, error {cam.error}')
    if len(sys.argv) > 1:
        cv2.imwrite(sys.argv[1], g)
    cam.stop()


# ================= rolled / turned mount: rotate to a virtual upright camera =================
class Rectifier:
    """Rotation-only warp from the real camera to a virtual one that looks the
    same way along the floor (same yaw) but is upright (no roll) and pitched
    virtual_pitch_deg. Needs only the mount rotation (cam_mount.json), not the
    height. A pure AGV yaw then shifts the virtual image ~sideways, which is
    what the image-reference strip follower assumes."""

    def __init__(self, path):
        import json
        import cv2
        self.cv2 = cv2
        c = json.load(open(path))
        R = np.array(c['R_agv_from_cam'])          # AGV <- camera
        f, cx, cy = c.get('f_px', F_PX), c.get('cx', OUT_W / 2), c.get('cy', OUT_H / 2)
        K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])
        z = R[:, 2]
        yaw = math.atan2(z[1], z[0])
        p = math.radians(c.get('virtual_pitch_deg', -15.0))
        fwd = np.array([math.cos(yaw) * math.cos(p), math.sin(yaw) * math.cos(p), math.sin(p)])
        right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
        down = np.cross(fwd, right)
        Rv = np.array([right, down, fwd]).T          # AGV <- virtual camera
        self.H = K @ (R.T @ Rv) @ np.linalg.inv(K)   # virtual pixel -> real pixel
        self.yaw_deg = math.degrees(yaw)
        ones = np.full((OUT_H, OUT_W), 255, np.uint8)
        m = cv2.warpPerspective(ones, self.H, (OUT_W, OUT_H),
                                flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST)
        self.valid = cv2.erode(m, np.ones((15, 15), np.uint8))

    def __call__(self, grey):
        return self.cv2.warpPerspective(grey, self.H, (OUT_W, OUT_H),
                                        flags=self.cv2.WARP_INVERSE_MAP | self.cv2.INTER_LINEAR)
