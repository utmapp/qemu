#!/usr/bin/env python3
"""Build vmx_test.c as a raw mac99 firmware image, run it, report results.

usage: run.py [--fpdiff | --fpdiff-strict | --vmxdiff] [path/to/qemu-system-ppc]

--fpdiff runs the scalar FP cases with the inline FP ops off and on and
compares results and FPSCR; --fpdiff-strict compares the inline results
with softfloat's (PPC_STRICT_FP=1), whose FPSCR also has the inexact bits.
--vmxdiff does the same for the AltiVec FP ops: helpers against inline.

Needs Homebrew llvm (clang with the PowerPC target) and lld.
"""
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ARGS = [a for a in sys.argv[1:] if not a.startswith('--')]
QEMU = (ARGS[0] if ARGS else
        os.path.join(HERE, '..', '..', 'build', 'qemu-system-ppc'))
RESULTS = 0x10000
OPS = """vperm vperm(d=a) vperm(d=c) vperm(a=b) vsldoi vsldoi(d=b)
vmrghb vmrghh vmrghw vmrglb vmrglh vmrglw
vpkuhum vpkuwum vpkuhus vpkuwus vpkshus vpkswus vpkshss vpkswss
vupkhsb vupkhsh vupklsb vupklsh
vmuleub vmuloub vmulesb vmulosb vmuleuh vmulouh vmulesh vmulosh
vmsumubm vmsummbm vmsumuhm vmsumshm
vaddfp vsubfp vmaxfp vminfp vmaddfp vnmsubfp vrefp vcfsx vcfux vctsxs vctuxs
""".split()
BENCH = ['vperm x4', 'vmrghb/vmrglh/vsldoi/vpkuhum',
         'vmuleub/vmsumubm/vpkshus/vupkhsb', 'vaddubm x4 (always inline)',
         'vmaddfp x4 (float)']


def tool(name):
    for d in ('/opt/homebrew/opt/llvm/bin', '/usr/local/opt/llvm/bin'):
        p = os.path.join(d, name)
        if os.path.exists(p):
            return p
    p = shutil.which(name)
    if not p:
        sys.exit(f'{name} not found (brew install llvm lld)')
    return p


def build(out):
    cc = [tool('clang'), '--target=powerpc-unknown-none-elf', '-mcpu=7450',
          '-maltivec', '-O2', '-ffreestanding', '-fno-builtin', '-nostdlib',
          '-fno-pic', '-c']
    objs = []
    for src in ('start.S', 'vmx_test.c'):
        o = os.path.join(out, src + '.o')
        subprocess.check_call(cc + [os.path.join(HERE, src), '-o', o])
        objs.append(o)
    elf = os.path.join(out, 'vmx_test.elf')
    subprocess.check_call([tool('ld.lld'), '-T', os.path.join(HERE, 'link.ld'),
                           '-o', elf] + objs)
    img = os.path.join(out, 'vmx_test.bin')
    subprocess.check_call([tool('llvm-objcopy'), '-O', 'binary', elf, img])
    return img


class Monitor:
    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX)
        for _ in range(100):
            try:
                self.s.connect(path)
                break
            except OSError:
                time.sleep(0.1)
        self.read_prompt()

    def read_prompt(self):
        buf = b''
        while not buf.endswith(b'(qemu) '):
            chunk = self.s.recv(65536)
            if not chunk:
                break
            buf += chunk
        return buf.decode(errors='replace')

    def cmd(self, c):
        self.s.sendall(c.encode() + b'\n')
        return self.read_prompt()

    def words(self, addr, n):
        out = self.cmd(f'xp /{n}wx {addr:#x}')
        return [int(x, 16) for x in re.findall(r'0x([0-9a-f]{8})(?!:)', out)][:n]


FPD_BASE = 0x01000000
FPD_REC = 6 * 8
FPD_OPS = ['fadd', 'fadds', 'fsub', 'fsubs', 'fmul', 'fmuls', 'fdiv', 'fdivs',
           'fmadd', 'fmadds', 'fmsub', 'fmsubs', 'fnmadd', 'fnmadds',
           'fnmsub', 'fnmsubs', 'frsp']


def fpdiff(img, out, strict=False):
    """Run the scalar FP cases as the reference and inline; compare them."""
    import struct
    ref = 'softfloat' if strict else 'helper'
    dumps = []
    for native in ('0', '1'):
        sock = os.path.join(out, f'mon{native}.sock')
        env = dict(os.environ, PPC_NATIVE_FP=native)
        if strict and native == '0':
            env['PPC_STRICT_FP'] = '1'
        q = subprocess.Popen([QEMU, '-M', 'mac99', '-cpu', '7450', '-m', '64',
                              '-bios', img, '-vga', 'none',
                              '-display', 'none',
                              '-serial', 'none', '-monitor',
                              f'unix:{sock},server=on,wait=off'],
                             stdout=subprocess.DEVNULL, env=env)
        try:
            mon = Monitor(sock)
            for _ in range(1200):
                if mon.words(RESULTS, 1) == [0x564d5854]:
                    break
                time.sleep(0.25)
            else:
                sys.exit('test did not finish')
            n = mon.words(RESULTS + 0x283 * 4, 1)[0]
            path = os.path.join(out, f'fpd{native}.bin')
            mon.cmd(f'pmemsave {FPD_BASE:#x} {n * FPD_REC} "{path}"')
            dumps.append(open(path, 'rb').read())
        finally:
            q.kill()
    n = len(dumps[0]) // FPD_REC
    bad = 0
    for i in range(n):
        r0 = struct.unpack_from('>6Q', dumps[0], i * FPD_REC)
        r1 = struct.unpack_from('>6Q', dumps[1], i * FPD_REC)
        if r0[:4] != r1[:4] or (not strict and r0 != r1):
            bad += 1
            if bad <= 10:
                st, op, form = (r0[5] >> 16) & 15, (r0[5] >> 8) & 0xff, r0[5] & 0xff
                follow = ('mffs', 'fcmpu', 'mtfsb1', 'mcrfs')[(r0[5] >> 20) & 15]
                print(f'MISMATCH {FPD_OPS[op]} form {form} fpscr_in {st} then {follow} '
                      f'(cr {r0[5] >> 32:08x}/{r1[5] >> 32:08x}): '
                      f'a={r0[0]:016x} c={r0[1]:016x} b={r0[2]:016x}')
                print(f'   {ref}: {r0[3]:016x} fpscr {r0[4] & 0xffffffff:08x}'
                      f'   native: {r1[3]:016x} fpscr {r1[4] & 0xffffffff:08x}')
    print(f'{n} FP cases compared (native vs {ref}), {bad} mismatches')
    return bad


VMD_BASE = 0x02000000
VMD_REC = 20 * 4
VMD_OPS = ['vaddfp', 'vsubfp', 'vmaxfp', 'vminfp', 'vcmpeqfp', 'vcmpgefp', 'vcmpgtfp', 'vcmpbfp', 'vcmpeqfp.', 'vcmpgefp.', 'vcmpgtfp.', 'vcmpbfp.', 'vrefp', 'vrsqrtefp', 'vrfin', 'vrfiz', 'vrfip', 'vrfim', 'vmaddfp', 'vnmsubfp', 'vcfsx,0', 'vcfsx,1', 'vcfsx,8', 'vcfsx,31', 'vcfux,0', 'vcfux,1', 'vcfux,8', 'vcfux,31', 'vctsxs,0', 'vctsxs,1', 'vctsxs,8', 'vctsxs,31', 'vctuxs,0', 'vctuxs,1', 'vctuxs,8', 'vctuxs,31']


def vmxdiff(img, out):
    """Run the AltiVec FP cases with the helpers and inline; compare them."""
    import struct
    dumps = []
    for native in ('0', '1'):
        sock = os.path.join(out, f'vmon{native}.sock')
        env = dict(os.environ, PPC_NATIVE_VMX=native, PPC_NATIVE_VMXMEM=native,
                   PPC_NATIVE_FPCVT=native)
        q = subprocess.Popen([QEMU, '-M', 'mac99', '-cpu', '7450', '-m', '64',
                              '-bios', img, '-vga', 'none',
                              '-display', 'none',
                              '-serial', 'none', '-monitor',
                              f'unix:{sock},server=on,wait=off'],
                             stdout=subprocess.DEVNULL, env=env)
        try:
            mon = Monitor(sock)
            for _ in range(1200):
                if mon.words(RESULTS, 1) == [0x564d5854]:
                    break
                time.sleep(0.25)
            else:
                sys.exit('test did not finish')
            n = mon.words(RESULTS + 0x284 * 4, 1)[0]
            path = os.path.join(out, f'vmd{native}.bin')
            mon.cmd(f'pmemsave {VMD_BASE:#x} {n * VMD_REC} "{path}"')
            dumps.append(open(path, 'rb').read())
            for name, i in (('lfs/fmadds/stfs x4', 0x205),
                            ('lvx/vsubfp/vaddfp/stvx', 0x212),
                            ('vmaddfp x4', 0x204)):
                t = mon.words(RESULTS + i * 4, 1)[0] / 25e3
                print(f'bench native={native} {name:24s} {t:8.1f} ms')
        finally:
            q.kill()
    n = len(dumps[0]) // VMD_REC
    bad = {}
    for i in range(n):
        a, b = (d[i * VMD_REC:(i + 1) * VMD_REC] for d in dumps)
        if a != b:
            w = struct.unpack('>20I', a)
            v = struct.unpack('>20I', b)
            name = VMD_OPS[w[18] & 0xff]
            bad[name] = bad.get(name, 0) + 1
            if bad[name] <= 2:
                h = lambda x: ' '.join(f'{y:08x}' for y in x)
                print(f'MISMATCH {name} nj {w[18] >> 8 & 1} form {w[18] >> 9}\n'
                      f'  a={h(w[:4])} b={h(w[4:8])} c={h(w[8:12])}\n'
                      f'  helper: {h(w[12:16])} vscr {w[16]:x} cr6 {w[17]:x}\n'
                      f'  native: {h(v[12:16])} vscr {v[16]:x} cr6 {v[17]:x}')
    print(f'{n} AltiVec FP cases compared, mismatches: {bad or 0}')
    return n == 0 or bool(bad)


def main():
    out = tempfile.mkdtemp(prefix='ppc-vmx-')
    img = build(out)
    if '--fpdiff' in sys.argv or '--fpdiff-strict' in sys.argv:
        sys.exit(1 if fpdiff(img, out, '--fpdiff-strict' in sys.argv) else 0)
    if '--vmxdiff' in sys.argv:
        sys.exit(1 if vmxdiff(img, out) else 0)
    sock = os.path.join(out, 'mon.sock')
    q = subprocess.Popen([QEMU, '-M', 'mac99', '-cpu', '7450', '-m', '64',
                          '-bios', img, '-vga', 'none',
                              '-display', 'none', '-serial', 'none',
                          '-monitor', f'unix:{sock},server=on,wait=off'],
                         stdout=subprocess.DEVNULL)
    try:
        mon = Monitor(sock)
        for _ in range(600):
            if mon.words(RESULTS, 1) == [0x564d5854]:
                break
            time.sleep(0.25)
        else:
            sys.exit('test did not finish')
        head = mon.words(RESULTS, 3 + len(OPS))
        checks, fails = head[1], head[2]
        for name, n in zip(OPS, head[3:]):
            if n:
                print(f'FAIL {name}: {n} mismatches')
        for k in range(min(fails, 8)):
            p = mon.words(RESULTS + 0x100 + k * 96, 24)
            it, gs, es = p[1] & 0xffff, (p[1] >> 16) & 0xff, p[1] >> 24
            vec = lambda i: ' '.join(f'{w:08x}' for w in p[i:i + 4])
            print(f'  {OPS[p[0]]} #{it}: a={vec(4)} b={vec(8)} c={vec(12)}')
            print(f'    got={vec(16)} sat={gs}  expected={vec(20)} sat={es}')
        tbfreq = 25_000_000  # mac99 timebase (TBFREQ)
        for name, t in zip(BENCH, mon.words(RESULTS + 0x800, len(BENCH))):
            print(f'bench {name:36s} {t / tbfreq * 1e3:8.1f} ms')
        print(f'{checks} checks, {fails} failures')
        ls = mon.words(RESULTS + 0x280 * 4, 2)
        print(f'{ls[0]} lfs/stfs checks, {ls[1]} failures')
        for k in range(min(ls[1], 4)):
            p = mon.words(RESULTS + 0x2a0 * 4 + k * 32, 7)
            print('  ' + ' '.join(f'{w:08x}' for w in p))
        sys.exit(1 if fails or ls[1] or not ls[0] else 0)
    finally:
        q.kill()


if __name__ == '__main__':
    main()
