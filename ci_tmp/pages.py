"""The Pi 5's kernel uses memory pages of 16 KB: every program file must be aligned to at least that."""
import os, struct, sys
bad, n, je = [], 0, []
for d, _, fs in os.walk(sys.argv[1]):
    for f in fs:
        p = os.path.join(d, f)
        if os.path.islink(p) or os.path.getsize(p) < 64: continue
        with open(p, 'rb') as h:
            b = h.read(64)
            if b[:4] != b'\x7fELF' or b[4] != 2 or struct.unpack_from('<H', b, 18)[0] != 183 or struct.unpack_from('<H', b, 16)[0] == 1: continue
            n += 1; off = struct.unpack_from('<Q', b, 32)[0]; sz, k = struct.unpack_from('<HH', b, 54); h.seek(off); t = h.read(sz * k)
            al = [struct.unpack_from('<Q', t, i * sz + 48)[0] for i in range(k) if struct.unpack_from('<I', t, i * sz)[0] == 1]
            if al and min(al) < 16384: bad.append((min(al), p))
            h.seek(0)
            if b'Unsupported system page size' in h.read(): je.append(p)
print(n, 'program files,', len(bad), 'with too small alignment'); print(*bad[:40], sep='\n'); print('with jemalloc:', *je, sep='\n')
