"""Writes one JPEG 30 times a second into a v4l2loopback device: feed.py <device> <picture 640x480>"""
import fcntl, struct, sys, time, os
j = open(sys.argv[2], 'rb').read(); fd = os.open(sys.argv[1], os.O_RDWR); size = 640 * 480 * 2
fmt = bytearray(208); struct.pack_into('I', fmt, 0, 2); struct.pack_into('IIIIIIIII', fmt, 8, 640, 480, 0x47504A4D, 1, 0, size, 7, 0, 0)
fcntl.ioctl(fd, 0xC0D05605, fmt); print('format', struct.unpack_from('IIIIII', fmt, 8), len(j), flush=True)
t = time.time()
while True: os.write(fd, j); t += 1 / 30; time.sleep(max(0, t - time.time()))
