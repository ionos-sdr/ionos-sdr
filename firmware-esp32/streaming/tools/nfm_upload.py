#!/usr/bin/env python3
"""nfm_upload.py - put an MP3 on the ionos-mini for the standalone NFM TX,
over the console UART (CH343, 115200 Bd) - no WiFi needed.

    python nfm_upload.py COM18 talk.mp3 [--name other.mp3]

Protocol (console command NFMRX, firmware nfm_play.cpp): "NFMRX <size> <name>"
-> "NFMRX READY"; then 1024-byte chunks, each followed by its CRC32 (zlib,
little endian) and acknowledged with "NFMRX OK <total>" or "NFMRX BAD"
(resent); "NFMRX DONE <name> <size>" at the end. ~10 kB/s: 1 MB takes
about 1.7 min. Over WiFi the same is faster: http://<ip>:8081/ or
    curl -F file=@talk.mp3 http://<ip>:8081/upload

DTR/RTS stay low: opening the port does not reset the ESP32.
"""
import argparse, os, sys, time, zlib
import serial

CHUNK = 1024


def wait_reply(s, timeout=8.0):
    """Next 'NFMRX ...' line; other console output is skipped."""
    t0, buf = time.time(), b''
    while time.time() - t0 < timeout:
        buf += s.read(max(1, s.in_waiting))
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            t = line.decode('utf-8', 'replace').strip()
            if t.startswith('NFMRX'):
                return t
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port')
    ap.add_argument('file')
    ap.add_argument('--name', help='name on the device (default: the file name)')
    a = ap.parse_args()
    data = open(a.file, 'rb').read()
    name = a.name or os.path.basename(a.file)
    s = serial.Serial()
    s.port, s.baudrate, s.timeout, s.dtr, s.rts = a.port, 115200, 0.05, False, False
    s.open()
    time.sleep(0.3); s.reset_input_buffer()
    s.write(('NFMRX %d %s\n' % (len(data), name)).encode())
    r = wait_reply(s)
    if r != 'NFMRX READY':
        sys.exit('device: %s' % r)
    t0, pos, retries = time.time(), 0, 0
    while pos < len(data):
        c = data[pos:pos + CHUNK]
        s.write(c + zlib.crc32(c).to_bytes(4, 'little'))
        r = wait_reply(s)
        if r and (r.startswith('NFMRX OK') or r.startswith('NFMRX DONE')):
            pos += len(c); retries = 0
            if pos % (64 * CHUNK) < CHUNK or pos == len(data):
                el = time.time() - t0
                print('\r%7d / %d B  %.1f kB/s' % (pos, len(data), pos / 1024 / max(el, 0.01)), end='', flush=True)
            if r.startswith('NFMRX DONE'):
                break
        elif r and r.startswith('NFMRX BAD'):
            retries += 1
        else:
            print()
            sys.exit('device: %s' % (r or 'no answer (timeout)'))
        if retries > 5:
            sys.exit('\ntoo many CRC errors')
    print('\n%s' % r)
    s.close()


if __name__ == '__main__':
    main()
