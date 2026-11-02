#!/usr/bin/env python3
"""
pcap_rtps.py - PSE_ROS_WT_07 (SROS2): doc file .pcap (tcpdump) va dem xem goi RTPS co bi ma hoa khong.

Khong can Wireshark hay thu vien ngoai: tu doc dinh dang pcap (Ethernet / Linux cooked / loopback),
tach UDP, tim header RTPS va liet ke cac submessage. Dau hieu:
  DATA (0x15) + doc duoc chu "Hello World"         -> du lieu di dang ro (khong bao mat)
  SEC_BODY (0x30) / SEC_PREFIX (0x31) / SEC_POSTFIX (0x32)
  SRTPS_PREFIX (0x33) / SRTPS_POSTFIX (0x34)        -> submessage/thong diep da duoc DDS-Security
                                                       ma hoa hoac ky (AES-GCM / GMAC)

Cach chay:
  python3 tools/pcap_rtps.py ~/wt07_logs/plain.pcap ~/wt07_logs/secure.pcap
"""

import struct
import sys
from collections import Counter

SUBMSG = {0x01: 'PAD', 0x06: 'ACKNACK', 0x07: 'HEARTBEAT', 0x08: 'GAP', 0x09: 'INFO_TS',
          0x0c: 'INFO_SRC', 0x0d: 'INFO_REPLY_IP4', 0x0e: 'INFO_DST', 0x0f: 'INFO_REPLY',
          0x12: 'NACK_FRAG', 0x13: 'HEARTBEAT_FRAG', 0x15: 'DATA', 0x16: 'DATA_FRAG',
          0x30: 'SEC_BODY', 0x31: 'SEC_PREFIX', 0x32: 'SEC_POSTFIX', 0x33: 'SRTPS_PREFIX',
          0x34: 'SRTPS_POSTFIX'}
SECURE = {'SEC_BODY', 'SEC_PREFIX', 'SEC_POSTFIX', 'SRTPS_PREFIX', 'SRTPS_POSTFIX'}


def packets(path):
    data = open(path, 'rb').read()
    magic = data[:4]
    if magic in (b'\xd4\xc3\xb2\xa1', b'\x4d\x3c\xb2\xa1'):
        e = '<'
    elif magic in (b'\xa1\xb2\xc3\xd4', b'\xa1\xb2\x3c\x4d'):
        e = '>'
    else:
        raise SystemExit(f'{path}: khong phai pcap (pcapng thi doi bang: tcpdump -w ... la pcap)')
    linktype = struct.unpack(e + 'I', data[20:24])[0]
    off = 24
    while off + 16 <= len(data):
        _, _, incl, _ = struct.unpack(e + 'IIII', data[off:off + 16])
        off += 16
        yield linktype, data[off:off + incl]
        off += incl


def udp_payload(linktype, frame):
    if linktype == 1:            # Ethernet
        if len(frame) < 14 or frame[12:14] != b'\x08\x00':
            return None
        ip = frame[14:]
    elif linktype == 113:        # Linux cooked (tcpdump -i any)
        if frame[14:16] != b'\x08\x00':
            return None
        ip = frame[16:]
    elif linktype == 276:        # Linux cooked v2
        if frame[0:2] != b'\x08\x00':
            return None
        ip = frame[20:]
    elif linktype in (0, 108):   # BSD loopback
        ip = frame[4:]
    elif linktype == 101:        # raw IP
        ip = frame
    else:
        return None
    if len(ip) < 20 or ip[0] >> 4 != 4 or ip[9] != 17:
        return None
    ihl = (ip[0] & 0x0f) * 4
    return ip[ihl + 8:]


def rtps_submessages(p):
    if len(p) < 20 or p[:4] != b'RTPS':
        return None
    subs, off = [], 20
    while off + 4 <= len(p):
        sid, flags = p[off], p[off + 1]
        e = '<' if flags & 1 else '>'
        length = struct.unpack(e + 'H', p[off + 2:off + 4])[0]
        subs.append(SUBMSG.get(sid, f'0x{sid:02x}'))
        if length == 0:
            break
        off += 4 + length
    return subs


def analyze(path, needle=b'Hello World'):
    n_udp = n_rtps = n_plain = n_sec = 0
    kinds = Counter()
    for lt, fr in packets(path):
        pl = udp_payload(lt, fr)
        if pl is None:
            continue
        n_udp += 1
        subs = rtps_submessages(pl)
        if subs is None:
            continue
        n_rtps += 1
        kinds.update(subs)
        if needle in pl:
            n_plain += 1
        if SECURE & set(subs):
            n_sec += 1
    print(f'\n== {path}')
    print(f'  goi UDP: {n_udp} | goi RTPS: {n_rtps} | goi co submessage bao mat: {n_sec} | '
          f'goi doc duoc "{needle.decode()}": {n_plain}')
    print('  submessage: ' + ', '.join(f'{k} {v}' for k, v in kinds.most_common()))
    return dict(udp=n_udp, rtps=n_rtps, secure=n_sec, plain=n_plain, kinds=dict(kinds))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for f in sys.argv[1:]:
        analyze(f)
