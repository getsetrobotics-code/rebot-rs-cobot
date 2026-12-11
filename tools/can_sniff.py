import socket, struct, time, sys
s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); s.bind(("can0",)); s.settimeout(0.2)
s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 1)
t0 = time.time(); n = 0
while time.time() - t0 < float(sys.argv[1]):
    try: f = s.recv(16)
    except socket.timeout: continue
    cid, dlc, data = struct.unpack("=IB3x8s", f); ext = bool(cid & 0x80000000); cid &= 0x1FFFFFFF
    print(f"{time.time()-t0:6.3f} {'EXT' if ext else 'STD'} id=0x{cid:08X} dlc={dlc} {data[:dlc].hex()}"); n += 1
print("frames", n)
