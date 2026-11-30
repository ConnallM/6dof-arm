import gzip, struct, sys, json

def read_nbt(b):
    pos = [0]
    def r(n):
        v = b[pos[0]:pos[0]+n]; pos[0] += n; return v
    def payload(t):
        if t == 1: return struct.unpack('>b', r(1))[0]
        if t == 2: return struct.unpack('>h', r(2))[0]
        if t == 3: return struct.unpack('>i', r(4))[0]
        if t == 4: return struct.unpack('>q', r(8))[0]
        if t == 5: return struct.unpack('>f', r(4))[0]
        if t == 6: return struct.unpack('>d', r(8))[0]
        if t == 7:
            n = struct.unpack('>i', r(4))[0]; return list(r(n))
        if t == 8:
            n = struct.unpack('>H', r(2))[0]; return r(n).decode('utf-8', 'replace')
        if t == 9:
            et = r(1)[0]; n = struct.unpack('>i', r(4))[0]
            return [payload(et) for _ in range(n)]
        if t == 10:
            d = {}
            while True:
                tt = r(1)[0]
                if tt == 0: return d
                name = payload(8)
                d[name] = payload(tt)
        if t == 11:
            n = struct.unpack('>i', r(4))[0]; return list(struct.unpack('>%di' % n, r(4*n)))
        if t == 12:
            n = struct.unpack('>i', r(4))[0]; return list(struct.unpack('>%dq' % n, r(8*n)))
        raise ValueError(t)
    t = r(1)[0]; payload(8)
    return payload(t)

