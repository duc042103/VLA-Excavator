"""Read the RDS1 binary stream, including fragmented frames and line noise."""
from binascii import crc_hqx
from struct import Struct

PAYLOAD = Struct('<4sII6H')
SIZE = PAYLOAD.size + 2
MAGIC = b'RDS1'


class Stream:
    def __init__(self):
        self.buf = bytearray()
        self.invalid = 0

    def feed(self, chunk):
        self.buf.extend(chunk)
        samples = []
        while len(self.buf) >= SIZE:
            offset = self.buf.find(MAGIC)
            if offset < 0:
                del self.buf[:-3]
                break
            del self.buf[:offset]
            if len(self.buf) < SIZE:
                break
            payload = self.buf[:PAYLOAD.size]
            crc = int.from_bytes(self.buf[PAYLOAD.size:SIZE], 'little')
            _, seq, ms, *adc = PAYLOAD.unpack(payload)
            if crc != crc_hqx(payload, 0xffff) or max(adc) > 4095:
                self.invalid += 1
                del self.buf[0]
                continue
            samples.append((seq, ms, adc[:3], adc[3:]))
            del self.buf[:SIZE]
        return samples
