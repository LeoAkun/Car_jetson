"""Length-prefixed JPEG frames."""

import struct


def encode_frame(jpeg: bytes) -> bytes:
    return struct.pack("!I", len(jpeg)) + jpeg


class FrameParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data: bytes):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 4:
            size = struct.unpack("!I", self.buffer[:4])[0]
            if len(self.buffer) < size + 4:
                break
            frames.append(bytes(self.buffer[4:size + 4]))
            del self.buffer[:size + 4]
        return frames
