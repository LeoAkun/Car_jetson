"""Length-prefixed JPEG frames used by the camera TCP stream."""

import struct


HEADER = struct.Struct("!I")
MAX_FRAME_SIZE = 16 * 1024 * 1024


def encode_frame(jpeg: bytes) -> bytes:
    """Return one JPEG prefixed with its four-byte network-order length."""
    size = len(jpeg)
    if size <= 0:
        raise ValueError("JPEG payload must not be empty")
    if size > MAX_FRAME_SIZE:
        raise ValueError(
            f"JPEG payload is too large: {size} bytes (max {MAX_FRAME_SIZE})"
        )
    return HEADER.pack(size) + jpeg


class FrameParser:
    def __init__(self, max_frame_size: int = MAX_FRAME_SIZE):
        if max_frame_size <= 0:
            raise ValueError("max_frame_size must be positive")
        self.max_frame_size = max_frame_size
        self.buffer = bytearray()

    def feed(self, data: bytes):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= HEADER.size:
            size = HEADER.unpack(self.buffer[:HEADER.size])[0]
            if size <= 0 or size > self.max_frame_size:
                self.buffer.clear()
                raise ValueError(
                    f"invalid JPEG payload size: {size} "
                    f"(max {self.max_frame_size})"
                )
            frame_end = HEADER.size + size
            if len(self.buffer) < frame_end:
                break
            frames.append(bytes(self.buffer[HEADER.size:frame_end]))
            del self.buffer[:frame_end]
        return frames

    def finish(self):
        """Reject a connection that ends in the middle of a framed JPEG."""

        if self.buffer:
            buffered = len(self.buffer)
            self.buffer.clear()
            raise ValueError(
                f"truncated JPEG frame at end of stream: {buffered} buffered bytes"
            )
