"""One JSON result per line."""

import json


def encode_result(result: dict) -> bytes:
    return json.dumps(result, ensure_ascii=False).encode("utf-8") + b"\n"


class ResultParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data: bytes):
        self.buffer.extend(data)
        results = []
        while b"\n" in self.buffer:
            line, _, rest = self.buffer.partition(b"\n")
            self.buffer = bytearray(rest)
            if line:
                results.append(json.loads(line.decode("utf-8")))
        return results
