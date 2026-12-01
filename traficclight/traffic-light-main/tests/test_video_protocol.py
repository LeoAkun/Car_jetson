import unittest

from traffic_light_stream.video_protocol import FrameParser, encode_frame


class VideoProtocolTest(unittest.TestCase):
    def test_network_order_header(self):
        self.assertEqual(encode_frame(b"abc"), b"\x00\x00\x00\x03abc")

    def test_split_and_multiple_frames(self):
        wire = encode_frame(b"one") + encode_frame(b"two")
        parser = FrameParser()
        self.assertEqual(parser.feed(wire[:5]), [])
        self.assertEqual(parser.feed(wire[5:]), [b"one", b"two"])

    def test_rejects_empty_payload(self):
        with self.assertRaisesRegex(ValueError, "must not be empty"):
            encode_frame(b"")

    def test_rejects_invalid_wire_size(self):
        parser = FrameParser(max_frame_size=8)
        with self.assertRaisesRegex(ValueError, "invalid JPEG payload size"):
            parser.feed(b"\x00\x00\x00\x09")
        self.assertEqual(parser.buffer, bytearray())

    def test_finish_rejects_truncated_frame(self):
        parser = FrameParser()
        parser.feed(encode_frame(b"jpeg")[:-1])
        with self.assertRaisesRegex(ValueError, "truncated JPEG frame"):
            parser.finish()
        self.assertEqual(parser.buffer, bytearray())

    def test_finish_accepts_frame_boundary(self):
        parser = FrameParser()
        self.assertEqual(parser.feed(encode_frame(b"jpeg")), [b"jpeg"])
        self.assertIsNone(parser.finish())


if __name__ == "__main__":
    unittest.main()
