import unittest

from traffic_light_stream.video_protocol import FrameParser, encode_frame


class VideoProtocolTest(unittest.TestCase):
    def test_split_and_multiple_frames(self):
        wire = encode_frame(b"one") + encode_frame(b"two")
        parser = FrameParser()
        self.assertEqual(parser.feed(wire[:5]), [])
        self.assertEqual(parser.feed(wire[5:]), [b"one", b"two"])


if __name__ == "__main__":
    unittest.main()
