import unittest

from traffic_light_stream.result_protocol import ResultParser, encode_result


class ResultProtocolTest(unittest.TestCase):
    def test_split_and_multiple_results(self):
        first = encode_result({"state": "RED"})
        second = encode_result({"state": "GREEN"})
        parser = ResultParser()
        self.assertEqual(parser.feed(first[:3]), [])
        self.assertEqual(parser.feed(first[3:] + second), [{"state": "RED"}, {"state": "GREEN"}])


if __name__ == "__main__":
    unittest.main()
