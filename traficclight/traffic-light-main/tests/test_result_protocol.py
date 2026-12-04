import unittest

from traffic_light_stream.result_protocol import ResultParser, encode_result


class ResultProtocolTest(unittest.TestCase):
    def test_split_and_multiple_results(self):
        first_result = {"state": "RED", "confidence": 0.9, "bbox": [1, 2, 3, 4]}
        second_result = {"state": "GREEN", "confidence": 0.8, "bbox": [5, 6, 7, 8]}
        first = encode_result(first_result)
        second = encode_result(second_result)
        parser = ResultParser()
        self.assertEqual(parser.feed(first[:3]), [])
        self.assertEqual(parser.feed(first[3:] + second), [first_result, second_result])


if __name__ == "__main__":
    unittest.main()
