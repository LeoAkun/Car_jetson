import socket
import unittest

from traffic_light_stream.result_protocol import ResultParser
from traffic_light_stream.result_server import ResultServer


class ResultServerTest(unittest.TestCase):
    def setUp(self):
        self.logs = []
        self.server = ResultServer(
            "127.0.0.1",
            0,
            send_timeout=1.0,
            log=self.logs.append,
        ).start()

    def tearDown(self):
        self.server.stop()

    def test_result_is_ndjson_and_contains_only_contract_fields(self):
        with socket.create_connection(self.server.address, timeout=1) as client:
            client.settimeout(1)
            self.assertTrue(self.server.wait_for_client(1))
            self.assertTrue(
                self.server.publish(
                    {"state": "GREEN", "confidence": 0.88, "bbox": [1, 2, 3, 4]}
                )
            )
            results = ResultParser().feed(client.recv(4096))

        self.assertEqual(
            results,
            [{"state": "GREEN", "confidence": 0.88, "bbox": [1, 2, 3, 4]}],
        )

    def test_publish_without_bridge_drops_result(self):
        self.assertFalse(
            self.server.publish(
                {"state": "RED", "confidence": 0.9, "bbox": [1, 2, 3, 4]}
            )
        )


if __name__ == "__main__":
    unittest.main()
