from email.message import Message
import unittest

from roboat.core.gcs_gateway import listener_host
from server import tailnet_address


def headers(host):
    message = Message()
    message["Host"] = host
    return message


class TailnetListenerTest(unittest.TestCase):
    def test_only_tailscale_addresses_are_accepted(self):
        self.assertEqual(str(tailnet_address("100.107.197.0")), "100.107.197.0")
        for text in ("10.42.43.1", "100.128.0.1", "0.0.0.0", "roboat-jetson"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                tailnet_address(text)

    def test_tailnet_listener_accepts_only_its_own_address(self):
        local = ("100.107.197.0", 8443)
        self.assertEqual(listener_host(headers("100.107.197.0:8443"), local, "https"), "100.107.197.0:8443")
        for host in ("10.42.43.1:8443", "roboat-jetson.example.ts.net", "evil.example:8443"):
            with self.subTest(host=host):
                self.assertIsNone(listener_host(headers(host), local, "https"))


if __name__ == "__main__":
    unittest.main()
