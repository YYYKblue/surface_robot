import unittest
from operator_app.operator_app_189.camera_address import normalize_address, usb_camera_url


class AddressTests(unittest.TestCase):
    def test_usb_uses_robot_host(self):
        self.assertEqual(usb_camera_url("ws://nano:8765"), "rtsp://nano:8554/usb")
        self.assertEqual(usb_camera_url("ws://[::1]:8765"), "rtsp://[::1]:8554/usb")

    def test_g11_ip_and_full_url(self):
        expected = "rtsp://192.168.1.79:8554/stream=0"
        self.assertEqual(normalize_address(" 192.168.1.79 "), expected)
        self.assertEqual(normalize_address(expected), expected)

    def test_ipv6_and_query(self):
        self.assertEqual(normalize_address("::1"), "rtsp://[::1]:8554/stream=0")
        value = "rtsp://camera.local:554/live?channel=1"
        self.assertEqual(normalize_address(value), value)

    def test_invalid_and_credential_addresses(self):
        for value in ("", "http://192.168.1.79", "rtsp:///stream", "rtsp://host:0/x",
                      "rtsp://host:99999/x", "rtsp://host:bad/x", "rtsp://host/x\n--option",
                      "rtsp://user:password@host/x", "rtsp://host/x#video=h264", "192.168.1.999"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                normalize_address(value)


if __name__ == "__main__":
    unittest.main()
