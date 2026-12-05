import unittest

import server


class WebPagesTest(unittest.TestCase):
    def test_every_served_page_exists(self):
        for path, (filename, _kind) in server.PAGES.items():
            with self.subTest(path=path):
                self.assertTrue((server.WEB / filename).is_file(), filename)

    def test_servo_labels_preserve_pilot_element_ids_and_binding_keys(self):
        html = (server.WEB / "index.html").read_text(encoding="utf-8")
        bindings = (server.WEB / "bindings.js").read_text(encoding="utf-8")
        sensors = (server.WEB / "gcs-sensors.js").read_text(encoding="utf-8")
        self.assertIn('id="actuator-title">Servo</h2>', html)
        self.assertIn('id="actuator-arm" disabled>Arm servo</button>', html)
        self.assertIn("Waiting for servo status.", html)
        self.assertEqual(bindings.count('actuator: ["Toggle servo",'), 2)
        self.assertIn('"Servo armed"', sensors)

    def test_fonts_are_served_with_font_and_text_types(self):
        fonts = {path: kind for path, (_name, kind) in server.PAGES.items() if path.startswith("/fonts/")}
        for weight in ("Regular", "Medium", "SemiBold", "Bold"):
            self.assertEqual(fonts[f"/fonts/IBMPlexSans-{weight}.woff2"], "font/woff2")
        for weight in ("Regular", "Medium", "SemiBold"):
            self.assertEqual(fonts[f"/fonts/IBMPlexMono-{weight}.woff2"], "font/woff2")
        self.assertEqual(fonts["/fonts/IBMPlex-OFL.txt"], "text/plain")
        self.assertEqual(len(fonts), 8)



if __name__ == "__main__":
    unittest.main()
