import unittest

import server


class WebPagesTest(unittest.TestCase):
    def test_every_served_page_exists(self):
        for path, (filename, _kind) in server.PAGES.items():
            with self.subTest(path=path):
                self.assertTrue((server.WEB / filename).is_file(), filename)

    def test_fonts_are_served_with_font_and_text_types(self):
        fonts = {path: kind for path, (_name, kind) in server.PAGES.items() if path.startswith("/fonts/")}
        self.assertEqual(fonts["/fonts/InterVariable.woff2"], "font/woff2")
        for weight in ("Regular", "Medium", "Bold"):
            self.assertEqual(fonts[f"/fonts/JetBrainsMono-{weight}.woff2"], "font/woff2")
        self.assertEqual(fonts["/fonts/Inter-OFL.txt"], "text/plain")
        self.assertEqual(fonts["/fonts/JetBrainsMono-OFL.txt"], "text/plain")


if __name__ == "__main__":
    unittest.main()
