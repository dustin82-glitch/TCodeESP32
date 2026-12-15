import unittest
from pathlib import Path

from websocket_patch import ACK_FIXED, patch_source


class WebSocketPatchTests(unittest.TestCase):
    def setUp(self):
        self.project = Path(__file__).resolve().parent.parent
        self.source = (
            self.project / ".pio" / "libdeps" / "esp32doit-devkit-v1"
            / "ESPAsyncWebServer" / "src" / "AsyncWebSocket.cpp"
        ).read_bytes()
        self.function = (self.project / "scripts" / "websocket_frame.cpp.inc").read_text()

    def test_atomic_write_and_failed_frame_acknowledgements(self):
        patched = patch_source(self.source, self.function)
        start = patched.index("size_t webSocketSendFrame(")
        end = patched.index("size_t AsyncWebSocketControl::send(", start)
        frame = patched[start:end]
        self.assertEqual(frame.count("client->add("), 1)
        self.assertIn("client->add((const char *)frame, headLen + len)", frame)
        self.assertIn(ACK_FIXED, patched)

    def test_line_endings_do_not_change_patch(self):
        normalized = self.source.decode().replace("\r\n", "\n")
        self.assertEqual(
            patch_source(normalized.encode(), self.function),
            patch_source(normalized.replace("\n", "\r\n").encode(), self.function),
        )

    def test_rejects_unknown_dependency_source(self):
        with self.assertRaisesRegex(ValueError, "Unexpected ESPAsyncWebServer source"):
            patch_source(self.source + b"\n", self.function)


if __name__ == "__main__":
    unittest.main()
