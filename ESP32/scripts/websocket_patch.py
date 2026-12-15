from hashlib import sha256
from pathlib import Path


SOURCE_HASH = "4089b526af5afe6761c46b0557cdd95babecced03fa01dc0b3bdc96e2dffd371"
ACK_UPDATE = "    _ack -= (toSend - sent);"
ACK_FIXED = (
    "    _ack -= (toSend - sent) + "
    "(sent == 0 ? ((toSend < 126) ? 2 : 4) + (_mask * 4) : 0);"
)


def patch_source(source: bytes, frame_function: str) -> str:
    text = source.decode("utf-8").replace("\r\n", "\n")
    digest = sha256(text.encode("utf-8")).hexdigest()
    if digest != SOURCE_HASH:
        raise ValueError("Unexpected ESPAsyncWebServer source; review the atomic-frame patch.")
    start = text.index("size_t webSocketSendFrame(")
    end = text.index("size_t AsyncWebSocketControl::send(", start)
    if text.count(ACK_UPDATE) != 1:
        raise ValueError("Unexpected WebSocket acknowledgement accounting.")
    return (text[:start] + frame_function.rstrip() + "\n\n" + text[end:]).replace(
        ACK_UPDATE, ACK_FIXED
    )


def write_patched_source(source: Path, destination: Path, frame_function: Path) -> None:
    patched = patch_source(source.read_bytes(), frame_function.read_text(encoding="utf-8"))
    destination.parent.mkdir(parents=True, exist_ok=True)
    if not destination.exists() or destination.read_text(encoding="utf-8") != patched:
        destination.write_text(patched, encoding="utf-8", newline="\n")

