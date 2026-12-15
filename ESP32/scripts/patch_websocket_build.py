from pathlib import Path
from runpy import run_path

Import("env")


def atomic_websocket_frame(build_env, node):
    source = Path(node.srcnode().get_abspath())
    if source.name != "AsyncWebSocket.cpp" or source.parent.parent.name != "ESPAsyncWebServer":
        return node
    scripts = Path(build_env.subst("$PROJECT_DIR")) / "scripts"
    destination = Path(build_env.subst("$BUILD_DIR")) / "atomic-websocket" / "AtomicAsyncWebSocket.cpp"
    patch = run_path(str(scripts / "websocket_patch.py"))
    patch["write_patched_source"](source, destination, scripts / "websocket_frame.cpp.inc")
    return build_env.File(str(destination))


if env.subst("$PIOENV") == "esp32doit-devkit-v1":
    env.AddBuildMiddleware(atomic_websocket_frame)
