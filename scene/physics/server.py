"""Loopback-only MuJoCo preview. Run from scene with python -m physics.server."""

import argparse
import asyncio
import json
import logging
import socket
import webbrowser
from contextlib import suppress
from pathlib import Path
from time import monotonic

import cv2
from aiohttp import WSMsgType, web

from .dashboard import DT, Dashboard

WEB = Path(__file__).with_name("web")
LOG = logging.getLogger("arena")
HEADERS = {
    "Cache-Control": "no-store",
    "X-Content-Type-Options": "nosniff",
    "Content-Security-Policy": "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self' ws://127.0.0.1:*; img-src 'self' blob: data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
}


class Server:
    """One OpenGL owner. Slow/hidden tabs never accumulate a queue of images."""

    def __init__(self, dashboard, port):
        self.board = dashboard
        self.host = "127.0.0.1:" + str(port)
        self.url = "http://" + self.host
        self.clients = {}
        self.dirty = True
        self.changed = None
        self.epoch = 0

    async def resource(self, request):
        if request.host != self.host:
            raise web.HTTPForbidden()
        if request.path == "/health":
            return web.json_response({"id": "xiaomi-cup-mujoco", "ready": True}, headers=HEADERS)
        filenames = {"/": "index.html", "/view.js": "view.js", "/style.css": "style.css"}
        if request.path not in filenames:
            raise web.HTTPNotFound()
        return web.FileResponse(WEB / filenames[request.path], headers=HEADERS)

    def change(self, restart=False):
        if restart:
            self.epoch += 1
        self.dirty = True
        self.changed.set()

    async def connection(self, request):
        if request.host != self.host or request.headers.get("Origin") != self.url:
            raise web.HTTPForbidden()
        ws = web.WebSocketResponse(heartbeat=20, max_msg_size=3072, compress=False)
        await ws.prepare(request)
        self.clients[ws] = True
        self.change(True)
        try:
            async for message in ws:
                if message.type != WSMsgType.TEXT:
                    break
                try:
                    msg = json.loads(message.data)
                    if not isinstance(msg, dict):
                        raise ValueError("无法读取指令")
                    if msg.get("type") == "seen":
                        self.clients[ws] = True
                        if self.dirty:
                            self.changed.set()
                        continue
                    if msg.get("type") in ("start", "reset"):
                        await ws.send_json({"busy": True})
                        await asyncio.sleep(0.02)
                    self.board.command(msg)
                    self.change(msg["type"] not in ("camera", "orbit", "forces", "box"))
                except (ValueError, TypeError, KeyError, OverflowError) as exc:
                    await ws.send_json({"error": "请检查赛题参数 · " + str(exc)})
                except Exception:
                    LOG.exception("Unable to update the simulation")
                    self.board.playing = False
                    await ws.send_json({"error": "模型加载失败，请查看启动窗口并重试"})
                    self.change(True)
        finally:
            self.clients.pop(ws, None)
            self.change(True)
        return ws

    async def clock(self):
        last = monotonic()
        credit = 0.0
        epoch = -1
        previous_frame = 0.0
        while True:
            if not self.clients or (not self.board.playing and not self.dirty):
                self.changed.clear()
                await self.changed.wait()
                last = monotonic()
                continue
            now = monotonic()
            if self.epoch != epoch:
                epoch = self.epoch
                credit = 0.0
                last = now
            if self.board.playing:
                credit += max(0.0, min(now - last, 0.16)) * self.board.rate
                steps = min(6, int(credit / DT))
                if steps:
                    self.board.advance(steps)
                    credit -= DT * steps
                    self.dirty = True
            last = now
            free = [ws for ws, ready in self.clients.items() if ready and not ws.closed]
            if self.dirty and free and now - previous_frame > 0.030:
                packet = self.board.packet()
                previous_frame = now
                self.dirty = False
                for ws in free:
                    if ws not in self.clients:
                        continue
                    self.clients[ws] = False
                    with suppress(ConnectionError, RuntimeError):
                        await ws.send_bytes(packet)
            await asyncio.sleep(0.004)

    async def serve(self, sock, show):
        self.changed = asyncio.Event()
        app = web.Application(client_max_size=4096)
        app.router.add_get("/session", self.connection)
        app.router.add_get("/{path:.*}", self.resource)
        runner = web.AppRunner(app, access_log=None)
        await runner.setup()
        site = web.SockSite(runner, sock)
        await site.start()
        print("CyberDog 2 | MuJoCo   " + self.url + "/", flush=True)
        if show:
            webbrowser.open(self.url + "/")
        try:
            await self.clock()
        finally:
            for ws in list(self.clients):
                await ws.close()
            await runner.cleanup()


def main():
    parser = argparse.ArgumentParser(description="Xiaomi Cup / CyberDog 2")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument(
        "--open", action="store_true", help="Open local viewer in the default browser"
    )
    parser.add_argument("--play", action="store_true", help="Start when the first viewer connects")
    args = parser.parse_args()
    if hasattr(asyncio, "WindowsSelectorEventLoopPolicy"):
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    cv2.setNumThreads(1)
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            sock.bind(("127.0.0.1", args.port))
        except OSError:
            if not args.open:
                raise
            # A second click reuses this model server, never a different web app.
            from urllib.request import urlopen

            url = f"http://127.0.0.1:{args.port}/"
            try:
                with urlopen(url + "health", timeout=1) as resp:
                    if json.load(resp).get("id") == "xiaomi-cup-mujoco":
                        webbrowser.open(url)
                        return
            except (OSError, ValueError, AttributeError):
                pass
            sock.bind(("127.0.0.1", 0))
        board = Dashboard()
        board.playing = args.play
        try:
            asyncio.run(Server(board, sock.getsockname()[1]).serve(sock, args.open))
        except KeyboardInterrupt:
            pass
        finally:
            board.close()


if __name__ == "__main__":
    main()
