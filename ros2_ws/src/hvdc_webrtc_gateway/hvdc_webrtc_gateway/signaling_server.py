#!/usr/bin/env python3
from aiohttp import web
import json

CLIENTS = set()
LAST_OFFER = None

async def ws_handler(request):
  global LAST_OFFER
  ws = web.WebSocketResponse(heartbeat=20)
  await ws.prepare(request)
  CLIENTS.add(ws)
  if LAST_OFFER is not None:
    try:
      await ws.send_str(LAST_OFFER)
    except Exception:
      pass
  try:
    async for msg in ws:
      if msg.type == web.WSMsgType.TEXT:
        try:
          data = json.loads(msg.data)
          if data.get("type") == "offer":
            LAST_OFFER = msg.data
        except Exception:
          pass
        for c in list(CLIENTS):
          if c is not ws:
            await c.send_str(msg.data)
  finally:
    CLIENTS.discard(ws)
  return ws

INDEX_HTML = """<!doctype html>
<html>
<head>
  <meta charset="utf-8" />
  <title>HVDC Thermal WebRTC</title>
  <style>
    body { font-family: system-ui, sans-serif; margin: 18px; }
    video { width: 100%; max-width: 980px; background:#111; border-radius: 12px; }
    .row { margin-top: 10px; }
  </style>
</head>
<body>
  <h2>HVDC Thermal Stream (WebRTC)</h2>
  <video id="v" autoplay playsinline controls></video>
  <div class="row" id="status">Connecting…</div>

<script>
(() => {
  const status = (s) => document.getElementById('status').textContent = s;
  const pc = new RTCPeerConnection({
    iceServers: [{urls:["stun:stun.l.google.com:19302"]}]
  });
  const v = document.getElementById('v');

  pc.ontrack = (ev) => { v.srcObject = ev.streams[0]; status("Streaming ✅"); };

  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => status("Signaling connected…");
  ws.onmessage = async (ev) => {
    const m = JSON.parse(ev.data);
    if (m.type === "offer") {
      await pc.setRemoteDescription(m.sdp);
      const ans = await pc.createAnswer();
      await pc.setLocalDescription(ans);
      ws.send(JSON.stringify({type:"answer", sdp: pc.localDescription}));
    } else if (m.type === "ice") {
      try { await pc.addIceCandidate(m.candidate); } catch(e) {}
    }
  };

  pc.onicecandidate = (ev) => {
    if (ev.candidate) ws.send(JSON.stringify({type:"ice", candidate: ev.candidate}));
  };
})();
</script>
</body>
</html>
"""

async def index(request):
    return web.Response(text=INDEX_HTML, content_type="text/html")

def main():
    app = web.Application()
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    web.run_app(app, host="0.0.0.0", port=8081)

if __name__ == "__main__":
    main()
