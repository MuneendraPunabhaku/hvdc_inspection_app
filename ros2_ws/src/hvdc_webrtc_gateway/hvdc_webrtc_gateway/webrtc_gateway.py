#!/usr/bin/env python3
import asyncio
import json
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import gi
gi.require_version("Gst", "1.0")
gi.require_version("GstWebRTC", "1.0")
gi.require_version("GstSdp", "1.0")
from gi.repository import Gst, GstWebRTC, GstSdp, GLib  # noqa

import aiohttp


class WebRTCGateway(Node):
    def __init__(self):
        super().__init__("hvdc_webrtc_gateway")

        self.declare_parameter("image_topic", "/thermal/image_viz")
        self.declare_parameter("fps", 18.0)
        self.declare_parameter("width", 320)
        self.declare_parameter("height", 240)
        self.declare_parameter("signaling_url", "http://127.0.0.1:8081/ws")
        self.declare_parameter("bitrate_kbps", 1200)
        self.declare_parameter("keyint", 30)

        self.topic = self.get_parameter("image_topic").value
        self.fps = float(self.get_parameter("fps").value)
        self.w = int(self.get_parameter("width").value)
        self.h = int(self.get_parameter("height").value)
        self.signaling_url = self.get_parameter("signaling_url").value
        self.bitrate_kbps = int(self.get_parameter("bitrate_kbps").value)
        self.keyint = int(self.get_parameter("keyint").value)

        self.bridge = CvBridge()
        self.latest_rgb = None
        self.latest_lock = threading.Lock()
        self.create_subscription(Image, self.topic, self.cb, 10)

        # Precompute a simple jet-style colormap LUT
        x = np.linspace(0.0, 1.0, 256)
        r = np.clip(1.5 - np.abs(4.0 * x - 3.0), 0.0, 1.0)
        g = np.clip(1.5 - np.abs(4.0 * x - 2.0), 0.0, 1.0)
        b = np.clip(1.5 - np.abs(4.0 * x - 1.0), 0.0, 1.0)
        self.lut = (np.stack([r, g, b], axis=1) * 255.0).astype(np.uint8)

        Gst.init(None)

        # ---- Build pipeline programmatically (no gst_parse_launch linking surprises) ----
        self.pipe = Gst.Pipeline.new("hvdc_webrtc_pipe")

        self.webrtc = Gst.ElementFactory.make("webrtcbin", "webrtc")
        if not self.webrtc:
            raise RuntimeError("webrtcbin not available. Install gir1.2-gstwebrtc-1.0 / gstreamer webrtc plugins")
        self.webrtc.set_property("stun-server", "stun://stun.l.google.com:19302")
        self.webrtc.connect("on-negotiation-needed", self.on_negotiation_needed)
        self.webrtc.connect("on-ice-candidate", self.on_ice_candidate)

        # ---- IMPORTANT: create a send-only video transceiver ----
        rtp_caps = Gst.Caps.from_string(
            "application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000"
        )
        self.webrtc.emit(
            "add-transceiver",
            GstWebRTC.WebRTCRTPTransceiverDirection.SENDONLY,
            rtp_caps,
        )

        # Listen for pads (required to expose track to browser)
        self.webrtc.connect("pad-added", self.on_pad_added)

        self.appsrc = Gst.ElementFactory.make("appsrc", "src")
        conv = Gst.ElementFactory.make("videoconvert", "conv")
        capsfilter = Gst.ElementFactory.make("capsfilter", "capsfilter")
        x264 = Gst.ElementFactory.make("x264enc", "x264")
        parse = Gst.ElementFactory.make("h264parse", "parse")
        pay = Gst.ElementFactory.make("rtph264pay", "pay")
        q = Gst.ElementFactory.make("queue", "q")

        for e in [self.appsrc, conv, capsfilter, x264, parse, pay, q, self.webrtc]:
            if not e:
                raise RuntimeError("Missing GStreamer element (check plugins): " + str(e))

        # Configure appsrc caps
        caps = Gst.Caps.from_string(
            f"video/x-raw,format=RGB,width={self.w},height={self.h},framerate={int(self.fps)}/1"
        )
        self.appsrc.set_property("caps", caps)
        self.appsrc.set_property("is-live", True)
        self.appsrc.set_property("format", Gst.Format.TIME)
        self.appsrc.set_property("do-timestamp", True)

        # Force I420 for baseline compatibility
        capsfilter.set_property("caps", Gst.Caps.from_string("video/x-raw,format=I420"))

        # Configure encoder for low latency
        x264.set_property("tune", "zerolatency")
        x264.set_property("speed-preset", "ultrafast")
        x264.set_property("bitrate", self.bitrate_kbps)   # kbps
        x264.set_property("key-int-max", self.keyint)
        if x264.find_property("profile") is not None:
            x264.set_property("profile", "baseline")

        parse.set_property("config-interval", -1)
        pay.set_property("pt", 96)
        pay.set_property("config-interval", 1)

        # Add elements
        self.pipe.add(self.appsrc)
        self.pipe.add(conv)
        self.pipe.add(capsfilter)
        self.pipe.add(x264)
        self.pipe.add(parse)
        self.pipe.add(pay)
        self.pipe.add(q)
        self.pipe.add(self.webrtc)

        
        if not self.appsrc.link(conv):
            raise RuntimeError("link appsrc -> conv failed")
        if not conv.link(capsfilter):
            raise RuntimeError("link conv -> capsfilter failed")
        if not capsfilter.link(x264):
            raise RuntimeError("link capsfilter -> x264 failed")
        if not x264.link(parse):
            raise RuntimeError("link x264 -> parse failed")
        if not parse.link(pay):
            raise RuntimeError("link parse -> pay failed")
        if not pay.link(q):
            raise RuntimeError("link pay -> queue failed")

        # Request sink pad from webrtcbin and link queue src pad to it
        webrtc_sinkpad = self.webrtc.get_request_pad("sink_%u")
        if not webrtc_sinkpad:
            try:
                webrtc_sinkpad = self.webrtc.request_pad_simple("sink_%u")
            except Exception:
                webrtc_sinkpad = None
        if not webrtc_sinkpad:
            try:
                webrtc_sinkpad = self.webrtc.request_pad_simple("sink_0")
            except Exception:
                webrtc_sinkpad = None
        if not webrtc_sinkpad:
            pad_template = self.webrtc.get_pad_template("sink_%u")
            if pad_template:
                webrtc_sinkpad = self.webrtc.request_pad(pad_template, "sink_0", None)
        if not webrtc_sinkpad:
            templates = self.webrtc.get_pad_template_list() or []
            tmpl_names = [t.get_name() for t in templates]
            raise RuntimeError(
                "Failed to get request pad sink_%u from webrtcbin. "
                f"Available pad templates: {tmpl_names}"
            )

        q_srcpad = q.get_static_pad("src")
        if not q_srcpad:
            raise RuntimeError("Queue src pad not found")

        if q_srcpad.link(webrtc_sinkpad) != Gst.PadLinkReturn.OK:
            raise RuntimeError("Failed to link queue -> webrtc sink pad")

        # GLib main loop for GStreamer callbacks
        self.mainloop = GLib.MainLoop()
        self.glib_thread = threading.Thread(target=self.mainloop.run, daemon=True)
        self.glib_thread.start()

        self.pipe.set_state(Gst.State.PLAYING)
        self.get_logger().info("GStreamer pipeline PLAYING (programmatic link OK)")

        self._ws = None
        self._ws_loop = None
        self._ws_ready = threading.Event()
        self._pending_msgs = []
        self._offer_sent = False
        self._answer_received = False
        threading.Thread(target=self.push_loop, daemon=True).start()
        threading.Thread(target=self.run_signaling, daemon=True).start()

    def cb(self, msg: Image):
        encoding = (msg.encoding or "").lower()

        if encoding in ("bgr8", "rgb8"):
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding=encoding)
            if encoding == "bgr8":
                rgb = frame[:, :, ::-1]
            else:
                rgb = frame
        else:
            frame16 = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono16")

            f = frame16.astype(np.float32)
            mn, mx = float(np.min(f)), float(np.max(f))
            if mx - mn < 1e-6:
                gray8 = np.zeros((frame16.shape[0], frame16.shape[1]), dtype=np.uint8)
            else:
                gray8 = ((f - mn) * (255.0 / (mx - mn))).clip(0, 255).astype(np.uint8)

            # resize without opencv if needed
            if gray8.shape[1] != self.w or gray8.shape[0] != self.h:
                ys = (np.linspace(0, gray8.shape[0] - 1, self.h)).astype(np.int32)
                xs = (np.linspace(0, gray8.shape[1] - 1, self.w)).astype(np.int32)
                gray8 = gray8[ys][:, xs]

            rgb = self.lut[gray8]

        # resize without opencv if needed
        if rgb.shape[1] != self.w or rgb.shape[0] != self.h:
            ys = (np.linspace(0, rgb.shape[0] - 1, self.h)).astype(np.int32)
            xs = (np.linspace(0, rgb.shape[1] - 1, self.w)).astype(np.int32)
            rgb = rgb[ys][:, xs]

        with self.latest_lock:
            self.latest_rgb = rgb

    def push_loop(self):
        frame_period = 1.0 / max(1.0, self.fps)
        pts = 0
        dur = int(frame_period * 1e9)

        while rclpy.ok():
            start = time.time()
            with self.latest_lock:
                frame = None if self.latest_rgb is None else self.latest_rgb.copy()

            if frame is not None:
                data = frame.tobytes()
                buf = Gst.Buffer.new_allocate(None, len(data), None)
                buf.fill(0, data)
                buf.pts = pts
                buf.duration = dur
                pts += dur
                self.appsrc.emit("push-buffer", buf)

            elapsed = time.time() - start
            time.sleep(max(0.0, frame_period - elapsed))

    def on_negotiation_needed(self, element):
        self.get_logger().info("WebRTC negotiation needed")
        promise = Gst.Promise.new_with_change_func(self.on_offer_created, None)
        element.emit("create-offer", None, promise)

    def on_offer_created(self, promise, _):
        promise.wait()
        reply = promise.get_reply()
        offer = reply.get_value("offer")
        self.webrtc.emit("set-local-description", offer, Gst.Promise.new())
        self._offer_sent = True
        self.get_logger().info("WebRTC offer created; sending to signaling")
        self.send_ws({"type": "offer", "sdp": {"type": "offer", "sdp": offer.sdp.as_text()}})

    def on_ice_candidate(self, element, mlineindex, candidate):
        self.get_logger().info(f"WebRTC local ICE: mline={mlineindex}")
        self.send_ws({"type": "ice", "candidate": {"sdpMLineIndex": mlineindex, "candidate": candidate}})

    def on_pad_added(self, element, pad):
        caps = pad.get_current_caps()
        if not caps:
            return

        s = caps.to_string()
        self.get_logger().info(f"WebRTC pad-added: {s}")

    def send_ws(self, msg):
        ws = self._ws
        if ws is None or self._ws_loop is None:
            self._pending_msgs.append(msg)
            return
        try:
            asyncio.run_coroutine_threadsafe(ws.send_str(json.dumps(msg)), self._ws_loop)
        except Exception:
            pass

    def run_signaling(self):
        async def loop():
            self._ws_loop = asyncio.get_running_loop()
            ws_url = self.signaling_url.replace("http://", "ws://").replace("https://", "wss://")
            async with aiohttp.ClientSession() as sess:
                async with sess.ws_connect(ws_url) as ws:
                    self._ws = ws
                    self.get_logger().info(f"Connected signaling: {ws_url}")
                    self._ws_ready.set()

                    # Flush any queued messages
                    if self._pending_msgs:
                        pending = list(self._pending_msgs)
                        self._pending_msgs.clear()
                        for m in pending:
                            try:
                                await ws.send_str(json.dumps(m))
                            except Exception:
                                pass

                    # If negotiation happened before WS was ready, trigger now
                    if not self._offer_sent:
                        self.on_negotiation_needed(self.webrtc)

                    async def offer_retry_loop():
                        while not self._answer_received:
                            await asyncio.sleep(3.0)
                            if not self._answer_received:
                                self.get_logger().info("WebRTC retrying offer")
                                self.on_negotiation_needed(self.webrtc)

                    asyncio.create_task(offer_retry_loop())

                    async for msg in ws:
                        if msg.type == aiohttp.WSMsgType.TEXT:
                            m = json.loads(msg.data)
                            if m.get("type") == "answer":
                                self.get_logger().info("WebRTC answer received")
                                self._answer_received = True
                                ok, sdpmsg = GstSdp.SDPMessage.new_from_text(m["sdp"]["sdp"])
                                if ok == GstSdp.SDPResult.OK:
                                    ans = GstWebRTC.WebRTCSessionDescription.new(
                                        GstWebRTC.WebRTCSDPType.ANSWER, sdpmsg
                                    )
                                    self.webrtc.emit("set-remote-description", ans, Gst.Promise.new())
                            elif m.get("type") == "ice":
                                c = m["candidate"]
                                self.get_logger().info("WebRTC remote ICE received")
                                self.webrtc.emit("add-ice-candidate", c["sdpMLineIndex"], c["candidate"])
        asyncio.run(loop())


def main():
    rclpy.init()
    node = WebRTCGateway()
    try:
        rclpy.spin(node)
    finally:
        try:
            node.pipe.set_state(Gst.State.NULL)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
