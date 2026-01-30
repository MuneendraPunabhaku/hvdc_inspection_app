#!/usr/bin/env python3
import time
import traceback
from typing import Optional

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_srvs.srv import Trigger
from cv_bridge import CvBridge

try:
    import PySpin
except Exception:
    PySpin = None


class FlirGigENode(Node):
    """
    FLIR GigE -> ROS2 Image publisher (Mono16 raw).
    Uses raw buffer publish (no Convert) to avoid PySpin API differences.
    """

    def __init__(self):
        super().__init__('hvdc_flir_gige')

        self.declare_parameter('frame_id', 'thermal_frame')
        self.declare_parameter('topic', '/thermal/image_raw')
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('reconnect_sec', 3.0)
        self.declare_parameter('packet_size', 1500)
        self.declare_parameter('packet_delay_us', 1000)
        self.declare_parameter('buffer_count', 64)

        self.frame_id = self.get_parameter('frame_id').value
        self.topic = self.get_parameter('topic').value
        self.fps = float(self.get_parameter('fps').value)
        self.reconnect_sec = float(self.get_parameter('reconnect_sec').value)
        self.packet_size = int(self.get_parameter('packet_size').value)
        self.packet_delay_us = int(self.get_parameter('packet_delay_us').value)
        self.buffer_count = int(self.get_parameter('buffer_count').value)

        self.bridge = CvBridge()
        self.pub_img = self.create_publisher(Image, self.topic, 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, '/health/diagnostics', 10)
        self.create_service(Trigger, '/camera/reconnect', self.on_reconnect)

        self.system: Optional['PySpin.System'] = None
        self.cam_list = None
        self.cam = None
        self.nodemap = None

        self.connected = False
        self.force_reconnect = False
        self.frames = 0
        self.drops = 0
        self.incomplete = 0
        self.last_frame_time = 0.0
        self.last_diag_time = 0.0
        self.last_warn_time = 0.0

        if PySpin is None:
            self.get_logger().error("PySpin not available.")
        else:
            self.get_logger().info("PySpin imported OK.")

        self.timer = self.create_timer(0.0, self.loop)

    def on_reconnect(self, req, resp):
        self.force_reconnect = True
        resp.success = True
        resp.message = "Reconnect scheduled"
        return resp

    def diag(self, level, message, extra=None):
        da = DiagnosticArray()
        da.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = "hvdc_camera_flir"
        st.hardware_id = "flir_gige"
        st.level = level
        st.message = message

        vals = [
            KeyValue(key="connected", value=str(self.connected)),
            KeyValue(key="frames", value=str(self.frames)),
            KeyValue(key="drops", value=str(self.drops)),
            KeyValue(key="incomplete", value=str(self.incomplete)),
            KeyValue(key="topic", value=str(self.topic)),
            KeyValue(key="fps_target", value=str(self.fps)),
            KeyValue(key="packet_size", value=str(self.packet_size)),
            KeyValue(key="packet_delay_us", value=str(self.packet_delay_us)),
            KeyValue(key="buffer_count", value=str(self.buffer_count)),
        ]
        if extra:
            for k, v in extra.items():
                vals.append(KeyValue(key=str(k), value=str(v)))
        st.values = vals
        da.status.append(st)
        self.pub_diag.publish(da)

    def close_camera_only(self):
        try:
            if self.cam is not None:
                try:
                    self.cam.EndAcquisition()
                except Exception:
                    pass
                try:
                    self.cam.DeInit()
                except Exception:
                    pass
        finally:
            self.cam = None
            self.nodemap = None
            self.connected = False

    def shutdown_spinnaker(self):
        self.close_camera_only()
        try:
            if self.cam_list is not None:
                try:
                    self.cam_list.Clear()
                except Exception:
                    pass
        finally:
            self.cam_list = None
        try:
            if self.system is not None:
                try:
                    self.system.ReleaseInstance()
                except Exception:
                    pass
        finally:
            self.system = None

    def init_camera(self) -> bool:
        if PySpin is None:
            return False

        self.close_camera_only()

        try:
            if self.system is None:
                self.system = PySpin.System.GetInstance()

            self.cam_list = self.system.GetCameras()
            n = self.cam_list.GetSize()
            if n == 0:
                self.diag(DiagnosticStatus.ERROR, "No FLIR camera detected")
                return False

            self.cam = self.cam_list.GetByIndex(0)
            self.cam.Init()
            self.nodemap = self.cam.GetNodeMap()

            # AcquisitionMode = Continuous
            acq = PySpin.CEnumerationPtr(self.nodemap.GetNode("AcquisitionMode"))
            if PySpin.IsAvailable(acq) and PySpin.IsWritable(acq):
                cont = acq.GetEntryByName("Continuous")
                acq.SetIntValue(cont.GetValue())

            # PixelFormat = Mono16
            pf = PySpin.CEnumerationPtr(self.nodemap.GetNode("PixelFormat"))
            if PySpin.IsAvailable(pf) and PySpin.IsWritable(pf):
                mono16 = pf.GetEntryByName("Mono16")
                if PySpin.IsAvailable(mono16) and PySpin.IsReadable(mono16):
                    pf.SetIntValue(mono16.GetValue())

            # GigE tuning
            try:
                for node_name in ("GevSCPSPacketSize", "StreamPacketSize"):
                    nint = PySpin.CIntegerPtr(self.nodemap.GetNode(node_name))
                    if PySpin.IsAvailable(nint) and PySpin.IsWritable(nint):
                        mn, mx = nint.GetMin(), nint.GetMax()
                        nint.SetValue(max(mn, min(mx, self.packet_size)))

                pd = PySpin.CIntegerPtr(self.nodemap.GetNode("GevSCPD"))
                if PySpin.IsAvailable(pd) and PySpin.IsWritable(pd):
                    mn, mx = pd.GetMin(), pd.GetMax()
                    pd.SetValue(max(mn, min(mx, self.packet_delay_us)))

                sbs = PySpin.CEnumerationPtr(self.nodemap.GetNode("StreamBufferHandlingMode"))
                if PySpin.IsAvailable(sbs) and PySpin.IsWritable(sbs):
                    newest = sbs.GetEntryByName("NewestOnly")
                    if PySpin.IsAvailable(newest) and PySpin.IsReadable(newest):
                        sbs.SetIntValue(newest.GetValue())

                sbc = PySpin.CIntegerPtr(self.nodemap.GetNode("StreamBufferCountManual"))
                if PySpin.IsAvailable(sbc) and PySpin.IsWritable(sbc):
                    mn, mx = sbc.GetMin(), sbc.GetMax()
                    sbc.SetValue(max(mn, min(mx, self.buffer_count)))
            except Exception as e:
                self.get_logger().warn(f"GigE tuning skipped/failed: {e}")

            self.cam.BeginAcquisition()
            self.connected = True
            self.last_frame_time = time.time()
            self.diag(DiagnosticStatus.OK, "Camera connected & acquisition started", {"cameras_found": n})
            return True

        except Exception as e:
            self.diag(DiagnosticStatus.ERROR, f"Init failed: {e}")
            self.close_camera_only()
            return False

    def grab_and_publish(self) -> bool:
        img = None
        try:
            img = self.cam.GetNextImage(2000)
            if img.IsIncomplete():
                self.incomplete += 1
                return False

            import numpy as np
            w, h = img.GetWidth(), img.GetHeight()

            # Raw Mono16 buffer publish (no Convert)
            buf = img.GetData()
            frame = np.frombuffer(buf, dtype=np.uint16).reshape(h, w)

            msg = self.bridge.cv2_to_imgmsg(frame, encoding="mono16")
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            self.pub_img.publish(msg)

            self.frames += 1
            self.last_frame_time = time.time()
            return True

        except Exception as e:
            self.drops += 1
            now = time.time()
            if now - self.last_warn_time > 1.0:
                self.get_logger().warn(f"Grab/publish failed: {e}")
                self.last_warn_time = now
            return False

        finally:
            try:
                if img is not None:
                    img.Release()
            except Exception:
                pass

    def loop(self):
        now = time.time()

        if now - self.last_diag_time > 1.0:
            lvl = DiagnosticStatus.OK if self.connected else DiagnosticStatus.WARN
            self.diag(lvl, "Running" if self.connected else "Disconnected")
            self.last_diag_time = now

        if (not self.connected) or self.force_reconnect:
            self.force_reconnect = False
            if not self.init_camera():
                time.sleep(self.reconnect_sec)
            return

        if now - self.last_frame_time > 3.0:
            self.diag(DiagnosticStatus.WARN, "Watchdog: stalled, reconnecting")
            self.connected = False
            time.sleep(0.2)
            return

        self.grab_and_publish()

        if self.fps > 0:
            time.sleep(max(0.0, (1.0 / self.fps) * 0.8))


def main():
    rclpy.init()
    node = FlirGigENode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        node.get_logger().error(traceback.format_exc())
    finally:
        try:
            node.shutdown_spinnaker()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
