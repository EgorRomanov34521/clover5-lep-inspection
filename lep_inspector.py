#!/usr/bin/env python3
import os, json, math, time, threading, re
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import String
from cv_bridge import CvBridge
from clover2_nav_msgs.srv import Land, ArmDisarm
from clover2_nav_msgs.action import NavigateAsync
from rclpy.action import ActionClient
from clover2_fcu_bridge.navigation_task import NavigationTask
from mavros_msgs.srv import CommandBool
from tf2_ros import StaticTransformBroadcaster

WS = os.path.expanduser("~/clover2-dev")
HTML_PATH = os.path.join(WS, "index.html")
WORLD_PATH = f"{WS}/src/clover2-sim/clover2_gz_sim/worlds/clover2_aruco.sdf"
SDF_PATH = "/tmp/clover2_gz_models/klever5.sdf"
MAP_TF = f"{WS}/map_transform.json"

def quat_yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def yaw_quat(y): return (0.0, 0.0, math.sin(y/2), math.cos(y/2))
def load_map_tf():
    try:
        d = json.load(open(MAP_TF)); return np.array(d["M"]), np.array(d["t"])
    except Exception: return np.eye(2), np.zeros(2)
def w2m(p):
    M, t = load_map_tf(); return (M @ np.array(p[:2]) + t).tolist()

def front_cam_mount():
    try:
        s = open(SDF_PATH).read()
        m = re.search(r'<link name="(front_camera[^"]*)">.*?<pose>([^<]+)</pose>', s, re.S)
        if m:
            v = [float(x) for x in m.group(2).split()]
            return m.group(1), v[:3], v[3:6]
    except Exception: pass
    return "front_camera_body_link", [0.085, 0.0, -0.0085], [0.0, 0.0, 0.0]

def wires_from_world():
    out = []
    try:
        s = open(WORLD_PATH).read()
        for m in re.finditer(r'<model name="(w_\d+_\d+)">.*?<pose>([^<]+)</pose>.*?<length>([^<]+)</length>', s, re.S):
            v = [float(x) for x in m.group(2).split()]; L = float(m.group(3))
            roll, pitch, yaw = v[3], v[4], v[5]
            cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
            Rz = np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]]); Ry = np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]); Rx = np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
            d = Rz @ Ry @ Rx @ np.array([0,0,L/2])
            p1 = np.array(v[:3]) - d; p2 = np.array(v[:3]) + d
            a, b = w2m(p1), w2m(p2); out.append([a[0], a[1], b[0], b[1]])
    except Exception: pass
    return out

class LepInspectorNode(Node):
    def __init__(self):
        super().__init__("lep_inspector")
        self.bridge = CvBridge(); self.lock = threading.Lock()
        self.pose = None; self.cam_ok = False
        self.fx = self.fy = 320.0; self.cx, self.cy = 320.0, 240.0
        self.towers = {}; self.records = {}
        self.mission_status = "IDLE"; self.mission_abort = False; self.mission_thread = None
        self.create_subscription(PoseStamped, "/aruco_tracker/pose", self.pose_cb, 10)
        self.create_subscription(CameraInfo, "/front_camera/camera/camera_info", self.info_cb, 10)
        self.create_subscription(Image, "/front_camera/camera/image_raw", self.image_cb, qos_profile_sensor_data)
        self.create_subscription(String, "/insulators", self.ins_cb, 10)
        self.pub = self.create_publisher(String, "/insulators", 10)
        self.sp_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.nav = ActionClient(self, NavigateAsync, "/fcu_bridge/navigate_async")
        self.land_cli = self.create_client(Land, "/fcu_bridge/land")
        self.arm_cli = self.create_client(ArmDisarm, "/fcu_bridge/arm_disarm")
        self.mav_arm = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.tf_br = StaticTransformBroadcaster(self)
        name, xyz, rpy = front_cam_mount()
        t1 = TransformStamped(); t1.header.stamp = self.get_clock().now().to_msg()
        t1.header.frame_id = "base_link"; t1.child_frame_id = name
        t1.transform.translation.x, t1.transform.translation.y, t1.transform.translation.z = xyz
        q = self.rpy_quat(rpy); t1.transform.rotation.x, t1.transform.rotation.y, t1.transform.rotation.z, t1.transform.rotation.w = q
        t2 = TransformStamped(); t2.header.stamp = t1.header.stamp
        t2.header.frame_id = name; t2.child_frame_id = "front_camera_link"
        t2.transform.rotation.x, t2.transform.rotation.y, t2.transform.rotation.z, t2.transform.rotation.w = 0.5, -0.5, 0.5, -0.5
        self.tf_br.sendTransform([t1, t2])
        self.get_logger().info("LepInspector v2: map-frame, без GT. Веб :8080")
    def rpy_quat(self, r):
        cr, sr, cp, sp, cy, sy = math.cos(r[0]/2), math.sin(r[0]/2), math.cos(r[1]/2), math.sin(r[1]/2), math.cos(r[2]/2), math.sin(r[2]/2)
        return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)
    def pose_cb(self, m):
        p = m.pose.position
        self.pose = (p.x, p.y, p.z, quat_yaw(m.pose.orientation))
    def info_cb(self, m):
        if not self.cam_ok and m.k[0] > 0:
            self.fx, self.cx, self.fy, self.cy, self.cam_ok = m.k[0], m.k[2], m.k[4], m.k[5], True
    def project(self, u, v, tz):
        if self.pose is None: return None
        dx, dy, dz, yaw = self.pose
        cx_, cy_, cz_ = dx+0.085*math.cos(yaw), dy+0.085*math.sin(yaw), dz-0.0085
        ry, rz = -(u-self.cx)/self.fx, -(v-self.cy)/self.fy
        if abs(rz) < 1e-3: return None
        d = (tz-cz_)/rz
        if not (0.3 < d <= 4.5): return None
        ly = d*ry
        return (cx_+d*math.cos(yaw)-ly*math.sin(yaw), cy_+d*math.sin(yaw)+ly*math.cos(yaw), d)
    def image_cb(self, msg):
        if self.pose is None or self.pose[2] < 0.6: return
        try: fr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception: return
        hsv = cv2.cvtColor(fr, cv2.COLOR_BGR2HSV); H, _ = fr.shape[:2]
        blue = []
        for c in cv2.findContours(cv2.inRange(hsv, np.array([100,120,70]), np.array([135,255,255])), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            if 120 < cv2.contourArea(c) < 25000:
                M = cv2.moments(c)
                if M["m00"] > 0:
                    bu, bv = M["m10"]/M["m00"], M["m01"]/M["m00"]
                    if self.project(bu, bv, 0.60): blue.append((bu, bv))
        masks = [("red", cv2.bitwise_or(cv2.inRange(hsv, np.array([0,110,60]), np.array([10,255,255])), cv2.inRange(hsv, np.array([165,110,60]), np.array([180,255,255])))),
                 ("brown", cv2.inRange(hsv, np.array([10,80,35]), np.array([26,255,190]))),
                 ("black", cv2.inRange(hsv, np.array([0,0,0]), np.array([180,90,42])))]
        det = []; k = np.ones((3,3), np.uint8)
        for cn, mk in masks:
            for c in cv2.findContours(cv2.morphologyEx(mk, cv2.MORPH_OPEN, k), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
                if not (60 < cv2.contourArea(c) < 9000): continue
                x, y, w, h = cv2.boundingRect(c)
                if not (0.9 <= h/max(w,1) <= 2.6) or (y+h > H*0.85): continue
                det.append((cn, x+w/2, y+h/2))
        if len(det) < 3: return
        det.sort(key=lambda i: i[1]); clusters = []
        for it in det:
            if not clusters or abs(it[1]-clusters[-1][-1][1]) > 240: clusters.append([it])
            else: clusters[-1].append(it)
        for cl in clusters:
            if len(cl) < 3: continue
            cv_ = sorted(cl, key=lambda i: i[2]); mid = (cv_[0][2]+cv_[-1][2])/2
            top = sorted([i for i in cl if i[2] <= mid], key=lambda i: i[1])
            bot = sorted([i for i in cl if i[2] > mid], key=lambda i: i[1])
            if len(top) != 2 or len(bot) != 2: continue
            wp = [p for i in top if (p := self.project(i[1], i[2], 1.125))] + [p for i in bot if (p := self.project(i[1], i[2], 0.825))]
            if len(wp) < 3: continue
            tx, ty, ad = float(np.mean([p[0] for p in wp])), float(np.mean([p[1] for p in wp])), float(np.mean([p[2] for p in wp]))
            if not (0.7 <= ad <= 3.4): continue
            umin, umax, vbot = min(i[1] for i in cl), max(i[1] for i in cl), max(i[2] for i in bot)
            front = any(umin <= bu <= umax and bv > vbot-15 for bu, bv in blue)
            if front: num = {1: top[1], 2: top[0], 3: bot[1], 4: bot[0]}
            else:     num = {1: top[0], 2: top[1], 3: bot[0], 4: bot[1]}
            self.register(tx, ty, front, num)
    def register(self, tx, ty, front, num):
        smap = {"black": "исправен", "brown": "износ", "red": "дефект"}
        with self.lock:
            mid = next((i for i, t in self.towers.items() if math.hypot(t["x"]-tx, t["y"]-ty) < 0.85), None)
            if mid is None:
                mid = len(self.towers)+1
                self.towers[mid] = {"x": tx, "y": ty, "n": 1, "front": front, "ins": {}}
            else:
                t = self.towers[mid]; n = t["n"]
                t["x"], t["y"], t["n"] = (t["x"]*n+tx)/(n+1), (t["y"]*n+ty)/(n+1), n+1
                if front: t["front"] = True
            t = self.towers[mid]
            for n_, it in num.items():
                old = t["ins"].get(n_, {})
                if old.get("fv") and not front: continue
                t["ins"][n_] = {"color": it[0], "state": smap[it[0]], "fv": front or old.get("fv", False)}
            for n_, iv in t["ins"].items():
                rec = {"tower_id": mid, "tower_x": round(t["x"],3), "tower_y": round(t["y"],3),
                       "insulator_number": n_, "color": iv["color"], "state": iv["state"]}
                key = (mid, n_)
                if self.records.get(key) != rec:
                    self.records[key] = rec
                    m = String(); m.data = json.dumps(rec, ensure_ascii=False); self.pub.publish(m)
    def ins_cb(self, m):
        pass
    def blind_takeoff(self):
        m = PoseStamped(); m.header.frame_id = "local"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.0, 0.0, 1.6
        m.pose.orientation.w = 1.0
        t0 = time.time()
        while time.time() - t0 < 2.0:
            m.header.stamp = self.get_clock().now().to_msg()
            self.sp_pub.publish(m); time.sleep(0.04)
        r = CommandBool.Request(); r.value = True; self.call_sync(self.mav_arm, r, 3.0)
        t0 = time.time()
        while time.time() - t0 < 5.0 and not self.mission_abort:
            m.header.stamp = self.get_clock().now().to_msg()
            self.sp_pub.publish(m); time.sleep(0.04)
    def call_sync(self, cli, req, to=5.0):
        if not cli.wait_for_service(timeout_sec=2.0): return None
        f = cli.call_async(req); t0 = time.time()
        while not f.done() and time.time()-t0 < to: time.sleep(0.05)
        return f.result() if f.done() else None
    def go(self, x, y, z, yaw=0.0, speed=0.5, timeout=90.0):
        if self.mission_abort: return False
        if not self.nav.wait_for_server(timeout_sec=5.0): return False
        g = NavigateAsync.Goal(); g.header.frame_id = "map"; g.header.stamp = self.get_clock().now().to_msg()
        g.speed = float(speed); g.pose.position.x, g.pose.position.y, g.pose.position.z = float(x), float(y), float(z)
        qx, qy, qz, qw = yaw_quat(yaw)
        g.pose.orientation.x, g.pose.orientation.y, g.pose.orientation.z, g.pose.orientation.w = qx, qy, qz, qw
        task = NavigationTask(self, self.nav, g); dl = time.monotonic()+timeout
        while time.monotonic() < dl and not self.mission_abort:
            try:
                task.wait(timeout=0.25); return True
            except Exception as e:
                if type(e).__name__ == "NavigationTimeoutError": continue
                return False
        task.cancel()
        try: task.wait(timeout=5.0)
        except Exception: pass
        return False
    def start_mission(self):
        if self.mission_thread and self.mission_thread.is_alive(): return
        self.mission_abort = False
        self.mission_thread = threading.Thread(target=self._run, daemon=True); self.mission_thread.start()
    def _run(self):
        self.mission_status = "RUNNING"
        try:
            self.blind_takeoff()
            for _ in range(100):
                if self.pose is not None: break
                time.sleep(0.1)
            if self.pose is None: raise RuntimeError("нет позы в map после взлёта")
            sx, sy = self.pose[0], self.pose[1]
            found = 0
            for sweep in range(2):
                if found >= 3 or self.mission_abort: break
                for step in range(8):
                    if found >= 3 or self.mission_abort: break
                    yaw = step*math.pi/4
                    px, py = self.pose[0], self.pose[1]
                    if not self.go(px, py, 1.25, yaw=yaw): break
                    time.sleep(1.5)
                    with self.lock:
                        new = [i for i, t in self.towers.items() if t["n"] >= 1 and not t.get("visited")]
                    for tid in new:
                        t = self.towers[tid]; t["visited"] = True; found += 1
                        dx, dy = t["x"]-self.pose[0], t["y"]-self.pose[1]
                        L = max(math.hypot(dx, dy), 1e-3); ux, uy = dx/L, dy/L
                        ax, ay = t["x"]-1.6*ux, t["y"]-1.6*uy
                        ya = math.atan2(t["y"]-ay, t["x"]-ax)
                        if not self.go(ax, ay, 1.25, yaw=ya): break
                        for _ in range(40):
                            if self.mission_abort: break
                            time.sleep(0.1)
                        bx, by = t["x"]+1.6*ux, t["y"]+1.6*uy
                        if not self.go(bx, by, 1.25, yaw=ya+math.pi): break
                        for _ in range(40):
                            if self.mission_abort: break
                            time.sleep(0.1)
            if self.mission_abort: return
            if not self.go(sx, sy, 1.35): raise RuntimeError("возврат")
            self.stop_and_land()
        except Exception as e:
            self.get_logger().error(f"Миссия: {e}")
            if not self.mission_abort: self.stop_and_land()
            if self.mission_status != "LANDING_FAILED": self.mission_status = "ABORTED"
    def stop_and_land(self):
        self.mission_abort = True; self.mission_status = "LANDING"
        r = self.call_sync(self.land_cli, Land.Request())
        if r is None or not r.success:
            self.mission_status = "LANDING_FAILED"; return False
        self.mission_status = "LANDED"; return True
    def kill_switch(self):
        self.mission_abort = True; self.mission_status = "KILLED"
        a = ArmDisarm.Request(); a.arm = False; self.call_sync(self.arm_cli, a, 1.5)
        b = CommandBool.Request(); b.value = False; self.call_sync(self.mav_arm, b, 1.5)
    def web_state(self):
        with self.lock:
            tl = [{"tower_id": i, "x": round(t["x"],3), "y": round(t["y"],3),
                   "insulators": {n: {"color": v["color"], "state": v["state"]} for n, v in t["ins"].items()}}
                  for i, t in sorted(self.towers.items())]
        return {"status": self.mission_status, "drone": list(self.pose) if self.pose else None,
                "towers": tl, "insulators": list(self.records.values()), "wires": wires_from_world()}

class Srv(ThreadingMixIn, HTTPServer): daemon_threads = True
def handler(node):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.end_headers()
                self.wfile.write(open(HTML_PATH, "rb").read())
            elif self.path == "/api/state":
                self.send_response(200); self.send_header("Content-Type", "application/json"); self.end_headers()
                self.wfile.write(json.dumps(node.web_state(), ensure_ascii=False).encode())
            else: self.send_response(404); self.end_headers()
        def do_POST(self):
            if self.path == "/api/start": node.start_mission()
            elif self.path == "/api/stop": node.stop_and_land()
            elif self.path == "/api/kill": node.kill_switch()
            self.send_response(200); self.send_header("Content-Type", "application/json"); self.end_headers(); self.wfile.write(b'{"ok":true}')
    return H
def main():
    rclpy.init(); n = LepInspectorNode()
    s = Srv(("0.0.0.0", 8080), handler(n)); threading.Thread(target=s.serve_forever, daemon=True).start()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: s.shutdown(); n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__": main()
