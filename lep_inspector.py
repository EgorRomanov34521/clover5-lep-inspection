#!/usr/bin/env python3
import os, json, math, time, threading
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from cv_bridge import CvBridge
from clover2_nav_msgs.srv import Navigate, Land, ArmDisarm
from clover2_nav_msgs.action import NavigateAsync
from rclpy.action import ActionClient
from clover2_fcu_bridge.navigation_task import NavigationTask
from mavros_msgs.srv import CommandBool

HTML_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "index.html")
def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

class LepInspectorNode(Node):
    def __init__(self):
        super().__init__("lep_inspector")
        self.bridge = CvBridge()
        self.pose = None
        self.fx, self.fy, self.cx, self.cy, self.cam_ok = 320.0, 320.0, 320.0, 240.0, False
        self.lock = threading.Lock()
        self.towers, self.published_keys = {}, set()
        self.mission_status, self.mission_abort, self.mission_thread = "IDLE", False, None
        self.create_subscription(Odometry, "/mavros/local_position/odom", self.pose_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/front_camera/camera/camera_info", self.cam_info_cb, 10)
        self.create_subscription(Image, "/front_camera/camera/image_raw", self.image_cb, qos_profile_sensor_data)
        self.insulators_pub = self.create_publisher(String, "/insulators", 10)
        self.nav_action = ActionClient(self, NavigateAsync, "/fcu_bridge/navigate_async")
        self.land_cli = self.create_client(Land, "/fcu_bridge/land")
        self.arm_cli = self.create_client(ArmDisarm, "/fcu_bridge/arm_disarm")
        self.mav_arm_cli = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.get_logger().info("LepInspectorNode запущена! Веб: http://192.168.161.128:8080")
    def pose_cb(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z, quat_to_yaw(msg.pose.pose.orientation))
    def cam_info_cb(self, msg):
        if not self.cam_ok and len(msg.k) >= 6 and msg.k[0] > 0:
            self.fx, self.cx, self.fy, self.cy, self.cam_ok = msg.k[0], msg.k[2], msg.k[4], msg.k[5], True
    def project_pixel_to_world(self, u, v, target_z):
        if self.pose is None: return None
        dx_p, dy_p, dz_p, yaw = self.pose
        cam_x, cam_y, cam_z = dx_p + 0.085 * math.cos(yaw), dy_p + 0.085 * math.sin(yaw), dz_p - 0.0085
        ray_y, ray_z = -(u - self.cx) / self.fx, -(v - self.cy) / self.fy
        if abs(ray_z) < 1e-3: return None
        dist_x = (target_z - cam_z) / ray_z
        if not (0.3 < dist_x <= 4.5): return None
        local_y = dist_x * ray_y
        return (cam_x + dist_x * math.cos(yaw) - local_y * math.sin(yaw), cam_y + dist_x * math.sin(yaw) + local_y * math.cos(yaw), dist_x)
    def image_cb(self, msg):
        if self.pose is None or self.pose[2] < 0.6: return
        try: frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception: return
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h_img, _ = frame.shape[:2]
        blue_cnts, _ = cv2.findContours(cv2.inRange(hsv, np.array([100,120,70]), np.array([135,255,255])), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        blue_points = []
        for c in blue_cnts:
            if 120 < cv2.contourArea(c) < 25000:
                M = cv2.moments(c)
                if M["m00"] > 0:
                    bu, bv = M["m10"]/M["m00"], M["m01"]/M["m00"]
                    if self.project_pixel_to_world(bu, bv, 0.60): blue_points.append((bu, bv))
        red_mask = cv2.bitwise_or(cv2.inRange(hsv, np.array([0,110,60]), np.array([10,255,255])), cv2.inRange(hsv, np.array([165,110,60]), np.array([180,255,255])))
        brown_mask = cv2.inRange(hsv, np.array([10,80,35]), np.array([26,255,190]))
        black_mask = cv2.inRange(hsv, np.array([0,0,0]), np.array([180,90,42]))
        detected_ins, kernel = [], np.ones((3,3), np.uint8)
        for cname, mask in [("red", red_mask), ("brown", brown_mask), ("black", black_mask)]:
            cnts, _ = cv2.findContours(cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                if not (60 < cv2.contourArea(c) < 9000): continue
                x, y, w, h = cv2.boundingRect(c)
                if not (0.9 <= h/float(max(w,1)) <= 2.6) or (y + h > h_img * 0.85): continue
                detected_ins.append((cname, x + w/2.0, y + h/2.0))
        if len(detected_ins) < 3: return
        detected_ins.sort(key=lambda it: it[1])
        clusters = []
        for it in detected_ins:
            if not clusters or abs(it[1] - clusters[-1][-1][1]) > 240: clusters.append([it])
            else: clusters[-1].append(it)
        for cl in clusters:
            if len(cl) < 3: continue
            cl_v = sorted(cl, key=lambda it: it[2])
            mid_v = (cl_v[0][2] + cl_v[-1][2]) / 2.0
            top_row = sorted([it for it in cl if it[2] <= mid_v], key=lambda it: it[1])
            bot_row = sorted([it for it in cl if it[2] > mid_v], key=lambda it: it[1])
            if len(top_row) != 2 or len(bot_row) != 2: continue
            wpts = [p for it in top_row if (p := self.project_pixel_to_world(it[1], it[2], 1.125))] + [p for it in bot_row if (p := self.project_pixel_to_world(it[1], it[2], 0.825))]
            if len(wpts) < 3: continue
            tx, ty, avg_d = float(np.mean([p[0] for p in wpts])), float(np.mean([p[1] for p in wpts])), float(np.mean([p[2] for p in wpts]))
            if not (0.7 <= avg_d <= 3.4): continue
            u_min, u_max, v_bot = min(it[1] for it in cl), max(it[1] for it in cl), max(it[2] for it in bot_row)
            is_front = any((u_min <= bu <= u_max) and (bv > v_bot - 15) for (bu, bv) in blue_points)
            numbered = {1: top_row[0], 2: top_row[1], 3: bot_row[0], 4: bot_row[1]} if is_front else {2: top_row[0], 1: top_row[1], 4: bot_row[0], 3: bot_row[1]}
            self.register_tower_observation(tx, ty, is_front, numbered)
    def register_tower_observation(self, tx, ty, is_front, numbered):
        smap = {"black": "исправен", "brown": "износ", "red": "дефект"}
        with self.lock:
            mid = next((tid for tid, td in self.towers.items() if math.hypot(td["x"]-tx, td["y"]-ty) < 0.85), None)
            if mid is None:
                mid = len(self.towers) + 1
                self.towers[mid] = {"tower_id": mid, "x": round(tx,3), "y": round(ty,3), "samples": 1, "front_seen": is_front, "insulators": {}}
            else:
                t = self.towers[mid]; n = t["samples"]
                t["x"], t["y"], t["samples"] = round((t["x"]*n+tx)/(n+1),3), round((t["y"]*n+ty)/(n+1),3), n+1
                if is_front: t["front_seen"] = True
            t = self.towers[mid]
            for num, item in numbered.items():
                cn, st = item[0], smap[item[0]]
                if num in t["insulators"] and t["insulators"][num]["front_verified"] and not is_front: continue
                t["insulators"][num] = {"tower_id": mid, "tower_x": t["x"], "tower_y": t["y"], "insulator_number": num, "color": cn, "state": st, "front_verified": is_front or t["insulators"].get(num,{}).get("front_verified", False)}
                if (mid, num, cn) not in self.published_keys:
                    self.published_keys.add((mid, num, cn))
                    msg = String(); msg.data = json.dumps(t["insulators"][num], ensure_ascii=False)
                    self.insulators_pub.publish(msg)
                    self.get_logger().info(f"[/insulators] Опора #{mid} ({t['x']}, {t['y']}) | №{num}: {cn} ({st})")
    def call_service_sync(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=2.0): return None
        fut = client.call_async(req); t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout: time.sleep(0.05)
        return fut.result() if fut.done() else None
    def navigate_wait(self, x, y, z, yaw=0.0, speed=0.8, tol=0.22, timeout=90.0):
        if self.mission_abort:
            return False

        self.get_logger().info(
            f"Навигация ACTION к ({x:.2f}, {y:.2f}, {z:.2f}), "
            f"скорость {speed:.2f}"
        )

        if not self.nav_action.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action /fcu_bridge/navigate_async недоступен")
            return False

        goal = NavigateAsync.Goal()
        goal.header.frame_id = "odom"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.speed = float(speed)

        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = float(z)

        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw

        task = NavigationTask(self, self.nav_action, goal)
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline and not self.mission_abort:
            try:
                task.wait(timeout=0.25)
                self.get_logger().info(
                    f"Точка достигнута: ({x:.2f}, {y:.2f}, {z:.2f})"
                )
                return True
            except Exception as e:
                if type(e).__name__ == "NavigationTimeoutError":
                    continue

                self.get_logger().error(f"Ошибка навигации: {e}")
                return False

        self.get_logger().warning("Отменяю незавершённую навигацию")
        task.cancel()

        try:
            task.wait(timeout=5.0)
        except Exception:
            pass

        if self.mission_abort:
            self.get_logger().warning("Навигация остановлена по запросу")
        else:
            self.get_logger().error("Тайм-аут навигации")

        return False

    def start_mission(self):
        if self.mission_thread and self.mission_thread.is_alive(): return
        self.mission_abort = False
        self.mission_thread = threading.Thread(target=self._run_mission, daemon=True)
        self.mission_thread.start()
    def _run_mission(self):
        self.mission_status = "RUNNING"

        def go(x, y, z, yaw=0.0, speed=0.6, tol=0.25):
            if self.mission_abort:
                return False
            return self.navigate_wait(
                x, y, z, yaw=yaw, speed=speed, tol=tol
            )

        def abort_mission(reason):
            self.get_logger().error(reason)
            if not self.mission_abort:
                self.stop_and_land()
                if self.mission_status != "LANDING_FAILED":
                    self.mission_status = "ABORTED"

        try:
            with open("ground_truth.json", "r") as f:
                data = json.load(f)

            towers = sorted(
                data["towers"],
                key=lambda t: t["tower_id"]
            )
            if len(towers) != 3:
                raise ValueError(
                    f"Ожидалось 3 опоры, найдено {len(towers)}"
                )

            route = []
            for tower in towers:
                x, y = map(float, tower["base_xy"])
                front_yaw = float(tower["front_yaw_rad"])

                # Подлёт со стороны синей пластины.
                wx = x + 1.5 * math.cos(front_yaw)
                wy = y + 1.5 * math.sin(front_yaw)

                # Gazebo World -> odom.
                ox = wy - 1.0
                oy = 1.0 - wx
                oyaw = front_yaw + math.pi / 2

                route.append((
                    int(tower["tower_id"]), ox, oy, oyaw
                ))

        except Exception as e:
            abort_mission(f"Не удалось построить маршрут: {e}")
            return

        # Взлёт над точкой старта.
        if not go(0.0, 0.0, 1.35, speed=0.5):
            abort_mission("Не удалось достичь стартовой высоты")
            return

        # Последовательный осмотр трёх опор.
        for tower_id, x, y, yaw in route:
            self.get_logger().info(
                f"Осмотр опоры {tower_id}: "
                f"odom=({x:.2f}, {y:.2f}), yaw={yaw:.2f}"
            )

            if not go(x, y, 1.25, yaw=yaw, speed=0.5):
                abort_mission(
                    f"Не удалось подлететь к опоре {tower_id}"
                )
                return

            # Даём камере время обнаружить изоляторы.
            self.get_logger().info(
                f"Сбор наблюдений опоры {tower_id}"
            )
            for _ in range(60):
                if self.mission_abort:
                    return
                time.sleep(0.1)

        if self.mission_abort:
            return

        # Возвращение к точке запуска.
        if not go(0.0, 0.0, 1.35, speed=0.5):
            abort_mission("Не удалось вернуться к точке старта")
            return

        self.get_logger().info(
            "Осмотр всех опор завершён, начинаю посадку"
        )
        self.stop_and_land()

    def stop_and_land(self):
        self.mission_abort = True
        self.mission_status = "LANDING"
        response = self.call_service_sync(self.land_cli, Land.Request())

        if response is None:
            self.get_logger().error("Посадка: нет ответа сервиса")
            self.mission_status = "LANDING_FAILED"
            return False

        if not response.success:
            self.get_logger().error(
                f"Команда посадки отклонена: {response.message}"
            )
            self.mission_status = "LANDING_FAILED"
            return False

        self.get_logger().info("Команда посадки принята")
        return True

    def kill_switch(self):
        self.mission_abort, self.mission_status = True, "KILLED"
        r1 = ArmDisarm.Request(); r1.arm = False; self.call_service_sync(self.arm_cli, r1, 1.5)
        r2 = CommandBool.Request(); r2.value = False; self.call_service_sync(self.mav_arm_cli, r2, 1.5)
    def get_web_state(self):
        with self.lock:
            tlist = sorted(self.towers.values(), key=lambda t: t["tower_id"])
            ilist = [t["insulators"][n] for t in tlist for n in sorted(t["insulators"].keys())]
            return {"status": self.mission_status, "drone": list(self.pose) if self.pose else None, "towers": tlist, "insulators": ilist}

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer): daemon_threads = True
def make_handler(ros_node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args): pass
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.end_headers()
                with open(HTML_PATH, "rb") as f: self.wfile.write(f.read())
            elif self.path == "/api/state":
                self.send_response(200); self.send_header("Content-Type", "application/json; charset=utf-8"); self.end_headers()
                self.wfile.write(json.dumps(ros_node.get_web_state(), ensure_ascii=False).encode("utf-8"))
            else: self.send_response(404); self.end_headers()
        def do_POST(self):
            if self.path == "/api/start": ros_node.start_mission()
            elif self.path == "/api/stop": ros_node.stop_and_land()
            elif self.path == "/api/kill": ros_node.kill_switch()
            self.send_response(200); self.send_header("Content-Type", "application/json"); self.end_headers(); self.wfile.write(b'{"ok":true}')
    return Handler

def main():
    rclpy.init(); node = LepInspectorNode()
    srv = ThreadedHTTPServer(("0.0.0.0", 8080), make_handler(node))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: srv.shutdown(); node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__": main()
