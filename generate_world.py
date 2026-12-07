#!/usr/bin/env python3
import os, json, math, random, numpy as np, cv2

WS = os.path.expanduser("~/clover2-dev")
SIM_PKG = f"{WS}/src/clover2-sim/clover2_gz_sim"
MAP_PKG = f"{WS}/src/clover2/clover2_loc/clover2_map"
PLANE_DIR = f"{SIM_PKG}/models/aruco_plane"
WORLD_PATH = f"{SIM_PKG}/worlds/clover2_aruco.sdf"
YAML_PATH = f"{MAP_PKG}/map/simulation.yaml"
GT_PATH = f"{WS}/ground_truth.json"

GRID_N, STEP, M_SIZE = 12, 1.0, 0.36
P_SIZE, P_OFF = GRID_N * STEP, -STEP / 2.0
P_CENTER = (GRID_N - 1) * STEP / 2.0

def gen_aruco():
    px = 200
    img = np.ones((int(P_SIZE*px), int(P_SIZE*px)), dtype=np.uint8) * 255
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
    mpx = int(M_SIZE * px)
    lines = ["name: simulation", "frame_id: map", "dict: 4X4_1000", f"default_size: {M_SIZE}", "markers:"]
    mid = 0
    for ix in range(GRID_N):
        for iy in range(GRID_N):
            x, y = ix * STEP, iy * STEP
            m = cv2.rotate(cv2.aruco.drawMarker(d, mid, mpx), cv2.ROTATE_90_COUNTERCLOCKWISE)
            cx, cy = int((x - P_OFF) * px), int((P_SIZE - (y - P_OFF)) * px)
            img[cy - mpx//2 : cy - mpx//2 + mpx, cx - mpx//2 : cx - mpx//2 + mpx] = m
            lines += [f"  - id: {mid}", "    pose:", f"      x: {x}", f"      y: {y}", "      rot:", "        yaw: 1.5707963267948963", f"    frame_id: map_aruco_{mid}"]
            mid += 1
    cv2.imwrite(f"{PLANE_DIR}/aruco_grid.png", img)
    open(YAML_PATH, "w").write("\n".join(lines) + "\n")
    open(f"{PLANE_DIR}/model.sdf", "w").write(f'''<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9"><model name="aruco_plane"><static>true</static><link name="link">
<visual name="aruco_box"><geometry><box><size>{P_SIZE} {P_SIZE} 0.05</size></box></geometry>
<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>model://aruco_plane/aruco_grid.png</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr></material>
</visual></link></model></sdf>''')

def box(n, sz, pose, c):
    return f'<visual name="{n}_v"><pose>{pose}</pose><geometry><box><size>{sz[0]} {sz[1]} {sz[2]}</size></box></geometry><material><ambient>{c[0]} {c[1]} {c[2]} 1</ambient><diffuse>{c[0]} {c[1]} {c[2]} 1</diffuse></material></visual><collision name="{n}_c"><pose>{pose}</pose><geometry><box><size>{sz[0]} {sz[1]} {sz[2]}</size></box></geometry></collision>'

def tower(name, x, y, yaw, cols):
    st, dk, bl, gr = (0.55,0.58,0.62), (0.35,0.38,0.42), (0.05,0.3,0.95), (0.45,0.45,0.48)
    cmap = {"black":("исправен",(0.08,0.08,0.08)), "brown":("износ",(0.45,0.22,0.08)), "red":("дефект",(0.85,0.1,0.1))}
    p = [box(f"pl_{i}_{j}", (0.12,0.12,0.02), f"{i} {j} 0.01 0 0 0", dk) for i in (-0.28,0.28) for j in (-0.28,0.28)]
    tilt, llen = math.atan2(0.19, 1.5), math.hypot(1.5, 0.19*math.sqrt(2))
    for i, (sx, sy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):
        p.append(box(f"leg_{i}", (0.03,0.03,llen), f"{sx*0.185:.4f} {sy*0.185:.4f} 0.75 {sy*tilt:.4f} {-sx*tilt:.4f} 0", st))
    for z in (0.3, 0.6, 0.9, 1.2, 1.48):
        w = 0.56 - 0.38*(z/1.5)
        p += [box(f"r1_{z}",(w,0.02,0.02),f"0 {w/2:.4f} {z} 0 0 0",st), box(f"r2_{z}",(w,0.02,0.02),f"0 {-w/2:.4f} {z} 0 0 0",st),
              box(f"r3_{z}",(0.02,w,0.02),f"{w/2:.4f} 0 {z} 0 0 0",st), box(f"r4_{z}",(0.02,w,0.02),f"{-w/2:.4f} 0 {z} 0 0 0",st)]
    for zt in (1.2, 0.9):
        p.append(box(f"tr_{zt}", (0.04,1.2,0.03), f"0 0 {zt} 0 0 0", st))
        for s, sgn in (("L",1),("R",-1)):
            p.append(box(f"br_{zt}_{s}", (0.02,0.42,0.02), f"0 {sgn*0.28:.3f} {zt-0.09:.3f} {sgn*0.42:.3f} 0 0", st))
    px = (0.56 - 0.38*0.4)/2 + 0.015
    p += [box("sb",(0.012,0.2,0.2),f"{px:.4f} 0 0.6 0 0 0",gr), box("sf",(0.004,0.196,0.196),f"{px+0.007:.4f} 0 0.6 0 0 0",bl)]
    tips, gt, cy, sy = {}, [], math.cos(yaw), math.sin(yaw)
    for idx, lx, ly, lz in [(1,0,0.55,1.125),(2,0,-0.55,1.125),(3,0,0.55,0.825),(4,0,-0.55,0.825)]:
        cn = cols[idx-1]
        st_ru, (r,g,b) = cmap[cn]
        p.append(f'<visual name="i{idx}_v"><pose>{lx} {ly} {lz} 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.15</length></cylinder></geometry><material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual><collision name="i{idx}_c"><pose>{lx} {ly} {lz} 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.15</length></cylinder></geometry></collision>')
        wx, wy, wz = x + (lx*cy - ly*sy), y + (lx*sy + ly*cy), lz - 0.075
        tips[idx] = (wx, wy, wz)
        gt.append({"number":idx, "color":cn, "state":st_ru, "tip_xyz":[round(wx,4),round(wy,4),round(wz,4)]})
    return f'<model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.4f}</pose><link name="link">{"".join(p)}</link></model>', tips, gt

def wire(name, p1, p2):
    dx, dy, dz = p2[0]-p1[0], p2[1]-p1[1], p2[2]-p1[2]
    L = math.sqrt(dx*dx+dy*dy+dz*dz)
    return f'<model name="{name}"><static>true</static><pose>{(p1[0]+p2[0])/2:.4f} {(p1[1]+p2[1])/2:.4f} {(p1[2]+p2[2])/2:.4f} 0 {math.atan2(math.hypot(dx,dy),dz):.4f} {math.atan2(dy,dx):.4f}</pose><link name="link"><visual name="wv"><geometry><cylinder><radius>0.008</radius><length>{L:.4f}</length></cylinder></geometry><material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material></visual></link></model>'

def gen_world():
    while True:
        x0, y0, ang = random.uniform(1.8,3.5), random.uniform(2.0,8.5), random.uniform(-0.45,0.45)
        d1, d2 = random.uniform(2.5,4.0), random.uniform(2.5,4.0)
        if not (5.0 <= d1+d2 <= 9.5): continue
        pts = [(x0,y0), (x0+d1*math.cos(ang), y0+d1*math.sin(ang)), (x0+(d1+d2)*math.cos(ang), y0+(d1+d2)*math.sin(ang))]
        if all(1.2 <= px <= 9.8 and 1.2 <= py <= 9.8 for px,py in pts): break
    cols = ["black","brown","red"] + [random.choice(["black","brown","red"]) for _ in range(9)]
    random.shuffle(cols)
    mods, all_tips, gt = [], [], []
    for i, (tx, ty) in enumerate(pts):
        fy = ang + random.choice([0.0, math.pi])
        sdf, tips, igt = tower(f"lep_tower_{i+1}", tx, ty, fy, cols[i*4:(i+1)*4])
        mods.append(sdf); all_tips.append(tips)
        gt.append({"tower_id":i+1, "base_xy":[round(tx,4),round(ty,4)], "front_yaw_rad":round(fy,4), "insulators":igt})
    for s in range(2):
        for k in range(1, 5): mods.append(wire(f"w_{s}_{k}", all_tips[s][k], all_tips[s+1][k]))
    open(WORLD_PATH, "w").write(f'''<?xml version="1.0" encoding="UTF-8" ?>
<sdf version="1.9"><world name="clover2_aruco">
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/><plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/><plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/><plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/><plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/><plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/><plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed"/><plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/><plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/><plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/><plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<physics type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>250</real_time_update_rate><dart><collision_detector>bullet</collision_detector></dart></physics>
<gravity>0 0 -9.8</gravity>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><latitude_deg>55.7558</latitude_deg><longitude_deg>37.6173</longitude_deg><elevation>0</elevation><heading_deg>0</heading_deg></spherical_coordinates><atmosphere type="adiabatic"/><scene><grid>false</grid><ambient>0.55 0.55 0.55 1</ambient><background>0.7 0.7 0.7 1</background><shadows>true</shadows></scene>
<model name="ground_plane"><static>true</static><link name="link"><collision name="collision"><pose>0 0 -0.05 0 0 0</pose><geometry><box><size>100 100 0.1</size></box></geometry></collision></link></model>
<light name="sunUTC" type="directional"><pose>0 0 500 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>1.2</intensity><direction>0.2 0.4 -0.85</direction><diffuse>0.95 0.95 0.95 1</diffuse></light>
<include><uri>model://aruco_plane</uri><name>aruco_plane</name><pose>{P_CENTER} {P_CENTER} -0.025 0 0 0</pose></include>
{''.join(mods)}
</world></sdf>''')
    json.dump({"line_length_m":round(d1+d2,4),"towers":gt}, open(GT_PATH,"w"), ensure_ascii=False, indent=2)
    print("OK! Saved to", GT_PATH)

if __name__ == "__main__":
    gen_aruco()
    gen_world()
