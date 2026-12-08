import pyrealsense2 as rs
import numpy as np
import socket
import struct
import math
from datetime import datetime
import os
import time

aktualis_ido = datetime.now().strftime("%Y-%m-%d_%H-%M")
MENTESI_MAPPA = "Map_log"
os.makedirs(MENTESI_MAPPA, exist_ok=True)

HOST = "192.168.2.11"
PORT = 25001

WIDTH = 1024
HEIGHT = 768

Y_START = 300
Y_END = 470

NORMAL = False   
SLAM_NORMAL = True
OBSTACLE_DISTANCE = 0.80
OBSTACLE_PERCENT = 60.0 

STARTING_POINT = [0.0, 0.0, 0.0, 0.0]
DRON_STARTING_POINT = [-1.50, -1.50, 0.5, 0.0] 
DRON_ALAP = [-1.50, -1.50, 0.5, 0.0]

SAVE_SEARCING = [] 
SAVE_MAPPING = []  
SAVE_DEAD = []  

SARKOK = []
DRON_SARKOK = []

y_kezdo = -1.50
y_veg = 1.50

x_kezdo = -1.50
x_veg = 6.0

OBJECT_START_POINT = []
STATES = ["MAPPING","SEARCING","SLAM"]
AKT_STATE = "SLAM"
saveq = input("Van mentés ok: ").upper()
if saveq == "OK":
    AKT_STATE = "SAVE"
else:
    AKT_STATE = "SLAM"

decision = ""
LAST_DECISION = ""
LEPES = 0
LAST_SLAM = ""
megtalált = 0

def cel(lepes,AKT_POINT,X_kezdo,Y_kezdo):
    veg = math.sqrt(pow(X_kezdo-AKT_POINT[0],2) + pow(Y_kezdo-AKT_POINT[1],2))
    if veg <= 0.4 and lepes> 6: 
        return True 
    else:
        print(f'a cél {veg} messze van')
        return False

def pack_value(cor):
    if len(cor) != 4:
        raise ValueError
    values = [float(x) for x in cor]
    sock.sendall(struct.pack("<4d", *values))
    
def mozgas(STARTING_POINT, offset=0.0,STEPST=0.15):
    yaw = STARTING_POINT[3]
    irany = yaw + offset
    dx = STEPST * math.cos(irany)
    dy = STEPST * math.sin(irany)
    STARTING_POINT[0] = round(STARTING_POINT[0] + dx, 4)
    STARTING_POINT[1] = round(STARTING_POINT[1] + dy, 4)


def normalizal_yaw(STARTING_POINT):
    STARTING_POINT[3] = (
        (STARTING_POINT[3] + math.pi) % (2 * math.pi)
    ) - math.pi

def balance(dron,start):
    dr = dron.copy()
    dr[0] += start[0]
    dr[1] += start[1]
    dr[2] += start[2]
    dr[3] += start[3]
    return dr



def donte_algo(dontes):
    FORDULAS = math.pi / 2  
    if dontes == "E":
        # Előre
        mozgas(STARTING_POINT)
        mozgas(DRON_STARTING_POINT)

    elif dontes == "H":
        # Hátra
        mozgas(STARTING_POINT, math.pi)
        mozgas(DRON_STARTING_POINT, math.pi)
    elif dontes == "J":
        # Jobbra oldalazás
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
    elif dontes == "B":
        # Balra oldalazás
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
    elif dontes == "FORJ":
        # Jobbra fordulás 90 fokkal, helyben
        STARTING_POINT[3] += FORDULAS
        normalizal_yaw(STARTING_POINT)
        DRON_STARTING_POINT[3] += FORDULAS
        normalizal_yaw(DRON_STARTING_POINT)
    elif dontes == "FORB":
        # Balra fordulás 90 fokkal, helyben
        STARTING_POINT[3] -= FORDULAS
        normalizal_yaw(STARTING_POINT)
        DRON_STARTING_POINT[3] -= FORDULAS
        normalizal_yaw(DRON_STARTING_POINT)
    elif dontes == "JF":
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        STARTING_POINT[3] += FORDULAS
        normalizal_yaw(STARTING_POINT)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)

        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        DRON_STARTING_POINT[3] += FORDULAS
        normalizal_yaw(DRON_STARTING_POINT)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        mozgas(DRON_STARTING_POINT, -math.pi / 2)
        

    elif dontes == "BF":
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        STARTING_POINT[3] -= FORDULAS
        normalizal_yaw(STARTING_POINT)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)

        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        DRON_STARTING_POINT[3] -= FORDULAS
        normalizal_yaw(DRON_STARTING_POINT)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)
        mozgas(DRON_STARTING_POINT, math.pi / 2)


    elif dontes == "SJ":
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)
        mozgas(STARTING_POINT, -math.pi / 2)


    elif dontes == "SB":
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)
        mozgas(STARTING_POINT, math.pi / 2)

    elif dontes =="SE":
        mozgas(STARTING_POINT)



pipeline = rs.pipeline()
config = rs.config()

config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)  

file = f"dron_felvetel_{aktualis_ido}.bag"
output_filename = os.path.join(MENTESI_MAPPA, file)

config.enable_record_to_file(output_filename)
print(f"Csak mélység felvétel indítása... A kimenet ide mentődik: {file}")

pipeline.start(config)

pc = rs.pointcloud()

try:
    with socket.create_connection((HOST, PORT), timeout=5) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f'A kapcsolat létre jött...')
        with open(f"log_data_fly/{aktualis_ido}.txt", "w") as file:
            while True:
                frames = pipeline.wait_for_frames()
                depth_frame = frames.get_depth_frame()
                if not depth_frame:
                    continue

                points = pc.calculate(depth_frame)
                vertices = points.get_vertices()
                vertices = np.asanyarray(vertices).view(
                    np.float32
                ).reshape(-1, 3)
                fifth = WIDTH // 5
                zones = [
                    ("LEFT", 0, fifth),
                    ("LEFT-CENTER", fifth, 2 * fifth),
                    ("CENTER", 2 * fifth, 3 * fifth),
                    ("RIGHT-CENTER", 3 * fifth, 4 * fifth),
                    ("RIGHT", 4 * fifth, WIDTH)
                ]
                results = {}
                for zone_name, x_start, x_end in zones:
                    valid_points = 0
                    close_points = 0
                    z_sum = 0.0

                    for y in range(Y_START, Y_END):
                        for x in range(x_start, x_end):
                            index = y * WIDTH + x
                            X, Y, Z = vertices[index]
                            if X == 0 and Y == 0 and Z == 0:
                                continue

                            z_sum += Z
                            valid_points += 1
                            if Z <= OBSTACLE_DISTANCE:
                                close_points += 1
                    if valid_points > 0:
                        avg_z = z_sum / valid_points
                    else:
                        avg_z = 0.0
                    if valid_points > 0:
                        close_percent = (
                            close_points / valid_points
                        ) * 100.0
                    else:
                        close_percent = 0.0
                    obstacle = (
                        close_percent >= OBSTACLE_PERCENT
                    )

                    results[zone_name] = {
                        "valid": valid_points,
                        "close": close_points,
                        "percent": close_percent,
                        "avg_z": avg_z,
                        "obstacle": obstacle
                    }        
                for zone_name, _, _ in zones:
                    data = results[zone_name]
                    print(
                        f"{zone_name:<13} "
                        f"Valid={data['valid']:<6} | "
                        f"Close={data['close']:<6} | "
                        f"Close %={data['percent']:>6.2f}% | "
                        f"AVG Z={data['avg_z']:.2f} m | "
                        f"Obstacle={data['obstacle']}"
                    )
                print(
                    f"Kuszob: "
                    f"{OBSTACLE_DISTANCE:.2f} m | "
                    f"Akadaly %: "
                    f"{OBSTACLE_PERCENT:.1f}%"
                )
                
                left = results["LEFT"]
                left_center = results["LEFT-CENTER"]

                center = results["CENTER"]

                right_center = results["RIGHT-CENTER"]
                right = results["RIGHT"]
                center_blocked = (center["percent"] >= OBSTACLE_PERCENT) 
                left_side_percent = (left["percent"] + left_center["percent"]) / 2.0
                right_side_percent = (right_center["percent"] + right["percent"]) / 2.0

                if AKT_STATE == "SAVE":
                    file_s = input("fajlnev: ")
                    a1, a2, a3, a4, a5, a6, a7 = [], [], [], [], [], [],[]
                    cel_vektorok = [a1, a2, a3, a4, a5, a6,a7]
                    tombok = {
                        "a1": a1,
                        "a2": a2,
                        "a3": a3,
                        "a4": a4,
                        "a5": a5,
                        "a6": a6,
                        "a7": a7
                    }
                    with open(f"{file_s}.txt","r") as f:
                        for i, sor in enumerate(f):
                            sor = sor.strip("\n")
                            sor = sor.split(',')[1:5]
                            sor = [float(b) for b in sor]
                            cel_vektorok[i].extend(sor)
          
                    if a3 and a4 and a5 and a6:
                        print(f'Létező objektum ugrás dead')
                        pack_value(a7)
                        STARTING_POINT = a7
                        DRON_STARTING_POINT = balance(DRON_ALAP,a7)
                        STARTING_POINT[2] = 0.0
                        DRON_STARTING_POINT[2] = 0.0
                        AKT_STATE = "HATAR"
                        SARKOK.append(a3.copy())
                        SARKOK.append(a4.copy())
                        SARKOK.append(a5.copy())
                        SARKOK.append(a6.copy())
                        continue
                    db = 0
                    for i in range(len(cel_vektorok)):
                        if len(cel_vektorok[i]) != 0:
                            db+=1 

                    szoveg = "".join(f"a{i+1}: " for i in range(db))
                    lepes = input(f'{szoveg}')
                    
                    if lepes == "a1":
                        pack_value(tombok[lepes])
                        STARTING_POINT = tombok[lepes]
                        DRON_STARTING_POINT = balance(DRON_ALAP,tombok[lepes])
                        continue
                    elif lepes == "a2":
                        pack_value(tombok[lepes])
                        STARTING_POINT = tombok[lepes]
                        DRON_STARTING_POINT = balance(DRON_ALAP,tombok[lepes])
                        continue
                    elif lepes == "a7":
                        pack_value(tombok[lepes])
                        STARTING_POINT = tombok[lepes]
                        DRON_STARTING_POINT = balance(DRON_ALAP,tombok[lepes])
                        continue
                    else:
                        SARKOK.append(tombok[lepes].copy())
                        pack_value(tombok[lepes])
                        STARTING_POINT = tombok[lepes]
                        DRON_STARTING_POINT = balance(DRON_ALAP,tombok[lepes])
                        continue
                    
                if AKT_STATE == STATES[0]: 
                    if cel(LEPES,STARTING_POINT,OBJECT_START_POINT[0],OBJECT_START_POINT[1]):
                        AKT_STATE = "HATAR"
                        LEPES = 0
                        if SARKOK[0][0] > 0 and SARKOK[-1][0] > 0:
                            mozgas(STARTING_POINT,-math.pi / 2,abs((-1.50)-DRON_STARTING_POINT[1]))
                            input(f'Most jobra fog menni menni ennyit: {(abs(-1.50-DRON_STARTING_POINT[1]))}')
                            print(f'Irányitott decisoin: SLAM JOBRA')
                            pack_value(STARTING_POINT)
                            DRON_STARTING_POINT[1] = -1.50
                            continue
                        elif SARKOK[0][0] <= 0 and SARKOK[-1][0]  <= 0:
                            mozgas(STARTING_POINT,math.pi / 2,3-STARTING_POINT[1]+0.20)
                            input(f'Most balra fog menni menni ennyit: {(1.50-(-DRON_STARTING_POINT[1]))}')
                            print(f'Irányitott decisoin: SLAM BALRA')
                            pack_value(STARTING_POINT)
                            DRON_STARTING_POINT[1] = 1.50
                            continue
                if AKT_STATE == "SLAM" or AKT_STATE == "HATAR": 
                    print(f'AKT_SLAM kor: {DRON_STARTING_POINT}')
                    if  0.5  <= center["avg_z"] <= 1.5 and AKT_STATE == "SLAM":
                        AKT_STATE = "SEARCING"
                        SAVE_SEARCING = STARTING_POINT.copy()
                        SARKOK = []
                        x_kezdo = -1.50
                        x_veg = 6.0
                        y_kezdo = -1.50
                        y_veg = 1.50
                    if AKT_STATE == "HATAR":
                        print(f'if első ')
                        if SARKOK[0][0] > 0 and SARKOK[3][1] > 0:
                            convy  = balance(DRON_ALAP,SARKOK[-1])
                            y_veg = convy[1] -0.40
                            convx = balance(DRON_ALAP,SARKOK[2])
                            x_veg = convx[0]+0.15
                            print(f'it második : {y_veg} és az x_veg: {x_veg}')
                            AKT_STATE = "SLAM"
                            megtalált += 1
                        elif SARKOK[0][0] <= 0 and SARKOK[3][1] <= 0:
                            convy  = balance(DRON_ALAP,SARKOK[0])
                            y_kezdo = convy[1] +0.40
                            convx = balance(DRON_ALAP,SARKOK[1])
                            x_veg = convx[0]+0.15
                            print(f'if harmadik {y_kezdo} és az x_kezdő: {x_kezdo}')
                            AKT_STATE = "SLAM"
                            megtalált += 1
                    if  SLAM_NORMAL and AKT_STATE == "SLAM":
                        decision = "SLAM balra"
                        DRON_STARTING_POINT[1] += 0.30
                    elif not SLAM_NORMAL and AKT_STATE == "SLAM":
                        decision = "SLAM jobra"
                        DRON_STARTING_POINT[1] -= 0.30
                    if DRON_STARTING_POINT[1] < y_kezdo-0.25  and AKT_STATE == "SLAM":
                        decision = "SLAM előre"
                        SLAM_NORMAL = True   
                        DRON_STARTING_POINT[0] += 0.15 
                        if DRON_STARTING_POINT[0] > x_veg:
                            y_veg= 1.50
                            y_kezdo = -1.50
                    elif DRON_STARTING_POINT[1] >= y_veg+0.25 and AKT_STATE == "SLAM":
                        decision = "SLAM előre"
                        SLAM_NORMAL = False
                        DRON_STARTING_POINT[0] += 0.15 
                        if DRON_STARTING_POINT[0] > x_veg:
                                    y_veg= 1.50
                                    y_kezdo = -1.50
                elif not center_blocked and 0 <= left_side_percent <= 40 and 0 <= right["percent"] <= 100 and right_center["percent"] < 50 and NORMAL and LAST_DECISION == "B": 
                    decision = "BF"                                                                                                                
                    SARKOK.append(STARTING_POINT.copy())      
                    DRON_SARKOK.append(balance(DRON_ALAP,STARTING_POINT).copy())
                elif not center_blocked and 0 <= right_side_percent <= 40 and 0 <= left["percent"] <= 100 and left_center["percent"] < 50  and NORMAL and LAST_DECISION == "J": 
                    decision = "JF"
                    NORMAL = True
                elif not center_blocked and 0 <= left_side_percent <= 40 and 40 <= right["percent"] <= 100 and right_center["percent"] < 50  and not NORMAL and LAST_DECISION == "B":
                    decision = "BF"
                    NORMAL = False
                    SARKOK.append(STARTING_POINT.copy())      
                    DRON_SARKOK.append(balance(DRON_ALAP,STARTING_POINT).copy())
                elif not center_blocked and 0 <= right_side_percent <= 40 and 40 <= left["percent"] <= 100 and left_center["percent"] < 50  and not NORMAL and LAST_DECISION == "J":
                    NORMAL = True
                elif AKT_STATE == "SEARCING" and left["avg_z"] < 1.0  and not center_blocked:
                    decision = "B"
                elif AKT_STATE == "SEARCING" and right["avg_z"] < 1.0 and not center_blocked:
                    decision = "J" 
                elif center_blocked and NORMAL:
                    if AKT_STATE == STATES[1]:
                        AKT_STATE = STATES[0]
                        SAVE_MAPPING = STARTING_POINT.copy()
                        OBJECT_START_POINT = STARTING_POINT.copy()
                    if 0 <= right_side_percent <= 100:
                        decision = "J"
                elif center_blocked and not NORMAL:
                    if AKT_STATE == STATES[1]:
                        AKT_STATE = STATES[0]
                        SAVE_MAPPING = STARTING_POINT.copy()
                        OBJECT_START_POINT = STARTING_POINT.copy()
                    if 0 <= left_side_percent <= 100:
                        decision = "B"
                    else:
                        decision = "HIBA"
                else:
                    if LAST_DECISION == "JF":
                        decision = "Last DECISON van most JF után J"
                        SARKOK.append(STARTING_POINT.copy())      
                        DRON_SARKOK.append(balance(DRON_ALAP,STARTING_POINT).copy())

                    elif LAST_DECISION == "BF":
                        decision = "Last DECISON van most BF után B"

                    elif left_side_percent < OBSTACLE_PERCENT and right_side_percent < OBSTACLE_PERCENT:
                        decision = "E"

                print("========================================")
                print(f"MODE: {NORMAL}")
                print(f'STATE: {AKT_STATE}')
                print(f"CENTER_BLOCEKD: {center_blocked}")
                print(f"BAL OLDAL:  {left_side_percent:.2f}%")
                print(f"KÖZÉP:{center['percent']:.2f}%")
                print(f"JOBB OLDAL: {right_side_percent:.2f}%")
                print(f"DÖNTÉS:{decision}")
                print(f'Akutáls kordináták: {STARTING_POINT}')
                print(f'Aktuális DRÓN kordináták: {DRON_STARTING_POINT}')
                print(f'Drón sakrok {DRON_SARKOK}')
                print(f'Sima sarok: {SARKOK}')
                user_input = input(f"Add meg a parancsot [E, H, J, B, FORJ, FORB, JF, BF, SJ, SB, SE] vagy nyomj ENTER-t az elfogadáshoz: ").upper()
                donte_algo(user_input)
                if (user_input ==  "" and decision == "SLAM balra") or (user_input != "SB"):
                    DRON_STARTING_POINT[1] -= 0.45
                if (user_input ==  "" and decision == "SLAM jobra") or (user_input != "SB"):
                    DRON_STARTING_POINT[1] += 0.45
                if (user_input ==  "" and decision == "SLAM előre") or (user_input != "SB"):
                    DRON_STARTING_POINT[0] -= 0.15

                if user_input == "DEAD":
                    aktualis_ido = datetime.now().strftime("%Y-%m-%d_%H-%M")
                    SAVE_DEAD = STARTING_POINT.copy()
                    with open(f"save/save{aktualis_ido}.txt","w") as s:
                        if len(SAVE_SEARCING) != 0:
                            s.writelines(f'search,')         
                            for a in SAVE_SEARCING:
                                s.writelines(f'{a},')
                        s.writelines(f'\n')
                        if len(SAVE_MAPPING) != 0:
                            s.writelines(f'map,')         
                            for a in SAVE_MAPPING:
                                s.writelines(f'{a},')
                        s.writelines(f'\n')
                        if len(SARKOK) != 0:
                            for a in SARKOK:
                                s.writelines(f'sarkok,')         
                                for b in a:
                                    s.writelines(f'{b},')
                                s.writelines(f'\n')
                        if len(SAVE_DEAD) != 0:
                            s.writelines(f'dead,')         
                            for a in SAVE_DEAD:
                                s.writelines(f'{a},')
                        s.writelines(f'\n')

                    s.close()       
                LAST_DECISION = user_input
                if AKT_STATE =="MAPPING":
                    LEPES += 1
                pack_value(STARTING_POINT)
                print(f'OBJECT_START_POINT: {OBJECT_START_POINT}')
                if len(OBJECT_START_POINT) != 0:
                    if cel(LEPES,STARTING_POINT,OBJECT_START_POINT[0],OBJECT_START_POINT[1]):
                        print(f'Objektum megkerülve!')
                    else:
                        print(f'Az objektum nincs megkerülve')

                print("========================================")
                for zone_name, _, _ in zones:
                    data = results[zone_name]
                    file.writelines(
                        f"{zone_name:<13} "
                        f"Valid={data['valid']:<6} | "
                        f"Close={data['close']:<6} | "
                        f"Close %={data['percent']:>6.2f}% | "
                        f"AVG Z={data['avg_z']:.2f} m | "
                        f"Obstacle={data['obstacle']}"
                        f"\n"
                    )
                file.writelines(
                    f"Kuszob: "
                    f"{OBSTACLE_DISTANCE:.2f} m |"
                    f"Akadaly %: "
                    f"{OBSTACLE_PERCENT:.1f}%\n")
                file.writelines(f"======================================== \n")
                file.writelines(f"MODE: {NORMAL}\n")
                file.writelines(f'STATE: {AKT_STATE}\n')
                file.writelines(f"CENTER_BLOCEKD: {center_blocked}\n")
                file.writelines(f"BAL OLDAL:  {left_side_percent:.2f}%\n")
                file.writelines(f"KÖZÉP:{center['percent']:.2f}%\n")
                file.writelines(f"JOBB OLDAL: {right_side_percent:.2f}%\n")
                file.writelines(f"DÖNTÉS:{decision}\n")
                file.writelines(f'Akutáls kordináták: {STARTING_POINT}\n')
                file.writelines(f'A user döntése: {user_input}\n')
                file.writelines(f'OBJECT_START_POINT: {OBJECT_START_POINT}\n')
                file.writelines(f'Aktuális DRÓN kordináták: {DRON_STARTING_POINT}\n')

                if len(OBJECT_START_POINT) != 0:
                    if cel(LEPES,STARTING_POINT,OBJECT_START_POINT[0],OBJECT_START_POINT[1]):
                        file.writelines(f'Objektum megkerülve!')
                    else:
                        file.writelines(f'Az objektum nincs megkerülve')
                    file.writelines("\n")
        file.close()
except KeyboardInterrupt:
    print("\nLeállítás...")

finally:
    pipeline.stop()
