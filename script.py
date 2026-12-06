import math

class Node:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.next = None

class StackLinkedList:
    def __init__(self):
        self.top = None
        self.count = 0

    def is_empty(self):
        return self.top is None

    def push(self, x, y):
        node_baru = Node(x, y)
        node_baru.next = self.top
        self.top = node_baru
        self.count += 1
        print(f"[PUSH] Titik ({x:.2f}, {y:.2f}) | Total Stack: {self.count}")

    def pop(self):
        if self.is_empty():
            return None
        node_keluar = self.top
        self.top = self.top.next
        self.count -= 1
        return node_keluar

def sysCall_init():
    global sim
    sim = require('sim')

    global robot, left_motor, right_motor, sensors
    global path_hijau, path_merah
    global dock_pos, rack_pos
    global stack, state, turn_dir, wait_timer
    global last_x, last_y, target_node
    global koreksi_halus, v_halus, blocked_ticks
    global yaw_sebelumnya, sudut_terputar

    robot = sim.getObject('..')
    left_motor = sim.getObject('../leftMotor')
    right_motor = sim.getObject('../rightMotor')


    sensors = [sim.getObject(f'../ultrasonicSensor[{i}]') for i in range(8)]
    path_hijau = sim.addDrawingObject(sim.drawing_linestrip, 4, 0.0, -1, 10000, [0.0, 1.0, 0.0])
    path_merah = sim.addDrawingObject(sim.drawing_linestrip, 4, 0.0, -1, 10000, [1.0, 0.0, 0.0])

    pos = sim.getObjectPosition(robot, -1)
    dock_pos = (pos[0], pos[1])

    try:
        rack_handle = sim.getObject('/Rack')
        r_pos = sim.getObjectPosition(rack_handle, -1)
        rack_pos = (r_pos[0], r_pos[1])
    except Exception:
        print("[PERINGATAN] Objek '/Rack' tidak ditemukan! Menggunakan default (3.0, 0.0).")
        rack_pos = (3.0, 0.0)

    stack = StackLinkedList()
    state = "EXPLORE"       # Mode: EXPLORE, TURNING, WAIT_PICKUP, BACKTRACK, STOP
    turn_dir = ""
    wait_timer = 0
    target_node = None

    koreksi_halus = 0.0
    v_halus = 1.4
    blocked_ticks = 0
    yaw_sebelumnya = 0.0
    sudut_terputar = 0.0

    last_x, last_y = dock_pos[0], dock_pos[1]
    stack.push(last_x, last_y)

    print("=== ROBOT GUDANG SIAP (AUTO-RTH U-TURN GUARD + STACK) ===")
    print(f"DOCK (Start) : ({dock_pos[0]:.2f}, {dock_pos[1]:.2f})")
    print(f"RACK (Tujuan): ({rack_pos[0]:.2f}, {rack_pos[1]:.2f})")

def baca_semua_sensor():
    hasil = []
    for h in sensors:
        res, dist, _, _, _ = sim.readProximitySensor(h)
        hasil.append(dist if res > 0 else 9.99)
    return hasil

def set_kecepatan(v_kiri, v_kanan):
    sim.setJointTargetVelocity(left_motor, v_kiri)
    sim.setJointTargetVelocity(right_motor, v_kanan)

def get_yaw():
    return sim.getObjectOrientation(robot, -1)[2]

def norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

def sysCall_actuation():
    global state, turn_dir, wait_timer
    global last_x, last_y, target_node
    global koreksi_halus, v_halus, blocked_ticks
    global yaw_sebelumnya, sudut_terputar

    pos = sim.getObjectPosition(robot, -1)
    x, y = pos[0], pos[1]

    s = baca_semua_sensor()
    d_kiri         = s[0]
    d_serong_kiri  = min(s[1], s[2])
    d_depan_kiri   = s[3]
    d_depan_kanan  = s[4]
    d_depan        = min(d_depan_kiri, d_depan_kanan)
    d_serong_kanan = min(s[5], s[6])
    d_kanan        = s[7]

    ruang_kiri  = max(s[0], s[1], s[2])
    ruang_kanan = max(s[5], s[6], s[7])

    BATAS_DEPAN   = 0.26
    BATAS_SAMPING = 0.35
    RADIUS_RACK   = 0.45
    BATAS_UTURN   = 2.10

    # MODE 1: EKSPLORASI MENUJU RACK
    if state == "EXPLORE":
        sim.addDrawingObjectItem(path_hijau, [x, y, 0.05])

        # 1. Cek apakah sudah sampai di RACK
        if math.hypot(rack_pos[0] - x, rack_pos[1] - y) <= RADIUS_RACK:
            print("\n==========================================")
            print("[SUKSES] Paket telah diambil!")
            print("==========================================")
            set_kecepatan(0, 0)
            wait_timer = 30
            state = "WAIT_PICKUP"
            return

        # 2. Catat koordinat ke Stack setiap berpindah 25 cm
        if math.hypot(x - last_x, y - last_y) >= 0.25:
            stack.push(x, y)
            last_x, last_y = x, y

        # 3. Konfirmasi rintangan depan penuh (5 tick)
        depan_tertutup_penuh = (d_depan_kiri < BATAS_DEPAN) and (d_depan_kanan < BATAS_DEPAN)
        if depan_tertutup_penuh:
            blocked_ticks += 1
        else:
            blocked_ticks = 0

        if blocked_ticks < 5:
            kiri_efektif  = min(d_kiri, d_serong_kiri, 0.55)
            kanan_efektif = min(d_kanan, d_serong_kanan, 0.55)
            err_tengah = kiri_efektif - kanan_efektif

            if abs(err_tengah) < 0.05:
                koreksi_target = 0.0
            else:
                koreksi_target = 0.80 * err_tengah

            if d_depan_kiri < BATAS_DEPAN + 0.10 and d_depan_kanan >= BATAS_DEPAN + 0.10:
                koreksi_target -= 0.50
            elif d_depan_kanan < BATAS_DEPAN + 0.10 and d_depan_kiri >= BATAS_DEPAN + 0.10:
                koreksi_target += 0.50

            if d_serong_kiri < 0.25:
                koreksi_target -= 0.70 * (0.25 - d_serong_kiri)
            if d_serong_kanan < 0.25:
                koreksi_target += 0.70 * (0.25 - d_serong_kanan)

            koreksi_target = max(-0.60, min(0.60, koreksi_target))

            koreksi_halus = 0.75 * koreksi_halus + 0.25 * koreksi_target
            v_target = 0.9 if (min(kiri_efektif, kanan_efektif, d_depan) < 0.35) else 1.7
            v_halus = 0.80 * v_halus + 0.20 * v_target

            set_kecepatan(v_halus - koreksi_halus, v_halus + koreksi_halus)
        else:
            blocked_ticks = 0
            koreksi_halus = 0.0

            if math.hypot(x - last_x, y - last_y) >= 0.05:
                stack.push(x, y)
                last_x, last_y = x, y

            set_kecepatan(0, 0)

            if ruang_kanan > BATAS_SAMPING and ruang_kanan >= ruang_kiri:
                print(f"[INFO] Coba Belok Kanan (celah: {ruang_kanan:.2f}m)")
                turn_dir = "KANAN"
                yaw_sebelumnya = get_yaw()
                sudut_terputar = 0.0
                state = "TURNING"
            elif ruang_kiri > BATAS_SAMPING:
                print(f"[INFO] Coba Belok Kiri (celah: {ruang_kiri:.2f}m)")
                turn_dir = "KIRI"
                yaw_sebelumnya = get_yaw()
                sudut_terputar = 0.0
                state = "TURNING"
            else:
                print(f"\n[!] BUNTU SEJATI (D:{d_depan:.2f}, K:{ruang_kiri:.2f}, Kn:{ruang_kanan:.2f})!")
                print("[!] MEMULAI RTH (BACKTRACK) KE DOCK MENGGUNAKAN STACK (LIFO)...")
                state = "BACKTRACK"

    # MODE 2: BELOK
    elif state == "TURNING":
    
        yaw_sekarang = get_yaw()
        sudut_terputar += abs(norm_angle(yaw_sekarang - yaw_sebelumnya))
        yaw_sebelumnya = yaw_sekarang

        if sudut_terputar >= BATAS_UTURN:
            print("\n[!] TERDETEKSI PUTAR BALIK (>120 derajat) -> JALUR TERHALANG!")
            print("[!] MEMULAI RTH (BACKTRACK) KE DOCK MENGGUNAKAN STACK (LIFO)...")
            set_kecepatan(0, 0)
            state = "BACKTRACK"
            return

        if turn_dir == "KANAN":
            set_kecepatan(0.9, -0.9)
            if d_depan_kiri > BATAS_DEPAN + 0.16 and d_depan_kanan > BATAS_DEPAN + 0.16:
                set_kecepatan(0, 0)
                state = "EXPLORE"
        elif turn_dir == "KIRI":
            set_kecepatan(-0.9, 0.9)
            if d_depan_kiri > BATAS_DEPAN + 0.16 and d_depan_kanan > BATAS_DEPAN + 0.16:
                set_kecepatan(0, 0)
                state = "EXPLORE"

    # MODE 3: JEDA AMBIL PAKET SEBELUM PULANG
    elif state == "WAIT_PICKUP":
        set_kecepatan(0, 0)
        wait_timer -= 1
        if wait_timer <= 0:
            print("[INFO] Memulai RTH (Backtrack) kembali ke DOCK menggunakan Stack (LIFO)...")
            state = "BACKTRACK"

    # MODE 4: RTH / BACKTRACK PULANG KE DOCK (GARIS MERAH)
    elif state == "BACKTRACK":
        sim.addDrawingObjectItem(path_merah, [x, y, 0.08])

        if target_node is None:
            target_node = stack.pop()
            if target_node is None:
                print(f"\n=== RTH SELESAI! ROBOT KEMBALI KE DOCK ({dock_pos[0]:.2f}, {dock_pos[1]:.2f}) ===")
                set_kecepatan(0, 0)
                state = "STOP"
                return
            print(f"[POP] RTH menuju titik ({target_node.x:.2f}, {target_node.y:.2f}) | Sisa Stack: {stack.count}")

        dx = target_node.x - x
        dy = target_node.y - y
        jarak = math.hypot(dx, dy)

        if jarak < 0.18:
            target_node = None
        else:
            sudut_target = math.atan2(dy, dx)
            err_sudut = norm_angle(sudut_target - get_yaw())

            if abs(err_sudut) > 0.35:
                w = max(0.45, min(1.0, abs(err_sudut) * 1.2))
                set_kecepatan(-w, w) if err_sudut > 0 else set_kecepatan(w, -w)
            else:
                koreksi_target = 1.4 * err_sudut
                if d_serong_kiri < 0.22:
                    koreksi_target -= 0.35
                if d_serong_kanan < 0.22:
                    koreksi_target += 0.35
                koreksi_target = max(-0.55, min(0.55, koreksi_target))
                koreksi_halus = 0.75 * koreksi_halus + 0.25 * koreksi_target
                set_kecepatan(1.5 - koreksi_halus, 1.5 + koreksi_halus)

    # MODE 5: BERHENTI
    elif state == "STOP":
        set_kecepatan(0, 0)

def sysCall_cleanup():
    if 'left_motor' in globals() and 'right_motor' in globals():
        set_kecepatan(0, 0)