import os
from pymavlink import mavutil
import statistics

def detailed_crash_zoom(bin_path, t_start=480.0, t_end=488.5):
    print("=" * 80)
    print(f"HIGH RESOLUTION CRASH ZOOM: {os.path.basename(bin_path)} [{t_start}s to {t_end}s]")
    print("=" * 80)
    mlog = mavutil.mavlink_connection(bin_path)

    # We want to capture:
    # ATT, RATE, RCOU, ESC (all instances), BAT, ERR, MSG
    records = []
    
    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        t = m.get_type()
        t_sec = getattr(m, 'TimeUS', 0) / 1e6
        if t_sec < t_start:
            continue
        if t_sec > t_end:
            continue

        if t in ['ATT', 'RATE', 'RCOU', 'ESC', 'BAT', 'MSG', 'ERR', 'VIBE']:
            records.append((t_sec, t, m))

    # Sort by timestamp
    records.sort(key=lambda x: x[0])

    # Let's print in time order
    for t_sec, m_type, m in records:
        if m_type == 'MSG':
            print(f"[{t_sec:8.3f}s] MSG: {getattr(m, 'Message', '')}")
        elif m_type == 'ERR':
            print(f"[{t_sec:8.3f}s] ERR: Subsys={getattr(m, 'Subsys', 0)}, Code={getattr(m, 'ECode', 0)}")
        elif m_type == 'ATT':
            r = getattr(m, 'Roll', 0)
            dr = getattr(m, 'DesRoll', 0)
            p = getattr(m, 'Pitch', 0)
            dp = getattr(m, 'DesPitch', 0)
            y = getattr(m, 'Yaw', 0)
            dy = getattr(m, 'DesYaw', 0)
            # print every ~0.1s
            if int(t_sec * 10) % 2 == 0:
                print(f"[{t_sec:8.3f}s] ATT : Roll={r:6.1f} (Des={dr:6.1f}) | Pitch={p:5.1f} (Des={dp:5.1f}) | Yaw={y:5.1f} (Des={dy:5.1f})")
        elif m_type == 'RCOU':
            c = [getattr(m, f'C{i}', 0) for i in range(1, 7)]
            if int(t_sec * 10) % 2 == 0:
                print(f"[{t_sec:8.3f}s] RCOU: M1={c[0]} M2={c[1]} M3={c[2]} M4={c[3]} M5={c[4]} M6={c[5]}")
        elif m_type == 'ESC':
            inst = getattr(m, 'Instance', -1)
            rpm = getattr(m, 'RPM', 0)
            volt = getattr(m, 'Volt', 0)
            curr = getattr(m, 'Curr', 0)
            temp = getattr(m, 'Temp', 0)
            if rpm > 6000 or temp > 140 or inst in [11, 12, 13]:
                # print significant events
                pass

if __name__ == '__main__':
    detailed_crash_zoom('W:/JECH_UI/Precision-land/2026-11-06 18-17-15.bin')

