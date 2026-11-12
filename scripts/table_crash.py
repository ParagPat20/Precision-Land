import os
from pymavlink import mavutil
import bisect

def detailed_table(bin_path, t_start=483.0, t_end=488.5, dt=0.1):
    mlog = mavutil.mavlink_connection(bin_path)

    att_t, att_r, att_dr, att_p, att_dp, att_y, att_dy = [], [], [], [], [], [], []
    rcou_t, rcou_m = [], []
    esc_t = {i: [] for i in range(8, 14)}
    esc_rpm = {i: [] for i in range(8, 14)}
    esc_temp = {i: [] for i in range(8, 14)}
    bat_t, bat_v, bat_c = [], [], []
    messages = []
    errors = []

    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        t_sec = getattr(m, 'TimeUS', 0) / 1e6
        tp = m.get_type()

        if tp == 'MSG':
            messages.append((t_sec, getattr(m, 'Message', '')))
        elif tp == 'ERR':
            errors.append((t_sec, getattr(m, 'Subsys', 0), getattr(m, 'ECode', 0)))
        elif tp == 'ATT':
            att_t.append(t_sec)
            att_r.append(getattr(m, 'Roll', 0))
            att_dr.append(getattr(m, 'DesRoll', 0))
            att_p.append(getattr(m, 'Pitch', 0))
            att_dp.append(getattr(m, 'DesPitch', 0))
            att_y.append(getattr(m, 'Yaw', 0))
            att_dy.append(getattr(m, 'DesYaw', 0))
        elif tp == 'RCOU':
            rcou_t.append(t_sec)
            rcou_m.append([getattr(m, f'C{i}', 0) for i in range(1, 7)])
        elif tp == 'ESC':
            inst = getattr(m, 'Instance', -1)
            if inst in esc_t:
                esc_t[inst].append(t_sec)
                esc_rpm[inst].append(getattr(m, 'RPM', 0))
                esc_temp[inst].append(getattr(m, 'Temp', 0))
        elif tp == 'BAT':
            bat_t.append(t_sec)
            bat_v.append(getattr(m, 'Volt', 0))
            bat_c.append(getattr(m, 'Curr', 0))

    def get_closest(arr_t, arr_v, t_target):
        if not arr_t:
            return 0
        idx = bisect.bisect_left(arr_t, t_target)
        if idx == 0:
            return arr_v[0]
        if idx >= len(arr_t):
            return arr_v[-1]
        if abs(arr_t[idx] - t_target) < abs(arr_t[idx-1] - t_target):
            return arr_v[idx]
        return arr_v[idx-1]

    print(f"\n--- CHRONOLOGICAL FLIGHT CRASH RECONSTRUCTION ({t_start}s to {t_end}s) ---")
    cur_t = t_start
    while cur_t <= t_end:
        # Check messages in this window
        for tm, txt in messages:
            if cur_t - dt/2 <= tm < cur_t + dt/2:
                print(f">>> [{tm:8.3f}s] MSG: {txt}")
        for tm, sub, ec in errors:
            if cur_t - dt/2 <= tm < cur_t + dt/2:
                print(f">>> [{tm:8.3f}s] ERR: Subsys={sub}, ECode={ec}")

        r = get_closest(att_t, att_r, cur_t)
        dr = get_closest(att_t, att_dr, cur_t)
        p = get_closest(att_t, att_p, cur_t)
        dp = get_closest(att_t, att_dp, cur_t)
        c = get_closest(bat_t, bat_c, cur_t)
        v = get_closest(bat_t, bat_v, cur_t)
        rc = get_closest(rcou_t, rcou_m, cur_t)
        rpms = [get_closest(esc_t[inst], esc_rpm[inst], cur_t) for inst in range(8, 14)]
        temps = [get_closest(esc_t[inst], esc_temp[inst], cur_t) for inst in range(8, 14)]

        # Motor strings
        rc_str = " ".join([f"{x:4d}" for x in rc]) if isinstance(rc, list) else "N/A"
        rpm_str = " ".join([f"{int(x):5d}" for x in rpms])
        temp_str = " ".join([f"{int(x):3d}" for x in temps])

        print(f"[{cur_t:6.2f}s] Roll:{r:6.1f}° (Des:{dr:5.1f}°) | Pitch:{p:5.1f}° | Bat:{v:5.2f}V {c:5.1f}A | RCOU:[{rc_str}] | RPM:[{rpm_str}] | Temp:[{temp_str}]")
        cur_t += dt

if __name__ == '__main__':
    detailed_table('W:/JECH_UI/Precision-land/2026-11-06 18-17-15.bin', 484.0, 488.5, 0.1)

