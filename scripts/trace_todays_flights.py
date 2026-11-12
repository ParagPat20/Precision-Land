import os
import sys
from pymavlink import mavutil
import statistics

def analyze_flight(bin_path):
    print("=" * 80)
    print(f"ANALYZING: {os.path.basename(bin_path)}")
    print("=" * 80)
    mlog = mavutil.mavlink_connection(bin_path)

    modes = []
    messages = []
    errors = []
    esc_data = {i: {'t': [], 'rpm': [], 'volt': [], 'curr': [], 'temp': []} for i in range(16)}
    rcou = {i: [] for i in range(1, 9)}
    rcou_t = []
    att = {'t': [], 'des_roll': [], 'roll': [], 'des_pitch': [], 'pitch': [], 'des_yaw': [], 'yaw': []}
    bat = {'t': [], 'volt': [], 'curr': []}
    vibe = {'t': [], 'x': [], 'y': [], 'z': [], 'clip0': 0, 'clip1': 0, 'clip2': 0}

    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        t = m.get_type()

        if t == 'MSG':
            txt = getattr(m, 'Message', '')
            t_sec = getattr(m, 'TimeUS', 0) / 1e6
            messages.append((t_sec, txt))
        elif t == 'ERR':
            sub = getattr(m, 'Subsys', 0)
            code = getattr(m, 'ECode', 0)
            t_sec = getattr(m, 'TimeUS', 0) / 1e6
            errors.append((t_sec, sub, code))
        elif t == 'MODE':
            mode = getattr(m, 'Mode', None)
            mode_num = getattr(m, 'ModeNum', None)
            t_sec = getattr(m, 'TimeUS', 0) / 1e6
            modes.append((t_sec, mode, mode_num))
        elif t == 'BAT':
            t_sec = getattr(m, 'TimeUS', 0) / 1e6
            bat['t'].append(t_sec)
            bat['volt'].append(getattr(m, 'Volt', 0))
            bat['curr'].append(getattr(m, 'Curr', 0))
        elif t == 'ESC':
            inst = getattr(m, 'Instance', -1)
            if 0 <= inst < 16:
                t_sec = getattr(m, 'TimeUS', 0) / 1e6
                esc_data[inst]['t'].append(t_sec)
                esc_data[inst]['rpm'].append(getattr(m, 'RPM', 0))
                esc_data[inst]['volt'].append(getattr(m, 'Volt', 0))
                esc_data[inst]['curr'].append(getattr(m, 'Curr', 0))
                esc_data[inst]['temp'].append(getattr(m, 'Temp', 0))
        elif t == 'RCOU':
            t_sec = getattr(m, 'TimeUS', 0) / 1e6
            rcou_t.append(t_sec)
            for c in range(1, 9):
                val = getattr(m, f'C{c}', 0)
                rcou[c].append(val)
        elif t == 'ATT':
            t_sec = getattr(m, 'TimeUS', 0) / 1e6
            att['t'].append(t_sec)
            att['des_roll'].append(getattr(m, 'DesRoll', 0))
            att['roll'].append(getattr(m, 'Roll', 0))
            att['des_pitch'].append(getattr(m, 'DesPitch', 0))
            att['pitch'].append(getattr(m, 'Pitch', 0))
            att['des_yaw'].append(getattr(m, 'DesYaw', 0))
            att['yaw'].append(getattr(m, 'Yaw', 0))
        elif t == 'VIBE':
            vibe['clip0'] = max(vibe['clip0'], getattr(m, 'Clip0', 0))
            vibe['clip1'] = max(vibe['clip1'], getattr(m, 'Clip1', 0))
            vibe['clip2'] = max(vibe['clip2'], getattr(m, 'Clip2', 0))
            vibe['x'].append(getattr(m, 'VibeX', 0))
            vibe['y'].append(getattr(m, 'VibeY', 0))
            vibe['z'].append(getattr(m, 'VibeZ', 0))

    print(f"Modes: {modes}")
    print("\n--- Key Messages & Errors ---")
    for tm, txt in messages:
        if any(w in txt.lower() for w in ['arm', 'crash', 'fail', 'err', 'loss', 'disarm', 'esc', 'ekf', 'batt']):
            print(f"  [{tm:8.2f}s] MSG: {txt}")
    for tm, sub, code in errors:
        print(f"  [{tm:8.2f}s] ERR: Subsys={sub}, Code={code}")

    if bat['curr']:
        hover_c = [c for c in bat['curr'] if c > 35]
        if hover_c:
            print(f"\nBattery Hover Current: Mean={statistics.mean(hover_c):.1f}A, Median={statistics.median(hover_c):.1f}A, Max={max(bat['curr']):.1f}A")
        else:
            print(f"\nBattery Current Max: {max(bat['curr']):.1f}A")
        print(f"Battery Voltage: Min={min(bat['volt']):.2f}V, Max={max(bat['volt']):.2f}V, End={bat['volt'][-1]:.2f}V")

    print("\nVibration / Clipping:")
    print(f"  Clip0={vibe['clip0']}, Clip1={vibe['clip1']}, Clip2={vibe['clip2']}")
    if vibe['x']:
        print(f"  VibeX Mean={statistics.mean(vibe['x']):.1f}, Max={max(vibe['x']):.1f}")
        print(f"  VibeY Mean={statistics.mean(vibe['y']):.1f}, Max={max(vibe['y']):.1f}")
        print(f"  VibeZ Mean={statistics.mean(vibe['z']):.1f}, Max={max(vibe['z']):.1f}")

    print("\nESC Telemetry Summary (Instances 8..13):")
    for inst in range(8, 14):
        rpms = esc_data[inst]['rpm']
        temps = esc_data[inst]['temp']
        volts = esc_data[inst]['volt']
        if rpms:
            flt_rpm = [r for r in rpms if r > 1500]
            flt_temp = [temps[k] for k in range(len(temps)) if rpms[k] > 1500]
            avg_rpm = statistics.mean(flt_rpm) if flt_rpm else 0
            max_rpm = max(rpms)
            init_temp = temps[0] if temps else 0
            max_temp = max(temps) if temps else 0
            avg_temp = statistics.mean(flt_temp) if flt_temp else 0
            print(f"  ESC {inst} (Motor {inst-7}): InitTemp={init_temp}C, FltAvgTemp={avg_temp:.1f}C, MaxTemp={max_temp}C, FltAvgRPM={avg_rpm:.0f}, MaxRPM={max_rpm}")
        else:
            print(f"  ESC {inst}: No data packets")

    # Crash Trace in last 10 seconds of flight
    if att['t']:
        t_end = att['t'][-1]
        print(f"\nLast 10 Seconds Trace (t_end = {t_end:.2f}s):")
        # Find arm/disarm or end
        step_t = [t for t in att['t'] if t > t_end - 10]
        # sample every 0.5s
        for target_t in [t_end - 10 + i * 0.5 for i in range(21)]:
            # closest index
            idx = min(range(len(att['t'])), key=lambda k: abs(att['t'][k] - target_t))
            tm = att['t'][idx]
            r = att['roll'][idx]
            dr = att['des_roll'][idx]
            p = att['pitch'][idx]
            dp = att['des_pitch'][idx]
            
            # Find closest rcou
            rc_idx = min(range(len(rcou_t)), key=lambda k: abs(rcou_t[k] - target_t))
            rc_vals = [rcou[c][rc_idx] for c in range(1, 7)]

            # Find closest RPMs
            rpms = []
            for inst in range(8, 14):
                if esc_data[inst]['t']:
                    e_idx = min(range(len(esc_data[inst]['t'])), key=lambda k: abs(esc_data[inst]['t'][k] - target_t))
                    rpms.append(esc_data[inst]['rpm'][e_idx])
                else:
                    rpms.append(0)

            print(f"  t={tm:6.1f}s | Roll={r:5.1f} (Des={dr:5.1f}) | Pitch={p:5.1f} (Des={dp:5.1f}) | RCOU={rc_vals} | RPM={rpms}")

if __name__ == '__main__':
    for fn in ['2026-11-06 18-15-20.bin', '2026-11-06 18-17-15.bin']:
        p = os.path.join('W:/JECH_UI/Precision-land', fn)
        if os.path.exists(p):
            analyze_flight(p)

