import os
from pymavlink import mavutil

def high_res_analysis():
    bin_path = 'W:/JECH_UI/Precision-land/2026-11-06 18-17-15.bin'
    mlog = mavutil.mavlink_connection(bin_path)
    
    t_start = 484.0
    t_end = 485.0
    
    inst_to_mot = {8: 'M5', 9: 'M3', 10: 'M1', 11: 'M2', 12: 'M6', 13: 'M4'}
    
    events = []
    
    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        t_sec = getattr(m, 'TimeUS', 0) / 1e6
        if t_sec < t_start or t_sec > t_end:
            continue
        tp = m.get_type()
        if tp in ('ESC', 'RCOU', 'ATT', 'BAT'):
            d = m.to_dict()
            d['t'] = t_sec
            d['type'] = tp
            events.append(d)
            
    events.sort(key=lambda x: x['t'])
    print(f"Total events between 484.0 and 485.0: {len(events)}")
    
    # Let's inspect motor outputs and individual ESC responses
    last_rcou = {}
    last_rpm = {}
    last_curr = {}
    last_volt = {}
    last_temp = {}
    
    for ev in events:
        tp = ev['type']
        t = ev['t']
        if tp == 'RCOU':
            last_rcou = {
                'M1': ev['C11'], 'M2': ev['C12'], 'M3': ev['C10'],
                'M4': ev['C14'], 'M5': ev['C9'], 'M6': ev['C13']
            }
        elif tp == 'ESC':
            mot = inst_to_mot.get(ev['Instance'], f"I{ev['Instance']}")
            last_rpm[mot] = ev['RPM']
            last_curr[mot] = ev['Curr']
            last_volt[mot] = ev['Volt']
            last_temp[mot] = ev['Temp']
        elif tp == 'ATT':
            # Print snapshot at every ATT update (approx 20-25Hz or 50Hz)
            roll = ev['Roll']
            des_roll = ev['DesRoll']
            pitch = ev['Pitch']
            print(f"t={t:7.3f}s | Roll={roll:6.1f}° (Des={des_roll:5.1f}°) | Pitch={pitch:5.1f}°")
            rcou_s = " ".join([f"{m}:{last_rcou.get(m,0)}" for m in ['M1','M2','M3','M4','M5','M6']])
            rpm_s = " ".join([f"{m}:{int(last_rpm.get(m,0))}" for m in ['M1','M2','M3','M4','M5','M6']])
            curr_s = " ".join([f"{m}:{last_curr.get(m,0):.1f}A" for m in ['M1','M2','M3','M4','M5','M6']])
            print(f"   RCOU: {rcou_s}")
            print(f"   RPM:  {rpm_s}")
            print(f"   Curr: {curr_s}")
            print()

if __name__ == '__main__':
    high_res_analysis()

