import os
from pymavlink import mavutil

def check_desync():
    bin_path = 'W:/JECH_UI/Precision-land/2026-11-06 18-17-15.bin'
    mlog = mavutil.mavlink_connection(bin_path)
    
    t_start = 483.0
    t_end = 487.5
    
    inst_to_mot = {8: 'M5', 9: 'M3', 10: 'M1', 11: 'M2', 12: 'M6', 13: 'M4'}
    
    esc_data = []
    rcou_data = []
    att_data = []
    dsf_data = []
    
    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        t_sec = getattr(m, 'TimeUS', 0) / 1e6
        if t_sec < t_start or t_sec > t_end:
            continue
        tp = m.get_type()
        if tp == 'ESC':
            esc_data.append({
                't': t_sec,
                'inst': m.Instance,
                'mot': inst_to_mot.get(m.Instance, f'I{m.Instance}'),
                'rpm': m.RPM,
                'volt': m.Volt,
                'curr': m.Curr,
                'temp': m.Temp,
                'err': m.Err
            })
        elif tp == 'RCOU':
            rcou_data.append({
                't': t_sec,
                'M5': m.C9,
                'M3': m.C10,
                'M1': m.C11,
                'M2': m.C12,
                'M6': m.C13,
                'M4': m.C14
            })
        elif tp == 'ATT':
            att_data.append({
                't': t_sec,
                'DesRoll': m.DesRoll,
                'Roll': m.Roll,
                'DesPitch': m.DesPitch,
                'Pitch': m.Pitch,
                'DesYaw': m.DesYaw,
                'Yaw': m.Yaw
            })
        elif tp == 'DSF':
            dsf_data.append((t_sec, m.to_dict()))
            
    print(f"ESC: {len(esc_data)}, RCOU: {len(rcou_data)}, ATT: {len(att_data)}, DSF: {len(dsf_data)}")
    
    timestamps = [483.5, 484.0, 484.3, 484.5, 484.7, 484.9, 485.0, 485.1, 485.2, 485.3, 485.5, 485.8, 486.0]
    
    for t_bin in timestamps:
        sub = [x for x in esc_data if t_bin <= x['t'] < t_bin + 0.1]
        rpms = {}
        temps = {}
        currs = {}
        errs = {}
        for x in sub:
            mot = x['mot']
            rpms[mot] = int(x['rpm'])
            temps[mot] = int(x['temp'])
            currs[mot] = round(x['curr'], 1)
            errs[mot] = x['err']
            
        closest_att = min(att_data, key=lambda a: abs(a['t'] - t_bin)) if att_data else {}
        closest_rcou = min(rcou_data, key=lambda r: abs(r['t'] - t_bin)) if rcou_data else {}
        
        roll = closest_att.get('Roll', 0)
        des_roll = closest_att.get('DesRoll', 0)
        
        rcou_str = " ".join([f"{k}:{closest_rcou.get(k, 0)}" for k in ['M1','M2','M3','M4','M5','M6']])
        rpm_str = " ".join([f"{k}:{rpms.get(k, 'N/A')}" for k in ['M1','M2','M3','M4','M5','M6']])
        temp_str = " ".join([f"{k}:{temps.get(k, 'N/A')}" for k in ['M1','M2','M3','M4','M5','M6']])
        
        print(f"[{t_bin:5.2f}s] Roll:{roll:5.1f} (Des:{des_roll:5.1f})")
        print(f"         RCOU (1000-2000): {rcou_str}")
        print(f"         RPM:             {rpm_str}")
        print(f"         Temp (degC):     {temp_str}")
        if any(e != 0 for e in errs.values()):
            print(f"         ERRS:            {errs}")
        print()

if __name__ == '__main__':
    check_desync()

