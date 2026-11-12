import os
from pymavlink import mavutil

def deep_analysis(bin_path, t_start=482.0, t_end=487.0):
    mlog = mavutil.mavlink_connection(bin_path)
    
    # Store items
    pidr_data = []
    rate_data = []
    dsf_data = []
    vibe_data = []
    imu_data = []
    ctun_data = []

    while True:
        m = mlog.recv_msg()
        if m is None:
            break
        t_sec = getattr(m, 'TimeUS', 0) / 1e6
        if t_sec < t_start or t_sec > t_end:
            continue
        
        tp = m.get_type()
        if tp == 'PIDR':
            pidr_data.append((t_sec, m.to_dict()))
        elif tp == 'RATE':
            rate_data.append((t_sec, m.to_dict()))
        elif tp == 'DSF':
            dsf_data.append((t_sec, m.to_dict()))
        elif tp == 'VIBE':
            vibe_data.append((t_sec, m.to_dict()))
        elif tp == 'CTUN':
            ctun_data.append((t_sec, m.to_dict()))

    print(f"=== DSF (DShot Frame / Telemetry Flags) in window: {len(dsf_data)} ===")
    for t_sec, d in dsf_data[:10]:
        print(f"[{t_sec:.3f}s] DSF: {d}")

    print(f"\n=== PIDR & RATE around crash point ===")
    # Print every 0.1s
    last_t = 0
    for t_sec, d in pidr_data:
        if t_sec - last_t >= 0.1:
            last_t = t_sec
            # Find matching RATE
            matching_rate = min(rate_data, key=lambda x: abs(x[0] - t_sec)) if rate_data else (0, {})
            rd = matching_rate[1]
            print(f"[{t_sec:8.3f}s] PIDR: Des={d.get('Des',0):6.2f}, Act={d.get('Act',0):6.2f}, Err={d.get('Err',0):6.2f}, P={d.get('P',0):5.2f}, I={d.get('I',0):5.2f}, D={d.get('D',0):5.2f}, FF={d.get('FF',0):5.2f} | RATE: R={rd.get('R',0):6.1f}, RDes={rd.get('RDes',0):6.1f}, ROut={rd.get('ROut',0):5.2f}")

    print(f"\n=== CTUN (Altitude / Throttle) ===")
    last_t = 0
    for t_sec, d in ctun_data:
        if t_sec - last_t >= 0.2:
            last_t = t_sec
            print(f"[{t_sec:8.3f}s] CTUN: Alt={d.get('Alt',0):.2f}m, DAlt={d.get('DAlt',0):.2f}m, ThO={d.get('ThO',0):.2f}, ThH={d.get('ThH',0):.2f}")

if __name__ == '__main__':
    deep_analysis('W:/JECH_UI/Precision-land/2026-11-06 18-17-15.bin')

