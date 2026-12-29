"""
Parcel weight from the dock's scale.

The dock is tared with the empty drone on it, so SERVO15 carries only what was added:
PWM = 1000 + 100 per kg. It stops at 2000, so 2000 means "10 kg or more".
"""
import time

WEIGHT_CHANNEL = 15
PWM_EMPTY = 1000
PWM_FULL_SCALE = 2000


def parcel_weight_kg(pwm):
    """Parcel weight in kg, or None when the dock has not reported one."""
    if not pwm or pwm < PWM_EMPTY:
        return None
    return (pwm - PWM_EMPTY) / 100.0


def takeoff_block_reason(pwm, max_parcel_kg):
    """Why this scale reading must stop the takeoff, or None when it is fine."""
    weight = parcel_weight_kg(pwm)
    if weight is None:
        return f"Dock disconnected or scale not reporting (PWM: {pwm})"
    if pwm >= PWM_FULL_SCALE:
        return "Scale is at its 10 kg maximum, the real weight may be higher"
    if weight > max_parcel_kg:
        return f"Parcel weighs {weight:.2f} kg, the limit is {max_parcel_kg:.2f} kg"
    return None


def read_fresh_pwm(vehicle, timeout=6.0, sleep=time.sleep, clock=time.time):
    """
    Clear SERVO15 and return what the dock writes back, or 0 if it stays silent.

    The flight controller keeps the last value after the dock goes away, and a tared scale
    reads 1000 with no parcel, so an old value cannot be told from a live one by looking at it.
    Call this before SERVO16 goes to 2000: the dock stops sending the weight after that.
    """
    for _ in range(2):   # repeated in case one command is lost
        vehicle.set_servo(WEIGHT_CHANNEL, 0)
        sleep(0.2)
    sleep(1.6)           # outlast telemetry sent before the clear; the dock writes every 0.5 s
    end = clock() + timeout
    while clock() < end:
        pwm = getattr(vehicle, 'servo_15_pwm', 0) or 0
        if pwm >= PWM_EMPTY:
            return pwm
        sleep(0.2)
    return 0
