from pymavlink import mavutil
import math

class LatLng:
    def __init__(self, lat, lng):
        self.latitude = lat
        self.longitude = lng

class MissionItem:
    def __init__(self, seq, command_id, x, y, z, param1=0, param2=0, param3=0, param4=0, frame=3, current=0, autocontinue=1):
        self.seq = seq
        self.command_id = command_id
        self.frame = frame # 3 = MAV_FRAME_GLOBAL_RELATIVE_ALT
        self.x = x # lat
        self.y = y # lon
        self.z = z # alt
        self.param1 = param1
        self.param2 = param2
        self.param3 = param3
        self.param4 = param4
        self.current = current
        self.autocontinue = autocontinue

# Allowed ranges for values that arrive from the app. A mission outside them is refused
# instead of flown. DROP_DELAY must stay well under the flight controller's DISARM_DELAY
# (10 s): the drone sits landed and armed for that time, and if it disarms at the delivery
# point the mission cannot take off again.
MISSION_VALUE_LIMITS = {
    'TAKEOFF_ALT': (5.0, 120.0),
    'CRUISE_ALT': (5.0, 120.0),
    'UNLOAD_TAKEOFF_ALT': (2.0, 15.0),
    'UNLOAD_CLIMB_SPEED': (0.2, 2.0),
    'NORMAL_CLIMB_SPEED': (0.5, 5.0),
    'FLY_SPEED': (0.0, 15.0),          # 0 = keep the flight controller's WPNAV_SPEED
    'DROP_DELAY': (0.0, 6.0),
    'SERVO_NUM': (9, 16),             # AUX outputs only: 1-8 carry the motors
    'LID_UNLOCK_PWM': (800, 2200),
    'LID_LOCK_PWM': (800, 2200),
}
MAX_DELIVERY_DISTANCE_M = 5000.0
PAYLOAD_SERVO_CHANNEL_DEFAULT = 9


def payload_servo_channel():
    """FC output used as the payload lock/unlock signal (AUX 9-16, never a motor output)."""
    try:
        from core.config_manager import config_manager
        channel = int(config_manager.get("PAYLOAD_SERVO_CHANNEL", PAYLOAD_SERVO_CHANNEL_DEFAULT))
    except Exception:
        channel = PAYLOAD_SERVO_CHANNEL_DEFAULT
    if not 9 <= channel <= 16:
        print(f"[MISSION GENERATOR] [WARNING] PAYLOAD_SERVO_CHANNEL={channel} is a motor/main output; using {PAYLOAD_SERVO_CHANNEL_DEFAULT}.")
        channel = PAYLOAD_SERVO_CHANNEL_DEFAULT
    return channel


def validate_mission_values(values):
    """Cast and range-check mission values in place; raise ValueError when out of range."""
    for name, (low, high) in MISSION_VALUE_LIMITS.items():
        if name not in values:
            continue
        try:
            number = float(values[name])
        except (TypeError, ValueError):
            raise ValueError(f"{name} must be a number, got {values[name]!r}")
        if not math.isfinite(number) or not (low <= number <= high):
            raise ValueError(f"{name}={number:g} is outside the allowed range {low}-{high}")
        values[name] = int(round(number)) if isinstance(low, int) else number


def distance_m(a, b):
    """Great-circle distance in metres between two LatLng points."""
    lat1, lat2 = math.radians(a.latitude), math.radians(b.latitude)
    dlat = lat2 - lat1
    dlon = math.radians(b.longitude - a.longitude)
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * 6371000.0 * math.asin(math.sqrt(min(1.0, h)))


def validate_route(home, target):
    """Refuse missions without a real home fix or with an unreachable/invalid target."""
    for label, point in (('home', home), ('delivery', target)):
        if not isinstance(point, LatLng):
            raise ValueError(f"{label} location missing")
        try:
            lat, lon = float(point.latitude), float(point.longitude)
        except (TypeError, ValueError):
            raise ValueError(f"{label} location is not numeric")
        point.latitude, point.longitude = lat, lon
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise ValueError(f"{label} location ({lat}, {lon}) is out of range")
    if home.latitude == 0.0 and home.longitude == 0.0:
        raise ValueError("No GPS position for home: refusing to plan a mission from (0, 0)")
    dist = distance_m(home, target)
    if dist > MAX_DELIVERY_DISTANCE_M:
        raise ValueError(f"Delivery point is {dist:.0f} m away; limit is {MAX_DELIVERY_DISTANCE_M:.0f} m")


class TemplateCommand:
    def __init__(self, type_name, params=None):
        self.type = type_name
        self.params = params if params else {}

class DeliveryTemplate:
    def __init__(self, commands, default_values=None):
        self.commands = commands
        self.default_values = default_values if default_values else {}

    @staticmethod
    def get_default_template():
        return DeliveryTemplate(
            commands=[
                TemplateCommand('home', {'location': '{HOME_LOCATION}', 'alt': 0}),
                TemplateCommand('takeoff', {'alt': '{TAKEOFF_ALT}'}),
                TemplateCommand('changeSpeed', {'speed_type': 1, 'speed': '{FLY_SPEED}'}),
                TemplateCommand('waypoint', {
                    'location': '{DELIVERY_LOCATION}',
                    'alt': '{CRUISE_ALT}'
                }),
                TemplateCommand('land', {
                    'location': '{DELIVERY_LOCATION}'
                }),
                TemplateCommand('doSetServo', {
                    'servo': '{SERVO_NUM}',
                    'pwm': '{LID_UNLOCK_PWM}'
                }),
                TemplateCommand('delay', {
                    'seconds': '{DROP_DELAY}'
                }),
                # 1. Set slow climb speed for parcel unloading ascent
                TemplateCommand('changeSpeed', {
                    'speed_type': 2, # 2 = Climb Speed (Vertical m/s)
                    'speed': '{UNLOAD_CLIMB_SPEED}'
                }),
                # 2. Slow takeoff to 5m altitude (pulling lid open smoothly)
                TemplateCommand('takeoff', {'alt': '{UNLOAD_TAKEOFF_ALT}'}),
                # 3. Lock lid once parcel is clear at 5m
                TemplateCommand('doSetServo', {
                    'servo': '{SERVO_NUM}',
                    'pwm': '{LID_LOCK_PWM}'
                }),
                TemplateCommand('delay', {
                    'seconds': 3.0
                }),
                # 4. Restore normal climb speed and climb to cruise altitude
                TemplateCommand('changeSpeed', {
                    'speed_type': 2, # 2 = Climb Speed (Vertical m/s)
                    'speed': '{NORMAL_CLIMB_SPEED}'
                }),
                TemplateCommand('takeoff', {'alt': '{CRUISE_ALT}'}),
                TemplateCommand('rtl', {}),
            ],
            default_values={
                'TAKEOFF_ALT': 30.0,
                'CRUISE_ALT': 30.0,
                'UNLOAD_TAKEOFF_ALT': 5.0,
                'UNLOAD_CLIMB_SPEED': 0.5, # 0.5 m/s slow climb rate during parcel unloading
                'NORMAL_CLIMB_SPEED': 2.5, # 2.5 m/s normal climb rate
                'LID_UNLOCK_PWM': 1900,
                'LID_LOCK_PWM': 1000,
                'SERVO_NUM': payload_servo_channel(),
                'DROP_DELAY': 5.0,
                'FLY_SPEED': 0.0,
            }
        )

    def generate_mission(self, home_location, delivery_location, override_values=None):
        values = self.default_values.copy()
        if override_values:
            normalized_overrides = {}
            for k, v in override_values.items():
                if v is not None:
                    normalized_overrides[str(k).upper()] = v

            # 1. Cruise Altitude mapping
            for key in ['CRUISE_ALTITUDE', 'CRUISE_ALT', 'ALTITUDE', 'ALT']:
                if key in normalized_overrides:
                    try:
                        values['CRUISE_ALT'] = float(normalized_overrides[key])
                        break
                    except (ValueError, TypeError):
                        pass

            # 2. Takeoff Altitude mapping
            for key in ['TAKEOFF_ALTITUDE', 'TAKEOFF_ALT']:
                if key in normalized_overrides:
                    try:
                        values['TAKEOFF_ALT'] = float(normalized_overrides[key])
                        break
                    except (ValueError, TypeError):
                        pass
            if 'TAKEOFF_ALTITUDE' not in normalized_overrides and 'TAKEOFF_ALT' not in normalized_overrides:
                if 'CRUISE_ALT' in values:
                    values['TAKEOFF_ALT'] = values['CRUISE_ALT']

            # 3. Flight Speed mapping
            for key in ['FLY_SPEED', 'SPEED']:
                if key in normalized_overrides:
                    try:
                        values['FLY_SPEED'] = float(normalized_overrides[key])
                        break
                    except (ValueError, TypeError):
                        pass

            # 4. Drop Delay mapping
            for key in ['DROP_DELAY', 'DELAY']:
                if key in normalized_overrides:
                    try:
                        values['DROP_DELAY'] = float(normalized_overrides[key])
                        break
                    except (ValueError, TypeError):
                        pass

            # 5. Servo PWMs mapping
            if 'SERVO_OPEN_PWM' in normalized_overrides:
                values['LID_UNLOCK_PWM'] = normalized_overrides['SERVO_OPEN_PWM']
            elif 'LID_UNLOCK_PWM' in normalized_overrides:
                values['LID_UNLOCK_PWM'] = normalized_overrides['LID_UNLOCK_PWM']

            if 'SERVO_CLOSE_PWM' in normalized_overrides:
                values['LID_LOCK_PWM'] = normalized_overrides['SERVO_CLOSE_PWM']
            elif 'LID_LOCK_PWM' in normalized_overrides:
                values['LID_LOCK_PWM'] = normalized_overrides['LID_LOCK_PWM']

            if 'SERVO_NUM' in normalized_overrides:
                values['SERVO_NUM'] = normalized_overrides['SERVO_NUM']

            for k, v in normalized_overrides.items():
                if k in values and k not in ['CRUISE_ALT', 'TAKEOFF_ALT', 'LID_UNLOCK_PWM', 'LID_LOCK_PWM', 'SERVO_NUM', 'FLY_SPEED', 'DROP_DELAY']:
                    values[k] = v

        if 'SERVO_NUM' not in values:
            values['SERVO_NUM'] = payload_servo_channel()

        validate_mission_values(values)
        validate_route(home_location, delivery_location)

        print(f"[MISSION GENERATOR] Configured: Takeoff Alt={values.get('TAKEOFF_ALT')}m, Cruise Alt={values.get('CRUISE_ALT')}m, Speed={values.get('FLY_SPEED')}m/s, Drop Delay={values.get('DROP_DELAY')}s, Servo={values.get('SERVO_NUM')}")

        mission_items = []
        seq = 0
        last_nav_location = home_location
        first_executable_seq = 1
        
        # MAVLink Command Mapping
        CMD_MAP = {
            'home': mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, # 16
            'waypoint': mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, # 16
            'takeoff': mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, # 22
            'land': mavutil.mavlink.MAV_CMD_NAV_LAND, # 21
            'rtl': mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, # 20
            'doSetServo': mavutil.mavlink.MAV_CMD_DO_SET_SERVO, # 183
            'delay': mavutil.mavlink.MAV_CMD_NAV_DELAY, # 93
            'changeSpeed': mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, # 178
        }

        for cmd in self.commands:
            command_id = CMD_MAP.get(cmd.type, 16)
            
            # Init params
            p1, p2, p3, p4 = 0.0, 0.0, 0.0, 0.0
            x, y, z = 0.0, 0.0, 0.0
            
            # 1. Substitute variables logic
            temp_params = {} 
            for key, value in cmd.params.items():
                final_val = value
                if isinstance(value, str) and value.startswith('{') and value.endswith('}'):
                    var_name = value[1:-1]
                    if var_name == 'HOME_LOCATION' and home_location:
                        final_val = home_location
                    elif var_name == 'DELIVERY_LOCATION' and delivery_location:
                        final_val = delivery_location
                    elif var_name in values:
                        final_val = values[var_name]
                    else:
                         final_val = 0 # Default if missing
                temp_params[key] = final_val

            # 2. Map params to MAVLink fields
            # Positional params depends on command type
            
            if cmd.type in ['home', 'waypoint', 'land']:
                loc = temp_params.get('location')
                if isinstance(loc, LatLng):
                    x = loc.latitude
                    y = loc.longitude
                    last_nav_location = loc
                z = float(temp_params.get('alt', 0))
                
            elif cmd.type == 'takeoff':
                loc = temp_params.get('location', last_nav_location)
                # For Copter, NAV_TAKEOFF should climb from the current position.
                # Sending 0/0 avoids ArduPilot storing it as a normal waypoint.
                if seq != 0 and isinstance(loc, LatLng):
                    x = loc.latitude
                    y = loc.longitude
                z = float(temp_params.get('alt', 0))
                
            elif cmd.type == 'doSetServo':
                p1 = float(temp_params.get('servo', 0))
                p2 = float(temp_params.get('pwm', 0))
                
            elif cmd.type == 'delay':
                p1 = float(temp_params.get('seconds', 0))

            elif cmd.type == 'changeSpeed':
                speed = float(temp_params.get('speed', 0))
                speed_type = float(temp_params.get('speed_type', 1)) # 0/1 = Groundspeed, 2 = Climb Speed, 3 = Descent Speed
                if speed <= 0 and speed_type in (0, 1):
                    continue
                p1 = speed_type
                p2 = speed
                p3 = -1.0 # -1 indicates no change to throttle. 0.0 would kill the motors!

            # Create Item
            item = MissionItem(
                seq=seq,
                command_id=command_id,
                x=x, y=y, z=z,
                param1=p1, param2=p2, param3=p3, param4=p4,
                frame=(
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                    if command_id in [
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                        mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                        mavutil.mavlink.MAV_CMD_NAV_LAND,
                    ]
                    else mavutil.mavlink.MAV_FRAME_MISSION
                ),
                current=1 if seq == first_executable_seq else 0
            )
            mission_items.append(item)
            seq += 1

        if len(mission_items) < 2 or mission_items[0].command_id != mavutil.mavlink.MAV_CMD_NAV_WAYPOINT:
            raise ValueError("Generated mission must include ArduPilot home item at seq 0")
        if mission_items[1].command_id != mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            raise ValueError("Generated mission executable seq 1 must be MAV_CMD_NAV_TAKEOFF")

        return mission_items
