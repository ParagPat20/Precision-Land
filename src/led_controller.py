import time
import threading

try:
    from core.config_manager import config_manager as _config
except Exception:  # standalone use (e.g. the --buzzer demo run from another directory)
    _config = None


def _param(name, default):
    if _config is None:
        return default
    try:
        return float(_config.get(name, default))
    except Exception:
        return default


# Parking-sensor style proximity beeps: same pitch throughout, gaps shrink as the ground
# gets closer, then one continuous tone.
PROX_TONE_HZ = 1760     # A6
PROX_BEEP_S = 0.08
PROX_GAP_FAR_S = 0.8    # gap at PROX_BEEP_START_M
PROX_GAP_NEAR_S = 0.05  # gap just above PROX_BEEP_SOLID_M


def proximity_gap(dist, start_m, solid_m):
    """Silence between beeps for a height above ground: None = no beeping, 0 = continuous.
    The gap shrinks in step with the distance, like a car's parking sensor."""
    if dist is None or dist >= start_m:
        return None
    if dist <= solid_m:
        return 0.0
    frac = (dist - solid_m) / max(1e-6, start_m - solid_m)   # 1 far .. 0 near
    return PROX_GAP_NEAR_S + (PROX_GAP_FAR_S - PROX_GAP_NEAR_S) * frac


def buzzer_enabled():
    """BUZZER_ENABLED from the WebTools parameters (default on)."""
    if _config is None:
        return True
    try:
        return bool(_config.get("BUZZER_ENABLED", True))
    except Exception:
        return True
import board
import neopixel

# LED strip configuration
# GPIO 10 (header pin 19) used to drive the left ring; it now switches the rear light
# through a MOSFET (see RearLight below).
S2_PIN         = board.D18    # Right Ring
S3_PIN         = board.D12    # Eyes
RING_COUNT     = 8
EYE_COUNT      = 21           # Total pixels: 11 (Eyes) + 4 (Sides) + 6 (Box)
LED_BRIGHTNESS = 0.9          # Set to 0.0 to 1.0
LED_ORDER      = neopixel.GRB  # Standard for WS2812B

# GPIO 12 strip (eyes, sides, box): one steady colour at full brightness in every state.
GPIO12_COLOR      = (0, 255, 170)   # teal
GPIO12_BRIGHTNESS = 1.0


class _SolidStrip:
    """Wraps a NeoPixel strip so it always shows one colour: the state animations can keep
    writing pixels and calling fill()/show(), but show() always paints GPIO12_COLOR."""

    def __init__(self, strip, color):
        self._strip = strip
        self._color = color

    def __setitem__(self, index, value):
        pass

    def __getitem__(self, index):
        return self._color

    def __len__(self):
        return len(self._strip)

    def fill(self, value):
        pass

    def show(self):
        self._strip.fill(self._color)
        self._strip.show()


# Colors (R, G, B) Tuples
RED     = (255, 0, 0)
GREEN   = (0, 255, 0)
BLUE    = (0, 0, 255)
YELLOW  = (255, 255, 0)
PURPLE  = (128, 0, 128)
OFF     = (0, 0, 0)

def wheel(pos):
    """Input a value 0 to 255 to get a color value. The colours are a transition r - g - b - back to r."""
    if pos < 0 or pos > 255:
        return (0, 0, 0)
    if pos < 85:
        return (255 - pos * 3, pos * 3, 0)
    if pos < 170:
        pos -= 85
        return (0, 255 - pos * 3, pos * 3)
    pos -= 170
    return (pos * 3, 0, 255 - pos * 3)

REAR_LIGHT_GPIO = 10      # BCM number, header pin 19; gate of the rear-light MOSFET
REAR_LIGHT_PWM_HZ = 500

# Strobe styles: (start, length) of each flash in seconds from the start of a cycle.
REAR_STROBES = {
    "single_strobe": [(0.0, 0.08)],
    "double_strobe": [(0.0, 0.06), (0.18, 0.06)],
    "triple_strobe": [(0.0, 0.05), (0.13, 0.05), (0.26, 0.05)],
}


def rear_level(style, t, period):
    """Brightness factor 0..1 for a style at time t (s)."""
    import math
    phase = (t % period) / period
    if style == "off":
        return 0.0
    if style == "steady":
        return 1.0
    if style == "blink":
        return 1.0 if phase < 0.5 else 0.0
    if style == "breathe":
        return (1 - math.cos(2 * math.pi * phase)) / 2
    flashes = REAR_STROBES.get(style, REAR_STROBES["double_strobe"])
    span = flashes[-1][0] + flashes[-1][1]
    scale = min(1.0, 0.8 * period / span)   # fast speeds squeeze the flashes to fit the cycle
    tc = t % period
    return 1.0 if any(s * scale <= tc < (s + n) * scale for s, n in flashes) else 0.0


class RearLight(threading.Thread):
    """Rear light on GPIO 10 through a MOSFET. Style, speed and brightness come from the
    WebTools parameters REAR_LIGHT_STYLE / _SPEED / _BRIGHTNESS and apply immediately.
    Timed in its own 10 ms loop so short strobe flashes stay even."""

    def __init__(self, gpio=REAR_LIGHT_GPIO):
        super().__init__(daemon=True)
        import lgpio
        self._lg = lgpio
        self.gpio = gpio
        self.handle = None
        self._is_on = None
        self._stop = threading.Event()
        last_err = None
        for chip in (0, 4):
            try:
                h = lgpio.gpiochip_open(chip)
            except Exception as e:
                last_err = e
                continue
            try:
                lgpio.gpio_claim_output(h, gpio, 0)
                self.handle = h
                break
            except Exception as e:
                last_err = e
                lgpio.gpiochip_close(h)
        if self.handle is None:
            raise RuntimeError(f"cannot claim GPIO {gpio}: {last_err}")
        self.start()

    def _set(self, duty):
        """duty in whole percent: 0 = off, 100 = fully on, between = PWM."""
        if duty == self._is_on:
            return
        pwm_running = self._is_on is not None and 0 < self._is_on < 100
        self._is_on = duty
        if 0 < duty < 100:
            self._lg.tx_pwm(self.handle, self.gpio, REAR_LIGHT_PWM_HZ, float(duty))
            return
        # tx_pwm(0, 0) is only valid while PWM is running ('bad PWM micros' otherwise)
        if pwm_running:
            self._lg.tx_pwm(self.handle, self.gpio, 0, 0)
        self._lg.gpio_write(self.handle, self.gpio, 1 if duty >= 100 else 0)

    @staticmethod
    def _settings():
        style = "double_strobe"
        if _config is not None:
            try:
                style = str(_config.get("REAR_LIGHT_STYLE", style)).strip().lower()
            except Exception:
                pass
        speed = min(300.0, max(10.0, _param("REAR_LIGHT_SPEED", 60.0)))
        bright = min(100.0, max(0.0, _param("REAR_LIGHT_BRIGHTNESS", 75.0)))
        return style, 60.0 / speed, bright

    def run(self):
        style, period, bright = self._settings()
        next_read = 0.0
        while not self._stop.is_set():
            now = time.time()
            try:
                if now >= next_read:
                    style, period, bright = self._settings()
                    next_read = now + 0.5
                self._set(int(round(bright * rear_level(style, now, period))))
            except Exception as e:
                print(f"[LED] Rear light error: {e}")
                time.sleep(1)
            time.sleep(0.01)

    def close(self):
        self._stop.set()
        if self.is_alive():
            self.join(timeout=0.5)
        try:
            self._set(0)
            self._lg.gpio_free(self.handle, self.gpio)
            self._lg.gpiochip_close(self.handle)
        except Exception:
            pass


class DroneLEDController(threading.Thread):
    # States
    STATE_DISARMED       = "DISARMED"
    STATE_ARMED_GROUND   = "ARMED_GROUND"
    STATE_FLYING         = "FLYING"
    STATE_PRECISION_LAND = "PRECISION_LAND"
    STATE_LAND           = "LAND"
    STATE_RTL            = "RTL"
    STATE_BAT_FAILSAFE   = "BAT_FAILSAFE"
    STATE_FAILSAFE       = "FAILSAFE"
    STATE_CRASH          = "CRASH"

    def __init__(self):
        super().__init__()
        self.daemon = True
        self.stop_event = threading.Event()
        self.current_state = self.STATE_DISARMED
        self.lock = threading.Lock()
        # Prevent concurrent access to NeoPixel C-extension objects.
        # Only one thread should touch `fill()`, pixel assignment, or `show()` at a time.
        self.strip_lock = threading.Lock()
        # State changes can request an immediate clear on the next LED loop tick.
        self._clear_requested = False
        
        # Initialize Strips
        try:
            # S1 (GPIO 10) is the rear light now, not a ring
            self.left_ring = None
            # S2: Right Ring
            self.right_ring = neopixel.NeoPixel(S2_PIN, RING_COUNT, brightness=LED_BRIGHTNESS, auto_write=False, pixel_order=LED_ORDER)
            # S3: Eyes
            self.eyes = _SolidStrip(neopixel.NeoPixel(S3_PIN, EYE_COUNT, brightness=GPIO12_BRIGHTNESS,
                                                      auto_write=False, pixel_order=LED_ORDER), GPIO12_COLOR)
            self.strips = [self.right_ring, self.eyes]
        except Exception as e:
            print(f"[LED] Error initializing NeoPixels: {e}")
            self.left_ring = self.right_ring = self.eyes = None
            self.strips = []

        try:
            self.rear = RearLight()
        except Exception as e:
            print(f"[LED] Error initializing rear light on GPIO {REAR_LIGHT_GPIO}: {e}")
            self.rear = None
            
        # Segments for Eyes and Sides
        self.eye_left_indices = [0, 1, 2, 3, 4, 5]
        self.eye_right_indices = [6, 7, 8, 9, 10]
        self.sides_indices = [11, 12, 13, 14]
        self.box_indices = [15, 16, 17, 18, 19, 20]

    def set_state(self, new_state):
        ground = [DroneLEDController.STATE_DISARMED]
        with self.lock:
            was = self.current_state
        if was != new_state:
            if was in ground and new_state == DroneLEDController.STATE_ARMED_GROUND:
                self.play("ARMED")
            elif new_state in ground and was in [DroneLEDController.STATE_ARMED_GROUND,
                                                 DroneLEDController.STATE_FLYING,
                                                 DroneLEDController.STATE_PRECISION_LAND,
                                                 DroneLEDController.STATE_LAND,
                                                 DroneLEDController.STATE_RTL]:
                self.play("DISARMED")
        with self.lock:
            if self.current_state != new_state:
                self.current_state = new_state
                # Don't touch hardware from outside the LED thread.
                # Request a clear that will be executed safely inside `run()`.
                self._clear_requested = True

    def get_state(self):
        with self.lock:
            return self.current_state

    def clear_all(self):
        with self.strip_lock:
            for strip in self.strips:
                if strip:
                    strip.fill(OFF)
                    strip.show()

    def show_all(self):
        with self.strip_lock:
            for strip in self.strips:
                if strip:
                    strip.show()

    def _get_breathe_color(self, base_color, phase):
        # phase varies 0 to 1
        import math
        brightness = (math.sin(phase * 2 * math.pi) + 1) / 2 # 0 to 1
        # Apply brightness (minimum 10% to prevent total off)
        factor = 0.1 + (brightness * 0.9)
        return (int(base_color[0] * factor), int(base_color[1] * factor), int(base_color[2] * factor))

    def run(self):
        print("[LED] Controller started with Multi-Pin support")
        
        last_time = time.time()
        phase = 0.0
        
        while not self.stop_event.is_set():
            state = self.get_state()
            now = time.time()
            dt = now - last_time
            last_time = now
            
            if not self.strips:
                time.sleep(1)
                continue

            # Update animation phase (0 to 1 cycle)
            phase = (phase + dt) % 2.0 # 2 second cycle for defaults

            # Apply any pending "clear" requests caused by state transitions.
            # This keeps all NeoPixel IO inside this thread, preventing crashes in rpi_ws281x.
            if self._clear_requested:
                with self.lock:
                    self._clear_requested = False
                self.clear_all()
            
            if state == self.STATE_DISARMED:
                # Breathing BLUE on left and right rings (only indices 0, 1, 6, 7)
                # Indices 2, 3, 4, 5 are constant 50% White
                breathe_phase = (now % 2.0) / 2.0
                ring_color = self._get_breathe_color(BLUE, breathe_phase)
                dim_white = (127, 127, 127)
                
                with self.strip_lock:
                    if self.left_ring:
                        for i in [0, 1, 6, 7]:
                            self.left_ring[i] = ring_color
                        for i in [2, 3, 4, 5]:
                            self.left_ring[i] = dim_white
                            
                    if self.right_ring:
                        for i in [0, 1, 6, 7]:
                            self.right_ring[i] = ring_color
                        for i in [2, 3, 4, 5]:
                            self.right_ring[i] = dim_white
                    
                    if self.eyes:
                        # Breathing BLUE on Front Eyes (first 11 pixels)
                        for i in range(11):
                            self.eyes[i] = ring_color
                        
                        # Breathing RED on Sides (next 4 pixels)
                        side_breathe = self._get_breathe_color(RED, breathe_phase)
                        for i in range(11, 15):
                            self.eyes[i] = side_breathe
                        
                        # Box LEDs breathe White (last 6 pixels)
                        box_breathe = self._get_breathe_color((255, 255, 255), breathe_phase)
                        for i in range(15, 21):
                            self.eyes[i] = box_breathe
                    
                    if self.left_ring: self.left_ring.show()
                    if self.right_ring: self.right_ring.show()
                    if self.eyes: self.eyes.show()
                time.sleep(0.05)

            elif state in [self.STATE_ARMED_GROUND, self.STATE_FLYING]:
                # Flash Red (Left) and Green (Right) on indices 0, 1, 6, 7 - 2Hz (0.5s cycle)
                # Indices 2, 3, 4, 5 are constant 50% White
                is_on = (now % 0.5) < 0.25
                breathe_phase = (now % 2.0) / 2.0
                dim_white = (127, 127, 127)
                flash_left = RED if is_on else OFF
                flash_right = GREEN if is_on else OFF
                
                with self.strip_lock:
                    if self.left_ring:
                        for i in [0, 1, 6, 7]:
                            self.left_ring[i] = flash_left
                        for i in [2, 3, 4, 5]:
                            self.left_ring[i] = dim_white
                            
                    if self.right_ring:
                        for i in [0, 1, 6, 7]:
                            self.right_ring[i] = flash_right
                        for i in [2, 3, 4, 5]:
                            self.right_ring[i] = dim_white
                            
                    # Eyes & Sides: Keeping purple as flight indicator (flashing with flash rate)
                    if self.eyes:
                        eyes_color = PURPLE if is_on else OFF
                        for i in range(15):
                            self.eyes[i] = eyes_color
                    
                    # Box LEDs breathe White
                    if self.eyes:
                        box_breathe = self._get_breathe_color((255, 255, 255), breathe_phase)
                        for i in range(15, 21):
                            self.eyes[i] = box_breathe
                            
                    if self.left_ring: self.left_ring.show()
                    if self.right_ring: self.right_ring.show()
                    if self.eyes: self.eyes.show()
                time.sleep(0.05)

            elif state in [self.STATE_PRECISION_LAND, self.STATE_LAND, self.STATE_RTL]:
                # Chaser Red (Left) and Green (Right)
                # 8 LEDs, cycle every 0.8s
                chaser_idx = int((now % 0.8) / 0.1) % 8
                breathe_phase = (now % 2.0) / 2.0
                
                with self.strip_lock:
                    if self.left_ring:
                        self.left_ring.fill(OFF)
                        self.left_ring[chaser_idx] = RED
                    if self.right_ring:
                        self.right_ring.fill(OFF)
                        self.right_ring[chaser_idx] = GREEN
                    if self.eyes:
                        # Steady yellow for landing/RTL indicators on Eyes & Sides
                        for i in range(15):
                            self.eyes[i] = YELLOW
                        # Box LEDs breathe White
                        box_breathe = self._get_breathe_color((255, 255, 255), breathe_phase)
                        for i in range(15, 21):
                            self.eyes[i] = box_breathe
                            
                    if self.left_ring: self.left_ring.show()
                    if self.right_ring: self.right_ring.show()
                    if self.eyes: self.eyes.show()
                time.sleep(0.05)

            elif state == self.STATE_FAILSAFE:
                # Fast Flash RED on all - 5Hz
                is_on = (now % 0.2) < 0.1
                color = RED if is_on else OFF
                with self.strip_lock:
                    if self.left_ring: self.left_ring.fill(color)
                    if self.right_ring: self.right_ring.fill(color)
                    if self.eyes:
                        # Eyes, Sides, and Box flash RED
                        for i in range(21):
                            self.eyes[i] = color
                            
                    if self.left_ring: self.left_ring.show()
                    if self.right_ring: self.right_ring.show()
                    if self.eyes: self.eyes.show()
                time.sleep(0.02)

            elif state == self.STATE_BAT_FAILSAFE:
                # Oscillate Red/Blue quickly
                is_red = (now % 0.4) < 0.2
                color = RED if is_red else BLUE
                with self.strip_lock:
                    if self.left_ring: self.left_ring.fill(color)
                    if self.right_ring: self.right_ring.fill(color)
                    if self.eyes:
                        # Eyes, Sides, and Box oscillate Red/Blue
                        for i in range(21):
                            self.eyes[i] = color
                    if self.left_ring: self.left_ring.show()
                    if self.right_ring: self.right_ring.show()
                    if self.eyes: self.eyes.show()
                time.sleep(0.05)

            elif state == self.STATE_CRASH:
                # Solid RED on all (Crash indicator)
                with self.strip_lock:
                    if self.left_ring: self.left_ring.fill(RED)
                    if self.right_ring: self.right_ring.fill(RED)
                    if self.eyes:
                        # Eyes, Sides, and Box solid RED
                        for i in range(21):
                            self.eyes[i] = RED
                    if self.left_ring: self.left_ring.show()
                    if self.right_ring: self.right_ring.show()
                    if self.eyes: self.eyes.show()
                time.sleep(0.05)
            
            else:
                self.clear_all()
                time.sleep(0.1)
                
    def stop(self):
        self.stop_event.set()
        if self.is_alive():
            self.join(timeout=1.0)
        self.clear_all()
        if self.rear:
            self.rear.close()


def run_rear_test(seconds=10):
    """Run the rear flasher alone. The drone service must be stopped first (it owns GPIO 10)."""
    rear = RearLight()
    try:
        style, period, bright = rear._settings()
        print(f"Rear light on GPIO {REAR_LIGHT_GPIO}: {style}, {60 / period:.0f}/min, {bright:.0f}% for {seconds} s")
        time.sleep(seconds)
    finally:
        rear.close()
        print("Rear light off")

# --- Buzzer Alarm Controller ---
ALARM_PIN = board.D23
ALARM_GPIO = 23   # BCM number, physical header pin 16 (drives the buzzer through a MOSFET)

# Note frequencies (Hz). The SFM-27 is an active buzzer: square-wave PWM at these
# frequencies gates its own oscillator, which is what gives the notes their pitch.
_C5, _D5, _E5, _G5, _A5 = 523, 587, 659, 784, 880
_C6, _D6, _E6, _G6, _A6 = 1047, 1175, 1319, 1568, 1760
_C7 = 2093

# Sound cues: lists of (frequency in Hz, seconds). Frequency 0 is a rest.
BUZZER_CUES = {
    # Every service is up (FC link, camera, stream, Firebase): rising fanfare.
    "STARTUP": [(_G5, .12), (_C6, .12), (_E6, .12), (_G6, .22), (0, .07),
                (_E6, .12), (_G6, .12), (_C7, .45)],
    "MISSION_RECEIVED": [(_C6, .09), (0, .05), (_G6, .14)],           # ding-dong up
    "MISSION_START":    [(_C6, .1), (_E6, .1), (_G6, .1), (_C7, .3)],  # rising run
    "MISSION_COMPLETE": [(_G6, .12), (_E6, .12), (_G6, .12), (0, .05),
                         (_C7, .4)],                                    # cheerful
    "MISSION_FAILED":   [(_A5, .3), (0, .08), (_D5, .55)],               # falling, sad
    "MISSION_ABORTED":  [(_C7, .12), (_G6, .12), (_E6, .12), (_C6, .35)],  # falling run
    "COMMAND_OK":       [(_G6, .08)],                                   # short chirp
    "COMMAND_REJECTED": [(_D5, .15), (0, .1), (_D5, .15)],              # two low buzzes
    "ARMED":            [(_C7, .1), (0, .08), (_C7, .1)],               # two high pips
    "DISARMED":         [(_C7, .1), (_C6, .3)],                         # high then low
    "OVERHEAT":         [(_A6, .12), (_E6, .12), (_A6, .12), (_E6, .12),
                         (_A6, .12), (_E6, .25)],                       # siren warble
}


# Manual test-flying modes: no takeoff or landing-proximity beeps here (alarms, cues and
# arm/disarm sounds still play).
QUIET_FLIGHT_MODES = {"STABILIZE", "LOITER", "ALT_HOLD", "POSHOLD"}


class _BuzzerPin:
    """GPIO 23 through lgpio: plain on/off for the alarms and PWM tones for the cues."""

    def __init__(self, gpio=ALARM_GPIO):
        import lgpio
        self._lg = lgpio
        self.gpio = gpio
        self.handle = None
        self._pwm_on = False
        last_err = None
        # Pi 5 on current kernels: gpiochip0 is the RP1 header chip (older kernels: 4).
        for chip in (0, 4):
            try:
                h = lgpio.gpiochip_open(chip)
            except Exception as e:
                last_err = e
                continue
            try:
                lgpio.gpio_claim_output(h, gpio, 0)
                self.handle = h
                break
            except Exception as e:
                last_err = e
                lgpio.gpiochip_close(h)
        if self.handle is None:
            raise RuntimeError(f"cannot claim GPIO {gpio}: {last_err}")

    def _stop_pwm(self):
        if self._pwm_on:
            self._lg.tx_pwm(self.handle, self.gpio, 0, 0)
            self._pwm_on = False

    @property
    def value(self):
        return bool(self._lg.gpio_read(self.handle, self.gpio))

    @value.setter
    def value(self, on):
        self._stop_pwm()
        self._lg.gpio_write(self.handle, self.gpio, 1 if on else 0)

    def tone(self, freq_hz):
        """Square wave at freq_hz (0 = silent)."""
        if freq_hz <= 0:
            self.value = False
            return
        self._lg.tx_pwm(self.handle, self.gpio, float(freq_hz), 50.0)
        self._pwm_on = True

    def close(self):
        try:
            self.value = False
            self._lg.gpio_free(self.handle, self.gpio)
            self._lg.gpiochip_close(self.handle)
        except Exception:
            pass


class DroneAlarmController(threading.Thread):
    def __init__(self):
        super().__init__()
        self.daemon = True
        self.stop_event = threading.Event()
        self.current_state = DroneLEDController.STATE_DISARMED
        self.current_alt = 0.0
        self.ground_dist = None      # LiDAR height above ground (m), None if no fresh reading
        self.armed = False           # proximity beeps only while armed
        self.takeoff_until = 0.0
        self.buzzer_is_high = False
        self.next_toggle_time = 0.0
        self.last_buzzer_reason = None
        self.lock = threading.Lock()
        self.failsafe_start_time = 0.0
        self.flight_mode = ""        # FC mode name, for QUIET_FLIGHT_MODES
        self.cue_queue = []          # names from BUZZER_CUES, played in order
        self.last_cue = (None, 0.0)  # (name, time) to drop duplicates

        try:
            self.buzzer = _BuzzerPin(ALARM_GPIO)
        except Exception as e:
            print(f"[ALARM] Error initializing Buzzer on GPIO {ALARM_GPIO}: {e}")
            self.buzzer = None

    def set_mode(self, mode_name):
        with self.lock:
            self.flight_mode = str(mode_name or "").upper()

    def _quiet_mode(self):
        with self.lock:
            return self.flight_mode in QUIET_FLIGHT_MODES

    def play(self, cue):
        """Queue a named sound cue (see BUZZER_CUES). Alarms always take priority."""
        if cue not in BUZZER_CUES:
            print(f"[ALARM] Unknown buzzer cue: {cue}")
            return
        with self.lock:
            now = time.time()
            # Several code paths can report the same event (e.g. an abort): play it once.
            if self.last_cue[0] == cue and now - self.last_cue[1] < 2.0:
                return
            self.last_cue = (cue, now)
            if len(self.cue_queue) < 4:
                self.cue_queue.append(cue)
        print(f"[ALARM] Buzzer cue: {cue}")

    def _alarm_active(self):
        state = self.get_state()
        if state == DroneLEDController.STATE_CRASH:
            return True
        if state in [DroneLEDController.STATE_FAILSAFE, DroneLEDController.STATE_BAT_FAILSAFE]:
            return time.time() - self.failsafe_start_time < 10.0
        return False

    def _play_cue(self, cue):
        """Play one cue; stops early if an alarm starts or the controller stops."""
        for freq, dur in BUZZER_CUES[cue]:
            if self.stop_event.is_set() or self._alarm_active() or not buzzer_enabled():
                break
            self.buzzer.tone(freq)
            end = time.time() + dur
            while time.time() < end:
                time.sleep(min(0.02, max(0.0, end - time.time())))
        self.buzzer.value = False
        self.buzzer_is_high = False
        self.next_toggle_time = 0.0

    def set_state(self, new_state):
        with self.lock:
            # Trigger takeoff buzzer for 5 seconds when transitioning to STATE_FLYING from GROUND/DISARMED
            if new_state == DroneLEDController.STATE_FLYING and self.current_state in [
                DroneLEDController.STATE_DISARMED,
                DroneLEDController.STATE_ARMED_GROUND
            ] and self.flight_mode not in QUIET_FLIGHT_MODES:
                self.takeoff_until = time.time() + 5.0
                self._set_buzzer_reason("takeoff: transitioned from ground/disarmed to flying")
            
            # Reset takeoff timer if disarmed
            if new_state == DroneLEDController.STATE_DISARMED:
                self.takeoff_until = 0.0
                self._set_buzzer_reason(None)
                
            # If entering a failsafe state, record start time for a 10s maximum beeping cap
            if new_state in [DroneLEDController.STATE_FAILSAFE, DroneLEDController.STATE_BAT_FAILSAFE] and self.current_state not in [DroneLEDController.STATE_FAILSAFE, DroneLEDController.STATE_BAT_FAILSAFE]:
                self.failsafe_start_time = time.time()
                
            self.current_state = new_state

    def _set_buzzer_reason(self, reason):
        if reason == self.last_buzzer_reason:
            return
        self.last_buzzer_reason = reason
        if reason:
            print(f"[ALARM] Buzzer active: {reason}")
        else:
            print("[ALARM] Buzzer inactive")

    def get_state(self):
        with self.lock:
            return self.current_state

    def set_altitude(self, alt):
        with self.lock:
            self.current_alt = alt

    def get_altitude(self):
        with self.lock:
            return self.current_alt

    def set_armed(self, armed):
        with self.lock:
            self.armed = bool(armed)

    def is_armed(self):
        with self.lock:
            return self.armed

    def set_ground_distance(self, dist):
        with self.lock:
            self.ground_dist = dist

    def get_ground_distance(self):
        """LiDAR height above ground if fresh, else the barometer's relative altitude."""
        with self.lock:
            return self.ground_dist if self.ground_dist is not None else self.current_alt

    def run(self):
        print("[ALARM] Controller started on GPIO 23")
        while not self.stop_event.is_set():
            state = self.get_state()
            now = time.time()
            
            if not self.buzzer:
                time.sleep(1)
                continue

            # Muted from WebTools (BUZZER_ENABLED): stay silent and drop pending sounds.
            if not buzzer_enabled():
                with self.lock:
                    self.cue_queue.clear()
                    self.takeoff_until = 0.0
                self.buzzer.value = False
                self.buzzer_is_high = False
                self.next_toggle_time = 0.0
                self._set_buzzer_reason("muted (BUZZER_ENABLED off)")
                time.sleep(0.2)
                continue

            # 1. Crash Alarm (Highest Priority)
            if state == DroneLEDController.STATE_CRASH:
                self._set_buzzer_reason("crash alarm state")
                cycle_time = 0.3
                is_high = (now % cycle_time) < 0.2
                self.buzzer.value = is_high
                self.buzzer_is_high = is_high
                self.next_toggle_time = 0.0
                time.sleep(0.05)

            # 2. Failsafe Alarms (capped at 10 seconds per event)
            elif state in [DroneLEDController.STATE_FAILSAFE, DroneLEDController.STATE_BAT_FAILSAFE]:
                failsafe_elapsed = now - self.failsafe_start_time
                if failsafe_elapsed < 10.0:
                    if state == DroneLEDController.STATE_BAT_FAILSAFE:
                        self._set_buzzer_reason("battery failsafe alarm active")
                    else:
                        self._set_buzzer_reason("failsafe alarm active")
                    cycle_time = 0.4
                    is_high = (now % cycle_time) < 0.1
                    self.buzzer.value = is_high
                    self.buzzer_is_high = is_high
                    self.next_toggle_time = 0.0
                    time.sleep(0.05)
                else:
                    self.buzzer.value = False
                    self.buzzer_is_high = False
                    self._set_buzzer_reason("failsafe alarm - beeping timed out (10s reached)")
                    time.sleep(0.1)

            # 3. Sound cues (startup melody, mission events)
            elif self.cue_queue:
                with self.lock:
                    cue = self.cue_queue.pop(0) if self.cue_queue else None
                if cue:
                    self._set_buzzer_reason(f"cue {cue}")
                    self._play_cue(cue)

            # 4. Takeoff Sequence (5 seconds fast beep)
            elif self.takeoff_until > now and not self._quiet_mode():
                self._set_buzzer_reason("takeoff: 5 second fast beep window")
                cycle_time = 0.2
                is_high = (now % cycle_time) < 0.1
                self.buzzer.value = is_high
                self.buzzer_is_high = is_high
                self.next_toggle_time = 0.0
                time.sleep(0.05)

            # 5. Landing/RTL ground-proximity beeps, car parking-sensor style
            elif state in [DroneLEDController.STATE_PRECISION_LAND, DroneLEDController.STATE_LAND, DroneLEDController.STATE_RTL]:
                dist = self.get_ground_distance()
                gap = proximity_gap(dist, _param("PROX_BEEP_START_M", 4.0), _param("PROX_BEEP_SOLID_M", 0.5))
                # Disarmed on the ground in LAND/RTL/GUIDED mode (or with the pad in view) is not
                # a landing: stay quiet, or the short LiDAR reading gives a continuous tone.
                if gap is not None and self.is_armed() and not self._quiet_mode():
                    if gap == 0.0:
                        self._set_buzzer_reason("ground proximity: continuous tone")
                        if not self.buzzer_is_high:
                            self.buzzer.tone(PROX_TONE_HZ)
                            self.buzzer_is_high = True
                        self.next_toggle_time = 0.0
                    else:
                        self._set_buzzer_reason("ground proximity beeps")
                        if now >= self.next_toggle_time:
                            if self.buzzer_is_high:
                                self.buzzer.value = False
                                self.buzzer_is_high = False
                                self.next_toggle_time = now + gap
                            else:
                                self.buzzer.tone(PROX_TONE_HZ)
                                self.buzzer_is_high = True
                                self.next_toggle_time = now + PROX_BEEP_S
                        elif not self.buzzer_is_high and self.next_toggle_time - now > gap:
                            # Got closer during a long gap: cut it short.
                            self.next_toggle_time = now + gap
                    time.sleep(0.01)
                else:
                    self.buzzer.value = False
                    self.buzzer_is_high = False
                    self.next_toggle_time = 0.0
                    self._set_buzzer_reason(None)
                    time.sleep(0.1)

            else:
                self.buzzer.value = False
                self.buzzer_is_high = False
                self.next_toggle_time = 0.0
                self._set_buzzer_reason(None)
                time.sleep(0.1)

    def stop(self):
        self.stop_event.set()
        # Join first: the loop may still set the pin high on its last pass.
        if self.is_alive():
            self.join(timeout=1.0)
        if self.buzzer:
            self.buzzer.close()


def run_buzzer_demo():
    """Play every cue once. The drone service must be stopped first (it owns GPIO 23)."""
    alarm = DroneAlarmController()
    if alarm.buzzer is None:
        return
    alarm.start()
    try:
        for name in BUZZER_CUES:
            print(f"Cue: {name}")
            alarm.play(name)
            while alarm.cue_queue or alarm.last_buzzer_reason == f"cue {name}":
                time.sleep(0.05)
            time.sleep(0.8)
    finally:
        alarm.stop()


def run_proximity_demo():
    """Simulate a landing from 4.5 m to the ground over 12 s, to hear the proximity beeps.
    The drone service must be stopped first (it owns GPIO 23)."""
    alarm = DroneAlarmController()
    if alarm.buzzer is None:
        return
    alarm.set_mode("LAND")
    alarm.set_armed(True)
    alarm.set_state(DroneLEDController.STATE_LAND)
    alarm.start()
    try:
        t0 = time.time()
        while (t := time.time() - t0) < 14.0:
            dist = max(0.3, 4.5 - 4.2 * t / 12.0)
            alarm.set_ground_distance(dist)
            print(f"\r  height {dist:4.2f} m", end="", flush=True)
            time.sleep(0.05)
        print()
    finally:
        alarm.stop()


def run_test():
    # Helper to test the class independently
    print("Testing LED Controller (Adafruit NeoPixel)...")
    try:
        led = DroneLEDController()
        alarm = DroneAlarmController()
        led.start()
        alarm.start()
        
        try:
            print("Test: DISARMED (Breathing Blue)")
            led.set_state(DroneLEDController.STATE_DISARMED)
            alarm.set_state(DroneLEDController.STATE_DISARMED)
            time.sleep(4)
            
            print("Test: ARMED_GROUND (Flashing Red/Green)")
            led.set_state(DroneLEDController.STATE_ARMED_GROUND)
            time.sleep(4)
            
            print("Test: FAILSAFE (Fast Red Flash & Beep -___)")
            led.set_state(DroneLEDController.STATE_FAILSAFE)
            alarm.set_state(DroneLEDController.STATE_FAILSAFE)
            time.sleep(5)
            
            print("Test: CRASH (Beep --_--_)")
            led.set_state(DroneLEDController.STATE_CRASH)
            alarm.set_state(DroneLEDController.STATE_CRASH)
            time.sleep(5)
            
        except KeyboardInterrupt:
            print("Interrupted")
        finally:
            led.stop()
            alarm.stop()
            print("Done")
    except Exception as e:
        print(f"Test Failed: {e}")

if __name__ == "__main__":
    # If run directly, perform a test sequence
    # Need sudo to run this effectively on Pi
    import sys
    if "--rear" in sys.argv:
        run_rear_test()
    elif "--buzzer" in sys.argv:
        run_buzzer_demo()
    elif "--proximity" in sys.argv:
        run_proximity_demo()
    else:
        run_test()
