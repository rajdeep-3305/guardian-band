
from machine import Pin, I2C
import time
import math
from config import (
    RED_LED_PIN,
    GREEN_LED_PIN,
    TOUCH_PIN,
    SAMPLE_INTERVAL_MS,
    TOUCH_HOLD_TIME_MS
)

# ==========================================
# HARDWARE CONFIGURATION
# ==========================================

# XIAO ESP32-C3 I2C pins
i2c = I2C(
    0,
    scl=Pin(7),
    sda=Pin(6),
    freq=100000
)

# RGB LED channels
red = Pin(RED_LED_PIN, Pin.OUT)
green = Pin(GREEN_LED_PIN, Pin.OUT)

# TTP223 touch sensor
touch = Pin(TOUCH_PIN, Pin.IN)

# Common cathode LED = False
# Change to True for common anode LED
LED_ACTIVE_LOW = False

# MPU6050 addresses
MPU_ADDR = 0x68

# MPU6050 sensitivity settings
ACCEL_SCALE = 4096.0       # +/- 8g
GYRO_SCALE = 32.8          # +/- 1000 dps

# ==========================================
# FALL DETECTION THRESHOLDS
# ==========================================

FREEFALL_THRESHOLD = 0.65
IMPACT_THRESHOLD = 2.2
STRONG_IMPACT_THRESHOLD = 3.2

GYRO_THRESHOLD = 250.0
POSTURE_THRESHOLD = 65.0

STILL_GYRO_THRESHOLD = 35.0
STILL_ACCEL_TOLERANCE = 0.18

FREEFALL_WINDOW_MS = 1500
IMPACT_WINDOW_MS = 2000
STILLNESS_TIME_MS = 1500

# ==========================================
# LED FUNCTIONS
# ==========================================

def set_led(pin, state):

    if LED_ACTIVE_LOW:
        pin.value(0 if state else 1)
    else:
        pin.value(1 if state else 0)


def normal_led():

    set_led(red, False)
    set_led(green, True)


def alert_led():

    set_led(green, False)
    set_led(red, True)


# ==========================================
# SENSOR FUNCTIONS
# ==========================================

def signed_value(high, low):

    value = (high << 8) | low

    if value >= 32768:
        value -= 65536

    return value


def read_sensor():

    data = i2c.readfrom_mem(MPU_ADDR, 0x3B, 14)

    ax = signed_value(data[0], data[1]) / ACCEL_SCALE
    ay = signed_value(data[2], data[3]) / ACCEL_SCALE
    az = signed_value(data[4], data[5]) / ACCEL_SCALE

    gx = signed_value(data[8], data[9]) / GYRO_SCALE
    gy = signed_value(data[10], data[11]) / GYRO_SCALE
    gz = signed_value(data[12], data[13]) / GYRO_SCALE

    return (ax, ay, az), (gx, gy, gz)


def magnitude(values):

    return math.sqrt(
        sum(value * value for value in values)
    )


def calculate_angle(a, b):

    ma = magnitude(a)
    mb = magnitude(b)

    if ma == 0 or mb == 0:
        return 0

    dot = sum(a[i] * b[i] for i in range(3))

    cosine = dot / (ma * mb)
    cosine = max(-1, min(1, cosine))

    return math.degrees(math.acos(cosine))


# ==========================================
# MPU6050 INITIALIZATION
# ==========================================

devices = i2c.scan()

if MPU_ADDR not in devices:

    if 0x69 in devices:
        MPU_ADDR = 0x69
    else:
        alert_led()
        raise Exception("MPU6050 NOT FOUND - CHECK WIRING")

# Wake up sensor
i2c.writeto_mem(MPU_ADDR, 0x6B, b'\x00')

time.sleep_ms(100)

# Accelerometer range: +/- 8g
i2c.writeto_mem(MPU_ADDR, 0x1C, b'\x10')

# Gyroscope range: +/- 1000 dps
i2c.writeto_mem(MPU_ADDR, 0x1B, b'\x10')

# Digital low pass filter
i2c.writeto_mem(MPU_ADDR, 0x1A, b'\x03')

# Sample rate: approximately 100 Hz
i2c.writeto_mem(MPU_ADDR, 0x19, b'\x09')

print("MPU6050 INITIALIZED")

# ==========================================
# CALIBRATION
# ==========================================

print("Keep the wearable still...")

normal_led()

baseline = [0.0, 0.0, 0.0]

CALIBRATION_SAMPLES = 100

for _ in range(CALIBRATION_SAMPLES):

    accel, gyro = read_sensor()

    for j in range(3):
        baseline[j] += accel[j]

    time.sleep_ms(10)

baseline = [
    value / CALIBRATION_SAMPLES
    for value in baseline
]

print("Calibration completed")
print("Monitoring started")

# ==========================================
# FALL DETECTION STATE
# ==========================================

fall_detected = False

freefall_time = None
impact_time = None
motion_event_time = None

stillness_start = None

touch_start = None

last_print = time.ticks_ms()

# ==========================================
# MAIN DETECTION LOOP
# ==========================================

while True:

    try:

        loop_start = time.ticks_ms()

        accel, gyro = read_sensor()

        acc_g = magnitude(accel)
        gyro_dps = magnitude(gyro)

        posture_angle = calculate_angle(
            baseline,
            accel
        )

        # ----------------------------------
        # FREEFALL DETECTION
        # ----------------------------------

        if acc_g < FREEFALL_THRESHOLD:

            freefall_time = loop_start

        # ----------------------------------
        # IMPACT DETECTION
        # ----------------------------------

        if acc_g >= IMPACT_THRESHOLD:

            impact_time = loop_start

        # ----------------------------------
        # STRONG IMPACT
        # ----------------------------------

        if acc_g >= STRONG_IMPACT_THRESHOLD:

            fall_detected = True

        # ----------------------------------
        # FREEFALL + IMPACT SEQUENCE
        # ----------------------------------

        if (
            freefall_time is not None
            and impact_time is not None
        ):

            difference = time.ticks_diff(
                impact_time,
                freefall_time
            )

            if (
                0 <= difference <= FREEFALL_WINDOW_MS
                and acc_g >= IMPACT_THRESHOLD
            ):

                fall_detected = True

        # ----------------------------------
        # ROTATIONAL MOVEMENT
        # ----------------------------------

        if (
            gyro_dps >= GYRO_THRESHOLD
            and acc_g >= 1.8
        ):

            motion_event_time = loop_start

        # ----------------------------------
        # POST-IMPACT POSTURE + STILLNESS
        # ----------------------------------

        recent_impact = (
            impact_time is not None
            and time.ticks_diff(
                loop_start,
                impact_time
            ) <= IMPACT_WINDOW_MS
        )

        recent_motion = (
            motion_event_time is not None
            and time.ticks_diff(
                loop_start,
                motion_event_time
            ) <= IMPACT_WINDOW_MS
        )

        changed_posture = (
            posture_angle >= POSTURE_THRESHOLD
        )

        is_still = (
            gyro_dps < STILL_GYRO_THRESHOLD
            and abs(acc_g - 1.0) < STILL_ACCEL_TOLERANCE
        )

        if (
            changed_posture
            and is_still
            and (recent_impact or recent_motion)
        ):

            if stillness_start is None:
                stillness_start = loop_start

            elif time.ticks_diff(
                loop_start,
                stillness_start
            ) >= STILLNESS_TIME_MS:

                fall_detected = True

        else:

            stillness_start = None

        # ----------------------------------
        # ALERT
        # ----------------------------------

        if fall_detected:

            alert_led()

        else:

            normal_led()

        # ----------------------------------
        # TOUCH RESET
        # ----------------------------------

        if fall_detected:

            if touch.value() == 1:

                if touch_start is None:
                    touch_start = loop_start

                elif time.ticks_diff(
                    loop_start,
                    touch_start
                ) >= TOUCH_HOLD_TIME_MS:

                    fall_detected = False

                    freefall_time = None
                    impact_time = None
                    motion_event_time = None
                    stillness_start = None
                    touch_start = None

                    normal_led()

                    print("ALERT RESET")

            else:

                touch_start = None

        # ----------------------------------
        # SERIAL MONITOR
        # ----------------------------------

        if time.ticks_diff(
            loop_start,
            last_print
        ) >= 500:

            print(
                "ACC:", round(acc_g, 2),
                "GYRO:", round(gyro_dps, 1),
                "ANGLE:", round(posture_angle, 1),
                "FALL:", fall_detected
            )

            last_print = loop_start

        # ----------------------------------
        # SAMPLE TIMING
        # ----------------------------------

        elapsed = time.ticks_diff(
            time.ticks_ms(),
            loop_start
        )

        remaining = SAMPLE_INTERVAL_MS - elapsed

        if remaining > 0:
            time.sleep_ms(remaining)

    except Exception as e:

        print("SENSOR ERROR:", e)

        # Fail visibly instead of silently showing green
        alert_led()

        time.sleep_ms(200)
