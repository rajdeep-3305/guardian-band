# ==========================================
# Guardian Band — Configuration
# ==========================================
#
# Real credentials belong in secrets.py, which is gitignored.
# Copy the credential block from config.example.py into secrets.py and
# fill in your own values. If secrets.py is absent, the placeholders
# below keep imports working, but Wi-Fi and upload will fail.

try:
    from secrets import WIFI_SSID, WIFI_PASSWORD, WEB_APP_URL
except ImportError:
    WIFI_SSID = "YOUR_WIFI_SSID"
    WIFI_PASSWORD = "YOUR_WIFI_PASSWORD"
    WEB_APP_URL = "YOUR_WEBHOOK_URL"

# ==========================================
# Sampling Configuration
# ==========================================

SAMPLE_INTERVAL_MS = 10      # 100 Hz
BATCH_SIZE = 100

# ==========================================
# Touch Configuration
# ==========================================

TOUCH_HOLD_TIME_MS = 3000

# ==========================================
# GPIO Pins (MicroPython defaults)
# ==========================================
#
# These defaults are independent of the Arduino sketch. Set them to match
# your own wiring. The Arduino reference map uses GPIO 4 (touch),
# GPIO 8 (red LED), and GPIO 9 (green LED).

TOUCH_PIN = 2

RED_LED_PIN = 20

GREEN_LED_PIN = 21
