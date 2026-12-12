# ==========================================
# Guardian Band — Example Configuration
# ==========================================
#
# Copy this file to config.py and replace the placeholder values if you
# prefer a single configuration file. Do not commit real credentials.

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
# Adjust these to match your wiring.

TOUCH_PIN = 2

RED_LED_PIN = 20

GREEN_LED_PIN = 21
