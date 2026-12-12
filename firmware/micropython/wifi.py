import network
import time
from config import WIFI_SSID, WIFI_PASSWORD


wlan = network.WLAN(network.STA_IF)


def connect():

    if wlan.isconnected():
        print("Already Connected!")
        print("IP:", wlan.ifconfig()[0])
        return True

    wlan.active(True)

    print("--------------------------------")
    print("Connecting to WiFi...")
    print("--------------------------------")

    wlan.connect(WIFI_SSID, WIFI_PASSWORD)

    timeout = 20

    while timeout > 0:

        if wlan.isconnected():

            print("--------------------------------")
            print("WiFi Connected")
            print("IP:", wlan.ifconfig()[0])
            print("--------------------------------")

            return True

        print(".", end="")

        time.sleep(1)

        timeout -= 1

    print("\nWiFi Connection Failed!")

    return False


def isConnected():

    return wlan.isconnected()


def reconnect():

    if not wlan.isconnected():

        print("WiFi Lost. Reconnecting...")

        wlan.disconnect()

        time.sleep(1)

        return connect()

    return True