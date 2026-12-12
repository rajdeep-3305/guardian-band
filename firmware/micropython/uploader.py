import urequests
import ujson

from config import WEB_APP_URL
from wifi import reconnect


# -------------------------
# Send HTTP POST
# -------------------------

def send(payload):

    reconnect()

    headers = {
        "Content-Type": "application/json"
    }

    try:

        response = urequests.post(
            WEB_APP_URL,
            data=ujson.dumps(payload),
            headers=headers
        )

        text = response.text

        response.close()

        print(text)

        return True

    except Exception as e:

        print("Upload Error:", e)

        return False


# -------------------------
# START
# -------------------------

def sendStart():

    payload = {
        "version": "1.0",
        "type": "start"
    }

    return send(payload)


# -------------------------
# DATA
# -------------------------

def sendData(samples):

    payload = {
        "version": "1.0",
        "type": "data",
        "samples": samples
    }

    return send(payload)


# -------------------------
# STOP
# -------------------------

def sendStop():

    payload = {
        "version": "1.0",
        "type": "stop"
    }

    return send(payload)