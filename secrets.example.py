# secrets.example.py - optional per-board overrides for the door/window sensor.
# Copy to secrets.py next to main.py, edit, and copy it to the board with the firmware.
# secrets.py is in .gitignore: never commit it. The sensor has no Wi-Fi and no MQTT
# login (LoRa only), so nothing here is a password; this is just per-board tuning.
# Anything left out falls back to config.py.

# CLIENT_ADDRESS = 18      # unique RadioHead address for this sensor
# SERVER_ADDRESS = 5       # gateway that ACKs it (5 house Wi-Fi, 2 shop bridge)
# TX_ENABLED = False       # True transmits; False = radio init + prints only
# RF95_FREQ = 915.0        # per-board frequency calibration if needed
# DEBUG_AWAKE = True       # stay awake on battery and print
