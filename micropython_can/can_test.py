"""
can_test.py  –  MicroPython CAN bus reader
===========================================
Mirrors the ESPHome config behaviour exactly:
  - TX = GPIO 5   (not driven in listen-only mode)
  - RX = GPIO 4
  - Bitrate = 500 kbps
  - Mode = LISTEN_ONLY  (passive, sends no ACKs)
  - Print every received frame as:  ID=0xXXX  [len]  XX XX XX ...

Upload this script to the MicroPython flash and run it, or paste it
directly into the REPL.
"""

import esp32_can

# ---- Initialise the bus (matches ESPHome can.yaml) ----
can = esp32_can.ESP32CAN(
    tx=5,
    rx=4,
    bitrate=500,                         # kbps
    mode=esp32_can.MODE_LISTEN_ONLY,
)

print("CAN bus initialised — listening on 500 kbps (LISTEN_ONLY mode)")
print("Press Ctrl-C to stop.\n")

try:
    while True:
        # Block up to 5 s waiting for the next frame; returns None on timeout.
        frame = can.recv(timeout_ms=5000)

        if frame is None:
            # No traffic during the window — just keep waiting.
            continue

        can_id, data, is_extended, is_rtr = frame

        hex_str = " ".join("{:02X}".format(b) for b in data)
        print("ID=0x{:03X}  [{}]  {}".format(can_id, len(data), hex_str))

except KeyboardInterrupt:
    print("\nStopped.")

finally:
    can.deinit()
    print("CAN bus de-initialised.")
