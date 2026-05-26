"""
MicroPython implementation of macless-haystack OpenHaystack tracker firmware.
Targets ESP32 running MicroPython (>= 1.19).

Partition table must include a 'key' partition (data/nvs_keys, label='key')
containing raw public keys in the same binary layout as the C firmware:
  Byte 0       : total key count (uint8)
  Bytes 1..end : 28-byte public keys, packed sequentially

Requires a custom MicroPython firmware built with the blegap C extension
  (micropython_modules/blegap/).  That module wraps NimBLE's
  ble_hs_id_set_rnd() so the key-derived random address can be applied.
  See README for build instructions.
"""

import machine
import ubluetooth
import esp32
import time
import os
import blegap  # custom C module – see micropython_modules/blegap/

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
DELAY_IN_S    = 60      # Deep-sleep duration between beacons (seconds)
REUSE_CYCLES  = 30      # How many wakeup cycles to reuse the same key

LOG_TAG = "macless_haystack"

# Battery ADC – ADC1_CH6 = GPIO34 by default; adjust to your hardware
BATTERY_ADC_PIN      = 34
BATTERY_DIVIDER_NUM  = 2      # Numerator of the voltage divider ratio
BATTERY_DIVIDER_DEN  = 1      # Denominator
BATTERY_MV_MEDIUM    = 3700
BATTERY_MV_LOW       = 3500
BATTERY_MV_CRITICAL  = 3300

KEY_SIZE = 28  # Each public key is 28 bytes

# Fallback keyfile path (MicroPython filesystem).
# Same binary format as the flash partition: byte 0 = key count, then 28-byte keys.
DEFAULT_KEYFILE = '/PRG0UT_keyfile'

# RTC memory magic byte – detects valid saved state after deep-sleep wake
_RTC_MAGIC = 0xAB

# ---------------------------------------------------------------------------
# Advertisement payload template (Apple FindMy / OpenHaystack format)
# ---------------------------------------------------------------------------
adv_data = bytearray([
    0x1e,        # Length (30)
    0xff,        # Manufacturer Specific Data (type 0xff)
    0x4c, 0x00,  # Company ID (Apple)
    0x12, 0x19,  # Offline Finding type and length
    0x00,        # State byte (battery bits in bits [7:6])
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00,        # Top 2 bits of public key
    0x00,        # Hint (0x00)
])


# ---------------------------------------------------------------------------
# Partition helpers
# ---------------------------------------------------------------------------

def _find_key_partition():
    """Return the esp32.Partition object for the 'key' partition, or None."""
    parts = esp32.Partition.find(esp32.Partition.TYPE_DATA, label='key')
    if not parts:
        print(LOG_TAG + ": Could not find key partition")
        return None
    return parts[0]


def load_bytes_from_partition(size, offset):
    """
    Read *size* bytes at *offset* from the 'key' partition.
    Returns a bytes object, or None on failure.
    Uses block-level reads (512 bytes / block) and slices the result.
    """
    part = _find_key_partition()
    if part is None:
        return None
    try:
        block_size = 512
        start_block = offset // block_size
        end_block   = (offset + size - 1) // block_size
        num_blocks  = end_block - start_block + 1
        buf = bytearray(num_blocks * block_size)
        part.readblocks(start_block, buf)
        block_offset = offset % block_size
        return bytes(buf[block_offset : block_offset + size])
    except Exception as exc:
        print(LOG_TAG + ": Partition read error: " + str(exc))
        return None


def get_key_count():
    """Read the first byte of the key partition (total number of keys)."""
    data = load_bytes_from_partition(1, 0)
    if data is None:
        return 0
    count = data[0]
    print(LOG_TAG + ": Found {} keys".format(count))
    return count


# ---------------------------------------------------------------------------
# File-based key fallback (reads from MicroPython filesystem)
# ---------------------------------------------------------------------------

def load_bytes_from_file(size, offset, path=DEFAULT_KEYFILE):
    """
    Read *size* bytes at *offset* from a keyfile on the MicroPython filesystem.
    Returns a bytes object, or None on failure.
    """
    try:
        with open(path, 'rb') as f:
            f.seek(offset)
            data = f.read(size)
        if len(data) != size:
            print(LOG_TAG + ": Short read from keyfile ({} of {} bytes)".format(len(data), size))
            return None
        return data
    except Exception as exc:
        print(LOG_TAG + ": Keyfile read error: " + str(exc))
        return None


def get_key_count_from_file(path=DEFAULT_KEYFILE):
    """Read the first byte of the keyfile (total number of keys)."""
    data = load_bytes_from_file(1, 0, path)
    if data is None:
        return 0
    count = data[0]
    print(LOG_TAG + ": Found {} keys in keyfile".format(count))
    return count


# ---------------------------------------------------------------------------
# Key → BLE address / payload
# ---------------------------------------------------------------------------

def set_addr_from_key(public_key):
    """
    Derive a 6-byte BLE random address from a 28-byte public key.
    The top 2 bits of byte 0 are forced to 1 (random static address format).
    Returns bytes of length 6.
    """
    addr = bytearray(6)
    addr[0] = public_key[0] | 0xC0  # force bits [7:6] = 11 (random static)
    addr[1] = public_key[1]
    addr[2] = public_key[2]
    addr[3] = public_key[3]
    addr[4] = public_key[4]
    addr[5] = public_key[5]
    return bytes(addr)


def set_payload_from_key(payload, public_key):
    """Fill the advertisement payload with data derived from the public key."""
    payload[7:29] = public_key[6:28]   # 22 bytes starting at key byte 6
    payload[29]   = public_key[0] >> 6  # top 2 bits of key byte 0


# ---------------------------------------------------------------------------
# Battery ADC
# ---------------------------------------------------------------------------

def read_battery_mv():
    """
    Read battery voltage in millivolts via ADC.
    Returns 0 on error (treated as 'OK' by the battery level encoder).
    """
    try:
        adc = machine.ADC(machine.Pin(BATTERY_ADC_PIN))
        adc.atten(machine.ADC.ATTN_11DB)   # 0–3.6 V input range
        adc.width(machine.ADC.WIDTH_12BIT)
        raw    = adc.read()                # 0–4095
        pin_mv = (raw * 3300) // 4095      # ADC pin voltage (mV)
        batt_mv = (pin_mv * BATTERY_DIVIDER_NUM) // BATTERY_DIVIDER_DEN
        return batt_mv
    except Exception as exc:
        print(LOG_TAG + ": ADC error: " + str(exc))
        return 0


def battery_bits_from_mv(batt_mv):
    """
    Encode battery voltage as a 2-bit status value.
    Matches the Apple FindMy decoder expectation:
      0 = OK, 1 = medium, 2 = low, 3 = criticalLow
    """
    if batt_mv == 0:
        return 0
    if batt_mv <= BATTERY_MV_CRITICAL:
        return 3
    if batt_mv <= BATTERY_MV_LOW:
        return 2
    if batt_mv <= BATTERY_MV_MEDIUM:
        return 1
    return 0


# ---------------------------------------------------------------------------
# RTC memory – persist state across deep-sleep cycles
# ---------------------------------------------------------------------------
# Layout (4 bytes): [ magic(1) | key_count(1) | key_index(1) | cycle(1) ]

def load_rtc_state():
    """
    Load persisted (key_count, key_index, cycle) from RTC memory.
    Returns (key_count, key_index, cycle) or (None, None, None) if no valid state.
    """
    rtc = machine.RTC()
    mem = rtc.memory()
    if len(mem) >= 4 and mem[0] == _RTC_MAGIC:
        return mem[1], mem[2], mem[3]
    return None, None, None


def save_rtc_state(key_count, key_index, cycle):
    """Persist (key_count, key_index, cycle) to RTC memory."""
    machine.RTC().memory(bytes([_RTC_MAGIC, key_count & 0xFF, key_index & 0xFF, cycle & 0xFF]))


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    # --- Determine whether this is a cold boot or a deep-sleep wakeup ---
    if machine.reset_cause() == machine.DEEPSLEEP_RESET:
        key_count, key_index, cycle = load_rtc_state()
        if key_count is None:
            # RTC memory was lost (unlikely but defensive)
            key_count = get_key_count()
            if key_count == 0:
                key_count = get_key_count_from_file()
            key_index = int.from_bytes(os.urandom(4), 'little') % max(key_count, 1)
            cycle = 0
        print(LOG_TAG + ": Woke from deep sleep, key_index={}, cycle={}".format(key_index, cycle))
    else:
        # Cold boot or unknown reset – initialise fresh state
        key_count = get_key_count()
        if key_count == 0:
            print(LOG_TAG + ": No keys in partition, trying keyfile fallback: " + DEFAULT_KEYFILE)
            key_count = get_key_count_from_file()
            if key_count == 0:
                print(LOG_TAG + ": No keys found anywhere, stopping.")
                return
        key_index = int.from_bytes(os.urandom(4), 'little') % key_count
        cycle = 0
        print(LOG_TAG + ": Application initialized, {} keys, starting at index {}".format(key_count, key_index))

    # --- Determine key source (partition first, file as fallback) ---
    def _load_key(offset):
        data = load_bytes_from_partition(KEY_SIZE, offset)
        if data is None:
            data = load_bytes_from_file(KEY_SIZE, offset)
        return data

    # --- Load the public key for this cycle ---
    address = 1 + key_index * KEY_SIZE  # byte 0 is key count
    public_key = _load_key(address)
    if public_key is None:
        print(LOG_TAG + ": Could not read key from partition or keyfile, stopping.")
        return

    print(LOG_TAG + ": Using key index {}, start bytes {:02x} {:02x}".format(
        key_index, public_key[0], public_key[1]))

    # --- Build BLE random address and advertisement payload ---
    rnd_addr = set_addr_from_key(public_key)
    set_payload_from_key(adv_data, public_key)

    # --- Encode battery level into the status byte ---
    battery_mv   = read_battery_mv()
    battery_bits = battery_bits_from_mv(battery_mv)
    adv_data[6]  = (adv_data[6] & 0x3F) | (battery_bits << 6)
    print(LOG_TAG + ": battery={}mV, status_bits={}".format(battery_mv, battery_bits))

    print(LOG_TAG + ": Device address: " + " ".join("{:02x}".format(b) for b in rnd_addr))

    # --- BLE advertising ---
    ble = ubluetooth.BLE()
    # Step 1: activate briefly just to configure addr_mode
    ble.active(True)
    ble.config(addr_mode=0x01)   # 0x01 = RANDOM static address
    ble.active(False)
    # Step 2: reactivate so NimBLE starts with addr_mode=RANDOM applied
    ble.active(True)

    # Step 3: set the key-derived random address via NimBLE ble_hs_id_set_rnd().
    blegap.set_rand_addr(rnd_addr)
    print(LOG_TAG + ": BLE address set: " + " ".join("{:02x}".format(b) for b in rnd_addr))

    # Step 4: advertise with own_addr_type=BLE_OWN_ADDR_RANDOM enforced in C.
    # blegap.gap_advertise() calls ble_gap_adv_start(own_addr_type=1, ...)
    # directly, bypassing MicroPython's gap_advertise() which may not honour
    # the random address type.
    blegap.gap_advertise(20_000, bytes(adv_data))
    print(LOG_TAG + ": Advertising beacon (key_index={})".format(key_index))

    time.sleep_ms(100)  # Allow at least a few advertisement packets to be sent

    blegap.gap_advertise_stop()
    ble.active(False)

    # --- Key rotation ---
    if cycle >= REUSE_CYCLES:
        print(LOG_TAG + ": Max cycles {} reached, rotating key".format(cycle))
        key_index = (key_index + 1) % key_count
        cycle = 0
    else:
        print(LOG_TAG + ": Cycle {}/{}, reusing key".format(cycle, REUSE_CYCLES))
        cycle += 1

    # --- Save state and enter deep sleep ---
    save_rtc_state(key_count, key_index, cycle)

    print(LOG_TAG + ": Going to sleep for {} s".format(DELAY_IN_S))
    time.sleep_ms(10)
    machine.deepsleep(DELAY_IN_S * 1000)


main()
