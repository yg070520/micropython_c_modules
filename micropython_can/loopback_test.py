"""
loopback_test.py  —  CAN 回环自测 (MicroPython ESP32)
=====================================================
无需外部硬件！

ESP-IDF TWAI 的回环原理：
  模式: TWAI_MODE_NO_ACK  — 不需要外部节点应答 ACK
  标志: TWAI_MSG_FLAG_SELF — 控制器将发出的帧同时写入自身 RX 队列

用法:
    mpremote connect /dev/ttyUSB0 run loopback_test.py
"""

from machine import CAN

print("CAN 回环测试（TWAI_MSG_FLAG_SELF 软件回环，无需接线）")

PASS = "[PASS]"
FAIL = "[FAIL]"

def test(desc, got, expected):
    ok = got == expected
    print("{} {}".format(PASS if ok else FAIL, desc))
    if not ok:
        print("       expected: {}".format(expected))
        print("       got:      {}".format(got))
    return ok

# --------------------------------------------------------------------------- #
# 初始化（回环模式，TX/RX 引脚内部短接，可填任意合法 GPIO）
# --------------------------------------------------------------------------- #
can = CAN(tx=5, rx=4, baudrate=500000, mode=CAN.LOOPBACK)
print("CAN 回环模式已初始化（500 kbps）\n")

passed = 0
total  = 0

# --------------------------------------------------------------------------- #
# 用例 1：标准帧 (11-bit ID)
# --------------------------------------------------------------------------- #
payload = bytes([0x11, 0x22, 0x33, 0x44])
can.send(payload, 0x123)
frame = can.recv(timeout=500)

total += 1
if frame is None:
    print("{} 标准帧：未收到帧".format(FAIL))
else:
    can_id, data, is_ext, is_rtr = frame
    ok  = test("标准帧 ID",   can_id,  0x123)
    ok &= test("标准帧 数据", data,    payload)
    ok &= test("标准帧 扩展位", is_ext, False)
    ok &= test("标准帧 RTR",  is_rtr,  False)
    if ok:
        passed += 1

# --------------------------------------------------------------------------- #
# 用例 2：扩展帧 (29-bit ID)
# --------------------------------------------------------------------------- #
payload2 = bytes([0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x01, 0x02])
can.send(payload2, 0x1ABCDEF, extframe=True)
frame2 = can.recv(timeout=500)

total += 1
if frame2 is None:
    print("{} 扩展帧：未收到帧".format(FAIL))
else:
    can_id2, data2, is_ext2, is_rtr2 = frame2
    ok  = test("扩展帧 ID",    can_id2,  0x1ABCDEF)
    ok &= test("扩展帧 数据",  data2,    payload2)
    ok &= test("扩展帧 扩展位", is_ext2,  True)
    ok &= test("扩展帧 RTR",   is_rtr2,  False)
    if ok:
        passed += 1

# --------------------------------------------------------------------------- #
# 用例 3：远程帧 (RTR)
# --------------------------------------------------------------------------- #
can.send(b'', 0x456, rtr=True)
frame3 = can.recv(timeout=500)

total += 1
if frame3 is None:
    print("{} 远程帧：未收到帧".format(FAIL))
else:
    can_id3, data3, is_ext3, is_rtr3 = frame3
    ok  = test("远程帧 ID",  can_id3,  0x456)
    ok &= test("远程帧 RTR", is_rtr3,  True)
    if ok:
        passed += 1

# --------------------------------------------------------------------------- #
# 用例 4：超时（不发送，期望 recv 返回 None）
# --------------------------------------------------------------------------- #
total += 1
result = can.recv(timeout=200)
if test("空队列超时返回 None", result, None):
    passed += 1

# --------------------------------------------------------------------------- #
# 汇总
# --------------------------------------------------------------------------- #
print("\n结果: {}/{} 通过".format(passed, total))

can.deinit()
print("CAN 驱动已释放。")
