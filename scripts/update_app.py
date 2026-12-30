"""새 앱(.bin)을 USB로 보드에 보낸다. 받은 앱은 다음 부팅 때 부트로더가 설치한다.

사용법: python update_app.py <포트> <앱.bin>   예: python scripts/update_app.py COM5 build/Release/KCCI-Drone.bin
pyserial이 필요하다. (pip install pyserial) 터미널 프로그램이 포트를 열고 있으면 먼저 닫는다.
"""

import struct
import sys
import time
import zlib

import serial

# K-Drone/System/KAppInfo.h, K-Drone/Drivers/Inc/KFlash.h와 같아야 한다.
APP_ADDRESS = 0x08040000
APP_MAX_SIZE = 768 * 1024
INFO_OFFSET = 0x298
CRC_OFFSET = INFO_OFFSET + 4
INFO_END = INFO_OFFSET + 24
# K-Drone/System/KDefine.h의 K_CMD_LINE_SIZE
COMMAND_LINE_SIZE = 64

# 섹터 하나를 지우는 데 약 1초, 최대 크기는 섹터 6개다.
READY_TIMEOUT_S = 20
REPLY_TIMEOUT_S = 5


class UpdateError(Exception):
    pass


def check_image(image):
    """보드가 거부할 파일을 보내기 전에 걸러내고 버전을 돌려준다."""
    if not INFO_END <= len(image) <= APP_MAX_SIZE:
        raise UpdateError(f"wrong file size: {len(image)} bytes")

    entry = struct.unpack_from("<I", image, 4)[0]
    if not APP_ADDRESS <= entry < APP_ADDRESS + APP_MAX_SIZE:
        raise UpdateError(f"app is not built for 0x{APP_ADDRESS:08X} (entry 0x{entry:08X})")

    size, crc, version = struct.unpack_from("<II16s", image, INFO_OFFSET)
    actual_crc = zlib.crc32(image[CRC_OFFSET + 4 :], zlib.crc32(image[:CRC_OFFSET]))
    if size != len(image) or crc != actual_crc:
        raise UpdateError("file is damaged or has no app info")
    return version.split(b"\0")[0].decode("ascii", "replace")


def read_reply(port, expected, timeout):
    """"update: <expected> <값>" 응답을 기다려 값을 돌려준다. 입력 에코와 로그는 건너뛴다."""
    deadline = time.monotonic() + timeout
    line = b""
    while time.monotonic() < deadline:
        line += port.readline()
        if not line.endswith(b"\n"):
            continue
        text = line.decode("utf-8", "replace").strip()
        line = b""
        if text.startswith(("usage:", "commands:")):
            raise UpdateError("this app does not support the update command")
        if not text.startswith("update: "):
            continue
        kind, _, value = text.removeprefix("update: ").partition(" ")
        if kind != expected:
            raise UpdateError(f"board replied: {text}")
        return value
    raise UpdateError(f"no '{expected}' reply for {timeout} seconds")


def send_image(port, image):
    # 터미널에 입력하다 만 글자가 있으면 지운다. 줄바꿈을 보내면 그 글자가 명령으로 실행될 수 있다.
    port.write(b"\b" * COMMAND_LINE_SIZE)
    port.write(b"update start %d\r" % len(image))
    print("erasing...")
    chunk_size = int(read_reply(port, "ready", READY_TIMEOUT_S))

    sent = 0
    while sent < len(image):
        chunk = image[sent : sent + chunk_size]
        port.write(chunk)
        sent += len(chunk)
        # 보드가 이 묶음을 다 쓴 뒤에 다음을 보내야 데이터가 사라지지 않는다.
        received = int(read_reply(port, "ok", REPLY_TIMEOUT_S))
        if received != sent:
            raise UpdateError(f"board received {received} bytes, expected {sent}")
        print(f"\rsending {sent}/{len(image)} bytes ({100 * sent // len(image)}%)", end="", flush=True)
    print()
    return read_reply(port, "done", REPLY_TIMEOUT_S)


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: python update_app.py <port> <app.bin>")
    port_name, path = sys.argv[1:]

    try:
        with open(path, "rb") as file:
            image = file.read()
        print(f"{path}: version {check_image(image)}, {len(image)} bytes")

        start = time.monotonic()
        with serial.Serial(port_name, timeout=0.1, write_timeout=REPLY_TIMEOUT_S) as port:
            version = send_image(port, image)
    # SerialException은 OSError의 한 종류다.
    except (OSError, UpdateError) as error:
        sys.exit(f"\nupdate failed: {error}")
    print(f"done: version {version} received in {time.monotonic() - start:.1f} s. Restart the board to install it.")


if __name__ == "__main__":
    main()
