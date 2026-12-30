"""새 앱(.bin)을 USB로 보드에 보내고, 재시작해 설치된 버전까지 확인한다.

사용법: python update_app.py <포트> <앱.bin>   예: python scripts/update_app.py COM5 build/Release/KCCI-Drone.bin
pyserial이 필요하다. (pip install pyserial) 터미널 프로그램이 포트를 열고 있으면 먼저 닫는다.
"""

import struct
import sys
import time
import zlib

import serial
from serial.tools import list_ports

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
# 부트로더가 최대 크기의 앱을 설치하는 데 약 15초가 걸린다.
INSTALL_TIMEOUT_S = 40
VERSION_RETRY_S = 1
VERSION_PREFIX = "STM32 Firmware v"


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
        # "update start <"는 install이 없는 앱이 보여주는 명령 목록이다.
        if text.startswith(("usage:", "commands:", "update start <")):
            raise UpdateError(
                "this app does not support the command. If the new app was received, unplug and replug the board"
            )
        if not text.startswith("update: "):
            continue
        kind, _, value = text.removeprefix("update: ").partition(" ")
        if kind != expected:
            raise UpdateError(f"board replied: {text}")
        return value
    raise UpdateError(f"no '{expected}' reply for {timeout} seconds")


def send_command(port, command):
    # 터미널에 입력하다 만 글자가 있으면 지운다. 줄바꿈을 보내면 그 글자가 명령으로 실행될 수 있다.
    port.write(b"\b" * COMMAND_LINE_SIZE)
    port.write(command.encode("ascii") + b"\r")


def send_image(port, image):
    send_command(port, f"update start {len(image)}")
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


def wait_for_port(port_name, is_present, deadline):
    while time.monotonic() < deadline:
        names = [info.device.upper() for info in list_ports.comports()]
        if (port_name.upper() in names) == is_present:
            return
        time.sleep(0.05)
    raise UpdateError(f"{port_name} did not {'come back' if is_present else 'restart'}")


def read_version(port_name, deadline):
    """재시작한 앱에 sys version을 보내 버전을 돌려준다. 앱이 준비될 때까지 다시 시도한다."""
    error = "no reply"
    while time.monotonic() < deadline:
        try:
            with serial.Serial(port_name, timeout=0.1, write_timeout=VERSION_RETRY_S) as port:
                send_command(port, "sys version")
                retry_at = time.monotonic() + VERSION_RETRY_S
                line = b""
                while time.monotonic() < retry_at:
                    line += port.readline()
                    if not line.endswith(b"\n"):
                        continue
                    _, found, version = line.decode("utf-8", "replace").partition(VERSION_PREFIX)
                    if found:
                        return version.strip()
                    line = b""
        except OSError as open_error:
            # 포트가 다시 나타난 직후에는 잠깐 열리지 않을 수 있다.
            error = open_error
            time.sleep(0.2)
    raise UpdateError(f"cannot read version after restart: {error}")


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
            print(f"received version {version} in {time.monotonic() - start:.1f} s")
            send_command(port, "update install")
            read_reply(port, "installing", REPLY_TIMEOUT_S)

        print("installing... do not unplug the board")
        deadline = time.monotonic() + INSTALL_TIMEOUT_S
        # 재시작하기 전에 포트를 다시 열면 이전 앱의 버전을 읽게 된다.
        wait_for_port(port_name, False, time.monotonic() + REPLY_TIMEOUT_S)
        wait_for_port(port_name, True, deadline)
        running = read_version(port_name, deadline)
        if running != version:
            raise UpdateError(f"board is running version {running}, expected {version}")
    # SerialException은 OSError의 한 종류다.
    except (OSError, UpdateError) as error:
        sys.exit(f"\nupdate failed: {error}")
    print(f"done: version {running} is running ({time.monotonic() - start:.1f} s)")


if __name__ == "__main__":
    main()
