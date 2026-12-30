"""빌드된 앱(.elf)의 .app_info에 앱 크기와 CRC32를 채우고, 같은 내용을 .bin으로 저장한다. CMake가 링크 직후 실행한다.

사용법: python fill_app_info.py <앱.elf>
"""

import struct
import sys
import zlib
from pathlib import Path

PT_LOAD = 1
ERASED_BYTE = b"\xff"  # 지워진 Flash의 값. 구간 사이의 빈 곳은 보드에서도 이 값으로 읽힌다.

# K-Drone/System/KAppInfo.h의 KAppInfo와 같아야 한다.
APP_INFO_SIZE = 24
SIZE_OFFSET = 0
CRC_OFFSET = 4


def read_flash_image(elf):
    """보드의 Flash에 써질 내용을 (시작 주소, 바이트열)로 돌려준다."""
    header_offset = struct.unpack_from("<I", elf, 28)[0]
    entry_size, count = struct.unpack_from("<HH", elf, 42)

    segments = []
    for i in range(count):
        kind, offset, _, address, file_size = struct.unpack_from("<5I", elf, header_offset + i * entry_size)
        # 파일에 내용이 없는 구간(.bss 등)은 Flash에 써지지 않는다.
        if kind == PT_LOAD and file_size > 0:
            segments.append((address, elf[offset : offset + file_size]))
    segments.sort()

    start = segments[0][0]
    image = bytearray()
    for address, data in segments:
        image += ERASED_BYTE * (address - start - len(image))
        image += data
    return start, image


def find_section(elf, name):
    """섹션의 (주소, 파일 안 위치, 크기)를 돌려준다."""
    header_offset = struct.unpack_from("<I", elf, 32)[0]
    entry_size, count, names_index = struct.unpack_from("<HHH", elf, 46)
    sections = [struct.unpack_from("<6I", elf, header_offset + i * entry_size) for i in range(count)]

    names_offset = sections[names_index][4]
    for name_offset, _, _, address, offset, size in sections:
        begin = names_offset + name_offset
        if elf[begin : elf.index(b"\0", begin)] == name:
            return address, offset, size
    sys.exit(f"fill_app_info: {name.decode()} section not found")


def main():
    path = sys.argv[1]
    with open(path, "rb") as file:
        elf = file.read()
    if elf[:6] != b"\x7fELF\x01\x01":
        sys.exit(f"fill_app_info: {path} is not a 32-bit little-endian ELF file")

    start, image = read_flash_image(elf)
    info_address, info_file_offset, info_size = find_section(elf, b".app_info")
    if info_size != APP_INFO_SIZE:
        sys.exit(f"fill_app_info: .app_info is {info_size} bytes, expected {APP_INFO_SIZE}")

    # 크기도 CRC로 보호하므로 먼저 채운다. CRC 자신은 계산에서 뺀다.
    info = info_address - start
    struct.pack_into("<I", image, info + SIZE_OFFSET, len(image))
    crc = zlib.crc32(image[: info + CRC_OFFSET])
    crc = zlib.crc32(image[info + CRC_OFFSET + 4 :], crc)

    struct.pack_into("<I", image, info + CRC_OFFSET, crc)
    # 파일을 새로 쓰지 않고 두 값만 고친다. 다른 프로그램이 .elf를 열고 있으면 새로 쓰기가 실패할 수 있다.
    with open(path, "r+b") as file:
        file.seek(info_file_offset + SIZE_OFFSET)
        file.write(struct.pack("<I", len(image)))
        file.seek(info_file_offset + CRC_OFFSET)
        file.write(struct.pack("<I", crc))
    # .bin에는 주소가 없어 임시 저장 공간(0x08100000)에도 넣을 수 있다. 업데이트할 때 이 파일을 보낸다.
    Path(path).with_suffix(".bin").write_bytes(image)
    print(f"App info: size={len(image)} crc=0x{crc:08X}")


main()
