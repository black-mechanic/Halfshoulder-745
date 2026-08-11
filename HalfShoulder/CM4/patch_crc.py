#!/usr/bin/env python3
"""
Вставляет CRC32 в конец бинарного файла прошивки.
CRC вычисляется от всего файла БЕЗ последних 4 байт.
"""

import zlib
import sys
import os
import struct

def patch_crc(bin_file_path):
    """Читает bin файл, вычисляет CRC и записывает его  в конец"""
    
    if not os.path.exists(bin_file_path):
        print(f"Error: file {bin_file_path} not found")
        return False
    
    # Читаем бинарный файл
    with open(bin_file_path, 'rb') as f:
        data = bytearray(f.read())
    
    # Проверяем минимальный размер (хотя бы 4 байта для CRC)
    if len(data) < 4:
        print(f"Error: File too small ({len(data)} bytes)")
        return False
    
    # Отделяем тело (все байты, КРОМЕ последних 4)
    body = data[:-4]
    # Последние 4 байта (то, что сейчас в файле)
    old_crc_bytes = data[-4:]
    
    # Вычисляем CRC от тела
    computed_crc = zlib.crc32(body) & 0xFFFFFFFF
    
    # Формируем новые последние 4 байта (little-endian)
    new_crc_bytes = struct.pack('<I', computed_crc)  # '<I' = 32-bit little-endian
    
    # Проверяем, нужно ли обновлять
    if old_crc_bytes == new_crc_bytes:
        print(f"CRC is fine already: 0x{computed_crc:08X}")
        return True
    
    # Обновляем последние 4 байта
    data[-4:] = new_crc_bytes
    
    # Записываем обратно в файл
    with open(bin_file_path, 'wb') as f:
        f.write(data)
    
    print(f"##<=>## CRC firmware: 0x{computed_crc:08X}")
    print(f"   Written in the last 4 bytes of the file (offset {len(data)-4})")
    return True

def verify_crc(bin_file_path):
    """Проверяет CRC прошивки"""
    
    with open(bin_file_path, 'rb') as f:
        data = bytearray(f.read())
    
    if len(data) < 4:
        return False
    
    body = data[:-4]
    stored_crc = struct.unpack('<I', data[-4:])[0]
    computed_crc = zlib.crc32(body) & 0xFFFFFFFF
    
    if stored_crc == computed_crc:
        print(f"##<=>## CRC check passed: 0x{computed_crc:08X}")
        return True
    else:
        print(f"#!!!# CRC error: calculated - 0x{computed_crc:08X}, in file - 0x{stored_crc:08X}")
        return False

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage:")
        print("  patch_crc.py <filename.bin>        # insert CRC")
        print("  patch_crc.py --verify <filename.bin> # check CRC")
        sys.exit(1)
    
    if sys.argv[1] == "--verify":
        verify_crc(sys.argv[2])
    else:
        patch_crc(sys.argv[1])