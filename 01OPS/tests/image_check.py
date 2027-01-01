"""Standard-library verifier for the Keil Intel HEX, BIN and ARM ELF32 AXF."""
import re
import struct
from rebuild import NAME, ROOT, require

FLASH = 0x08000000
CAL = 0x0800F800
RAM = 0x20000000
RAM_END = RAM+20*1024


def ihex(blob):
    base, entry, eof = None, None, False
    code = bytearray()
    for row in blob.decode("ascii").splitlines():
        require(not eof and re.fullmatch(":[0-9A-Fa-f]+", row), "bad HEX line or trailing data")
        data = bytes.fromhex(row[1:])
        require(len(data) >= 5 and data[0]+5 == len(data) and sum(data) & 255 == 0,
                "HEX size or checksum")
        n, addr, kind = struct.unpack_from(">BHB", data)
        p = data[4:-1]
        require(not kind or not addr, "HEX control address")
        if kind == 0:
            require(base is not None and n and addr+n <= 65536, "HEX data length")
            start = base+addr
            require(FLASH <= start and start+n <= CAL, "HEX calibration overlap")
            require(start == FLASH+len(code), "HEX gap, reorder or overlap")
            code.extend(p)
        elif kind in (2, 4):
            require(n == 2, "HEX base record")
            base = int.from_bytes(p, "big") << (4 if kind == 2 else 16)
        elif kind == 5:
            require(n == 4 and entry is None, "HEX entry")
            entry = int.from_bytes(p, "big")
        elif kind == 1:
            require(not n, "bad HEX EOF")
            eof = True
        else:
            raise RuntimeError("unsupported HEX record")
    require(eof and entry and entry & 1 and FLASH <= entry < FLASH+len(code), "HEX end/entry")
    return bytes(code), entry


def elf(blob):
    hdr = struct.unpack_from("<16sHHIIIIIHHHHHH", blob)
    ident, kind, arch, version, entry, ph, sh, flags, sz, ps, np, ss, ns, strings = hdr
    require(ident[:7] == b"\x7fELF\x01\x01\x01" and (kind, arch, version) == (2, 40, 1)
            and sz == 52 and ps == 32 and ss == 40 and np > 0 and ns > strings,
            "not a little endian ARM executable")
    require(not flags & 0x400, "requires hardware FP calling convention")
    image = bytearray()
    for i in range(np):
        typ, off, va, pa, size, mem, _, _ = struct.unpack_from("<8I", blob, ph+i*ps)
        if typ != 1 or not size:
            continue
        # p_filesz is stored in Flash. p_memsz also accounts for zero fill.
        require(va == pa and FLASH <= pa and pa+size <= CAL and size <= mem,
                "AXF load address or size")
        require(off+size <= len(blob) and pa == FLASH+len(image), "AXF gap or truncated segment")
        image.extend(blob[off:off+size])
    require(0 < len(image) <= 38*1024 and entry & 1 and FLASH <= entry < FLASH+len(image),
            "AXF load size/entry")
    sections = [struct.unpack_from("<10I", blob, sh+i*ss) for i in range(ns)]

    def section_data(i):
        off, length = sections[i][4:6]
        require(off+length <= len(blob), "short section")
        return blob[off:off+length]

    symbols = {}
    rom, ram = 0, 0
    for i, (_, st, attr, addr, off, count, link, _, _, stride) in enumerate(sections):
        if attr & 2 and count:  # SHF_ALLOC
            require(st in (1, 8), "unexpected allocated section")
            if FLASH <= addr < CAL:
                require(st == 1 and addr == FLASH+rom and addr+count <= FLASH+len(image),
                        "bad Flash execution area")
                require(section_data(i) == image[rom:rom+count], "Flash section data")
                rom += count
            else:
                require(addr == RAM+ram and addr+count <= RAM_END, "bad SRAM execution area")
                ram += count
        if st == 2:
            require(stride == 16 and count % stride == 0, "ELF symbol table")
            table = section_data(link)
            for name, value, size, _, _, idx in struct.iter_unpack("<IIIBBH", section_data(i)):
                if name and idx:
                    end = table.find(b"\0", name)
                    require(end != -1, "bad ELF name")
                    symbols[table[name:end].decode("utf-8", "replace")] = (value, size)
    require(0 < rom <= len(image) and 0 < ram <= 11*1024, "bad execution regions")
    require(symbols["Load$$LR$$LR_IROM1$$Limit"][0] == FLASH+len(image), "scatter limit")
    require(symbols["__Vectors"][0] == FLASH, "vector base")
    require(0 < symbols["Control_zero_pose"][1] and symbols["Heap_Mem"][1] == 0, "heap/zero")
    for key, size in {"imu_dma_data": 64, "link_dma_data": 128, "tx_queue": 4*48,
                      "pending_wheels": 350*12, "requests": 80*30, "Stack_Mem": 2048,
                      "filter": 80}.items():
        addr, length = symbols[key]
        require(length == size and RAM <= addr <= RAM+ram-length, "object layout "+key)
    for name in ("Cal_store", "Cal_load", "Control_zero_pose", "Encoder_reset_accum",
                 "Serial_take", "Ops_pack", "Ops_feed", "Ops_crc16", "Ops9_tick", "main"):
        addr, length = symbols[name]
        require(FLASH <= addr < FLASH+rom and addr & 1 and length, "code symbol "+name)
    # Treat ST's vector aliases independently of runtime driver symbols.
    banned = re.compile(r"^(__aeabi_(?:d|(?:[ui]+|u?l|f)2d)|__(?:add|sub|mul|div|eq|gt|lt|ne|ge|le|unord|extendsf)df[23]$|__truncdfsf2$|"
                        r"HAL_(?:UART|I2C)_|HAL_DMA_(?:Init|Start|IRQHandler)|MX_(?:I2C|TIM3)|"
                        r"Robot_com_|ascii_scaled|write_ascii|write_float_le|CRC8|Encoder_stop|"
                        r"(?:s?printf|snprintf|malloc|calloc|realloc|free|sin|cos|atan2|sqrt|pow)$)")
    bad = [name for name in symbols if banned.search(name)]
    require(not bad, f"unexpected runtime symbols {bad}")
    sp = struct.unpack_from("<I", image)[0]
    require(sp == symbols["__initial_sp"][0] == symbols["Stack_Mem"][0]+2048 == RAM+ram
            and sp % 8 == 0, "stack placement")
    handlers = {1: "Reset_Handler", 15: "SysTick_Handler", 16+40: "EXTI15_10_IRQHandler",
                16+37: "USART1_IRQHandler", 16+38: "USART2_IRQHandler"}
    handlers.update({16+10+n: f"DMA1_Channel{n}_IRQHandler" for n in (4, 5, 6, 7)})
    targets = set()
    for vector, name in handlers.items():
        addr = struct.unpack_from("<I", image, 4*vector)[0]
        require(addr == symbols[name][0] and addr & 1 and FLASH < addr < FLASH+rom and
                symbols[name][1] > 0 and addr not in targets, "vector "+name)
        targets.add(addr)
    return bytes(image), entry, rom, ram


def reject(fn, blob, reason):
    try:
        fn(blob)
    except RuntimeError as exc:
        require(reason in str(exc), f"wrong rejection: {exc}")
    else:
        raise RuntimeError("failed to reject "+reason)


def negative_tests(h, a):
    # All mutations are in memory. Test a valid-checksum cross-page record.
    def record(t, addr, data):
        body = struct.pack(">BHB", len(data), addr, t)+data
        return b":"+(body+bytes([-sum(body) & 255])).hex().encode()+b"\n"
    top = record(4, 0, b"\x08\x00")
    reject(ihex, top+record(0, 0xF7FF, b"\x00\x00"), "calibration overlap")
    reject(ihex, top+record(0, 0xFC00, b"\x00"), "calibration overlap")
    reject(ihex, top+record(0, 0, b"\x00")*2, "overlap")
    tail = bytearray(h)
    tail[10] = ord("1") if tail[10] != ord("1") else ord("2")
    reject(ihex, tail, "checksum")
    reject(ihex, h+b":00000001FF\n", "trailing")
    shifted = bytearray(a)
    ph = struct.unpack_from("<I", shifted, 28)[0]
    struct.pack_into("<II", shifted, ph+8, CAL-2, CAL-2)
    reject(elf, shifted, "AXF load address")
    print("PASS 6 negative image tests (checksum, extra EOF, overlap, reserved pages, ELF relocation)")


def check_images():
    h, b, a = ((ROOT/"firmware"/(NAME+ext)).read_bytes() for ext in (".hex", ".bin", ".axf"))
    hx, hentry = ihex(h)
    ax, aentry, rom, ram = elf(a)
    require(b == hx == ax and hentry == aentry, "BIN/HEX/AXF or entry mismatch")
    negative_tests(h, a)
    print(f"PASS {len(b)} identical load bytes [0x{FLASH:08X},0x{FLASH+len(b):08X}), "
          f"{CAL-FLASH-len(b)} bytes before calibration, 9 vectors, no soft double")
    return len(b), rom, ram
