"""出口识别的左右对称性验证：同一张出口图水平翻转后，右环路径必须给出镜像结果。"""
from pathlib import Path
from struct import pack, unpack
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import *

AXF = Path(__file__).resolve().parents[1] / 'mdk/Objects/rt1064.axf'
W, H = 188, 120


def detector():
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mapped = set()
    with AXF.open('rb') as f:
        elf = ELFFile(f)
        symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
        for section in elf.iter_sections():
            if not section['sh_flags'] & 2 or not section['sh_size']:
                continue
            addr, size = section['sh_addr'], section['sh_size']
            for page in range(addr & ~4095, (addr + size + 4095) & ~4095, 4096):
                if page not in mapped:
                    uc.mem_map(page, 4096)
                    mapped.add(page)
            if section['sh_type'] != 'SHT_NOBITS':
                uc.mem_write(addr, section.data())
    uc.mem_map(0x30000000, 0x30000)
    base, tracker, result, stack, stop = 0x30000000, 0x30006000, 0x30006100, 0x30010000, 0x30020000

    def run(frame, seed_x, side, state=3):
        uc.mem_write(base, bytes(frame))
        uc.mem_write(result, bytes(16))
        uc.mem_write(tracker, bytes(0x1000))   # 每次运行都用全新的跟踪器
        uc.mem_write(stack, pack('<IIIII', W, seed_x, H - 1, result, 0))
        uc.mem_write(symbols['g_ring_side'], pack('<b', side))
        for reg, val in ((UC_ARM_REG_R0, tracker), (UC_ARM_REG_R1, state),
                         (UC_ARM_REG_R2, base), (UC_ARM_REG_R3, H),
                         (UC_ARM_REG_SP, stack), (UC_ARM_REG_LR, stop | 1)):
            uc.reg_write(reg, val)
        uc.emu_start(symbols['ring_s3_exit_update'] | 1, stop, count=10000000)
        assert uc.reg_read(UC_ARM_REG_PC) == stop, 'exit update did not return'
        data = bytes(uc.mem_read(result, 10))
        return data[2], data[1], unpack('<hhh', data[4:10])
    return run


def road(edge, left=35):
    frame = bytearray(W * H)
    for y in range(H):
        r = min(W - 1, edge(y))
        frame[y * W + left:y * W + r + 1] = bytes([255]) * (r - left + 1)
    return frame


def mirror_frame(frame):
    out = bytearray(W * H)
    for y in range(H):
        out[y * W:(y + 1) * W] = frame[y * W:(y + 1) * W][::-1]
    return out


def check():
    run = detector()
    scenes = {
        'slanted': road(lambda y: 112 + abs(y - 62)),
        'straight': road(lambda y: 150),
        'steep': road(lambda y: 100 + y // 3),
    }
    ok = True
    for name, frame in scenes.items():
        confirmed, valid, (x, y, bar) = run(frame, 85, 1)
        mconf, mvalid, (mx, my, mbar) = run(mirror_frame(frame), W - 1 - 85, -1)
        print('%-9s left=(%d,%d,bar=%d) valid=%d confirmed=%d' % (name, x, y, bar, valid, confirmed))
        print('%-9s right=(%d,%d,bar=%d) valid=%d confirmed=%d  期望 x=%d y=%d'
              % (name, mx, my, mbar, mvalid, mconf, W - 1 - x, y))
        if (confirmed, valid) != (mconf, mvalid):
            print('  -> confirmed/valid 不一致')
            ok = False
            continue
        if valid:
            if mx != W - 1 - x or my != y:
                print('  -> 角点不镜像')
                ok = False
            if name != 'slanted' and mbar != bar:
                print('  -> 横臂行不一致')
                ok = False
    assert ok, '出口识别左右不对称'
    print('PASS: 出口识别左右完全镜像')


if __name__ == '__main__':
    check()
