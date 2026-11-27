"""左右对称性验证：把同一张左环图片水平翻转后交给右环路径，
结果必须是镜像一致的（preidentified / lower / middle / upper 全部对应）。

这样可以把"代码不对称"和"真实画面不对称"分开。
"""
from pathlib import Path
from struct import pack, unpack_from
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import *

AXF = Path(__file__).resolve().parents[1] / 'mdk/Objects/rt1064.axf'
W, H = 188, 120


def load():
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
    return uc, symbols


def approach_frame():
    """左环入口：图像左侧是内岛（黑），右侧是外侧边界（直）。"""
    frame = bytearray([255]) * (W * H)
    for y in range(H):
        frame[y * W + 160:(y + 1) * W] = bytes(28)   # 右侧黑区（外侧墙）
        edge = 70 if y <= 30 else -1
        if abs(y - 62) <= 8:
            edge = 60 - abs(y - 62)
        if y >= 103:
            edge = 32
        if edge >= 0:
            frame[y * W:y * W + edge + 1] = bytes(edge + 1)   # 左侧黑区（内岛）
    return frame


def run_aux(uc, symbols, frame):
    base, left, mid, right, stack, stop = 0x30000000, 0x30006000, 0x30006100, 0x30006200, 0x30010000, 0x30020000
    uc.mem_write(base, bytes(frame))
    uc.mem_write(left, bytes([199]) * 0x300)
    uc.mem_write(stack, pack('<III', left, mid, right))
    for reg, value in ((UC_ARM_REG_R0, base), (UC_ARM_REG_R1, H),
                       (UC_ARM_REG_R2, W), (UC_ARM_REG_R3, 100),
                       (UC_ARM_REG_SP, stack), (UC_ARM_REG_LR, stop | 1)):
        uc.reg_write(reg, value)
    uc.emu_start(symbols['auxiliary_process'] | 1, stop, count=10000000)
    return (list(uc.mem_read(left, H)), list(uc.mem_read(mid, H)),
            list(uc.mem_read(right, H)), list(uc.mem_read(symbols['img_edge_valid'], H)))


def detect(uc, symbols, frame, left, right, flags, side):
    base, la, ra, fa, oa = 0x30000000, 0x30006000, 0x30006200, 0x30006400, 0x30006600
    stack, stop = 0x30010000, 0x30020000
    uc.mem_write(base, bytes(frame))
    uc.mem_write(la, bytes(left) + bytes(256 - H))
    uc.mem_write(ra, bytes(right) + bytes(256 - H))
    uc.mem_write(fa, bytes(flags) + bytes(256 - H))
    uc.mem_write(oa, bytes(64))
    uc.mem_write(symbols['g_ring_side'], pack('<b', side))
    uc.mem_write(stack, pack('<III', ra, fa, oa))
    for reg, value in ((UC_ARM_REG_R0, base), (UC_ARM_REG_R1, H), (UC_ARM_REG_R2, W),
                       (UC_ARM_REG_R3, la), (UC_ARM_REG_SP, stack),
                       (UC_ARM_REG_LR, stop | 1)):
        uc.reg_write(reg, value)
    uc.emu_start(symbols['ring_s1_detect'] | 1, stop, count=10000000)
    assert uc.reg_read(UC_ARM_REG_PC) == stop, 'ring_s1_detect did not return'
    raw = bytes(uc.mem_read(oa, 22))
    pts = [unpack_from('<hhB', raw, 4 + 6 * i) for i in range(3)]
    return raw[0], raw[1], raw[2], pts


def mirror(values, width=W):
    return [width - 1 - v if 0 <= v < width else v for v in values]


def check():
    frame = approach_frame()
    uc, symbols = load()
    left, mid, right, flags = run_aux(uc, symbols, frame)

    # 左环路径（原图）
    pre_l, conf_l, miss_l, pts_l = detect(uc, symbols, frame, left, right, flags, 1)

    # 右环路径（镜像图 + 镜像边界）
    flip = bytearray(W * H)
    for y in range(H):
        row = frame[y * W:(y + 1) * W]
        flip[y * W:(y + 1) * W] = row[::-1]
    l2, m2, r2, f2 = run_aux(uc, symbols, flip)
    pre_r, conf_r, miss_r, pts_r = detect(uc, symbols, flip, l2, r2, f2, -1)

    print('left : pre=%d conf=%d miss=%d %s' % (pre_l, conf_l, miss_l, pts_l))
    print('right: pre=%d conf=%d miss=%d %s' % (pre_r, conf_r, miss_r, pts_r))

    assert pre_l == pre_r, ('preidentified 不一致', pre_l, pre_r)
    assert conf_l == conf_r, ('confirmed 不一致', conf_l, conf_r)
    assert miss_l == miss_r, ('lower_missing 不一致', miss_l, miss_r)
    for i, name in enumerate(('lower', 'middle', 'upper')):
        xl, yl, vl = pts_l[i]
        xr, yr, vr = pts_r[i]
        assert vl == vr, ('%s valid 不一致' % name, vl, vr)
        if vl:
            assert yl == yr, ('%s y 不一致' % name, (xl, yl), (xr, yr))
            assert xl == W - 1 - xr, ('%s x 不镜像' % name, (xl, yl), (xr, yr))
    print('PASS: 左侧与镜像后的右侧判定完全一致')


if __name__ == '__main__':
    check()
