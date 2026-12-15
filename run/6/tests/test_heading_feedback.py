from test_zebra_detection import *
def env(f):return dict(zip(f.__code__.co_freevars,[c.cell_contents for c in f.__closure__]))
import test_zebra_detection as z
import unicorn
def cpu(*args):
    u=Uc(UC_ARCH_ARM, UC_MODE_THUMB | unicorn.UC_MODE_MCLASS)
    u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
    return u
z.Uc=cpu
run=machine()
z.Uc=Uc
call=env(run)['call']
u=env(call)['uc']
sym=env(call)['symbols']
u.reg_write(UC_ARM_REG_FPEXC,0x40000000)
u.reg_write(UC_ARM_REG_C1_C0_2,0xf00000)
def check(k,offset=0,missing=False,noise=False):
    left,right=[],[]
    for y in range(120):
        d=max(-15,min(15,y-80))
        w=80+4*round(d/2)
        x=round(94+offset*w+k*d)+(25 if noise and y==70 else 0)
        left.append(x-w//2)
        right.append(x+w//2)
    for key,data in [('left_line',left),('right_line',right),('img_edge_valid',[3]*120),('img_line_valid',[1 if missing else 2]*120)]:
        u.mem_write(sym[key],bytes(data))
    call('heading_feedback',(),())
    return unpack('<f',pack('<I',u.reg_read(UC_ARM_REG_S0)))[0]
values=[check(0),check(0,.25),check(.5),check(-.5),check(1),check(-1),check(1,missing=True),check(.5,noise=True)]
print(values)
assert abs(values[0])<.01 and abs(values[1])<.01
assert 1.3<values[2]<1.8 and abs(values[2]+values[3])<.12
assert values[4:7]==[2,-2,0] and abs(values[-1]-values[2])<.12
