"""Exercise EasySA's Cortex-M4 code in Unicorn. GPL-3.0-or-later.
Synthetic sweeps and a virtual SD card. No device, USB or network access.
"""
import math
import sys
from pathlib import Path
import struct
import subprocess
import unicorn as uc
from unicorn import arm_const as arm

if not __debug__:
    raise RuntimeError("Python assertions must be enabled")
BUILD = Path(sys.argv[1] if len(sys.argv) > 1 else "build-easy")
IMAGE, ELF = BUILD/"EasySA4.bin", BUILD/"EasySA4.elf"
OUT = Path(sys.argv[2]) if len(sys.argv)>2 else BUILD/"captures"
FLASH, SRAM, STOP = 0x08000000, 0x20000000, 0x0803fff0
REG = [arm.UC_ARM_REG_R0, arm.UC_ARM_REG_R1, arm.UC_ARM_REG_R2, arm.UC_ARM_REG_R3]
PC, SP, LR = arm.UC_ARM_REG_PC, arm.UC_ARM_REG_SP, arm.UC_ARM_REG_LR


def symtab():
    for line in subprocess.check_output(["arm-none-eabi-nm", "-S", str(ELF)], text=True).splitlines():
        fields = line.split()
        if len(fields) == 4:
            yield fields[3], (int(fields[0], 16), int(fields[1], 16))


class Bench:
    def __init__(self):
        cpu = self.cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB | uc.UC_MODE_MCLASS)
        cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M4)
        self.symbols = dict(symtab())
        self.now = 0  # clock ticks at 10 kHz
        self.stack = {}
        self.mount(None)
        self.pixels = bytearray(480*320*2)
        self.rows = set()
        cpu.mem_map(FLASH, 0x40000, uc.UC_PROT_READ | uc.UC_PROT_EXEC)
        cpu.mem_map(SRAM, 0xa000, uc.UC_PROT_READ | uc.UC_PROT_WRITE)
        cpu.mem_map(0x10000000, 0x2000)  # CCM
        cpu.mem_map(0x40000000, 4096)  # TIM2 CNT when the compiler inlines chVTGetSystemTimeX
        cpu.mem_map(0x40002000, 4096)  # RTC backup registers
        cpu.mem_write(0x40002800, struct.pack("<II", 0x123456, 0x261227))
        cpu.mem_map(0x48000000, 4096)  # GPIO A, jog released
        image = IMAGE.read_bytes()
        cpu.mem_write(FLASH, image)
        # Recreate startup copies for initialized RAM in the linked image.
        for line in subprocess.check_output(["arm-none-eabi-objdump", "-h", str(ELF)], text=True).splitlines():
            f = line.split()
            if len(f) >= 5 and f[1] in (".data", ".ram4_init"):
                size, dest, src = [int(x,16) for x in f[2:5]]
                cpu.mem_write(dest, image[src-FLASH:src-FLASH+size])
        for name, (addr, _) in self.symbols.items():
            if name in ("force_rbw", "adc_vbat_read", "ili9341_bulk", "config_save", "flash_unlock",
                        "disk_initialize", "disk_status", "disk_read", "disk_write", "disk_ioctl",
                        "extStart", "touch_prepare_sense", "gptStart", "gptStartContinuous",
                        "get_fattime", "SD_Inserted", "chSysLock", "chSysUnlock", "chVTGetSystemTimeX",
                        "adc_start_analog_watchdog", "touch_check", "touch_wait_release", "shell_printf", "__stack_chk_fail"):
                cpu.hook_add(uc.UC_HOOK_CODE, self.peripheral, name, begin=addr, end=addr)
        assert self.call("dt_gfx_set_memory", *self.symbols["plot_memory"]) == 1
        self.put("ULTRA_MAX_FREQ", 5327400000)
        self.put("NORMAL_MAX_FREQ", 800000000)
        self.put("ULTRA_THRESHOLD", 700000000)
        self.put("MAX_LO_FREQ", 4350000000)
        self.put("actual_rbw_x10", 8500)
        self.call("set_sweep_points", 450)
        self.put("ez_greet_off", 1)
        self.call("load_LCD_properties")
        self.call("update_min_max_freq")

    def addr(self, name):
        return self.symbols[name][0]

    def put(self, name, n):
        addr, size = self.symbols[name]
        self.cpu.mem_write(addr, n.to_bytes(size, "little"))

    def get(self, name):
        return int.from_bytes(self.cpu.mem_read(*self.symbols[name]), "little")

    def cstr(self, addr):
        return bytes(self.cpu.mem_read(addr, 160)).split(b"\0")[0].decode("ascii")

    def mount(self, data):
        self.card = data is not None
        self.disk = d = bytearray(2880*512)
        self.writes = 0
        self.reads = 0
        d[:11] = b"\xeb\x3c\x90MSDOS5.0"
        struct.pack_into("<HBHBHHBHHH",d,11,512,1,1,2,512,2880,0xf0,9,18,2)
        d[38] = 0x29
        d[43:62] = b"NO NAME    FAT12   "
        d[510:512] = b"\x55\xaa"
        for fat in (512, 5120):
            d[fat:fat+3] = b"\xf0\xff\xff"
            if data:
                d[fat+3:fat+6] = b"\xff\x0f\x00"   # one data cluster
        if data is not None:
            assert len(data) <= 512
            root = 19*512
            d[root:root+11] = b"BANDS   CSV"
            d[root+11] = 0x20
            struct.pack_into("<HI", d, root+26, 2 if data else 0, len(data))
            d[51*512:51*512+len(data)] = data

    def files(self):
        result = {}
        name = ""
        for start in range(19*512, 51*512, 32):
            e = self.disk[start:start+32]
            if e[0] == 0: break
            if e[0] == 0xe5:
                name = ""
                continue
            if e[11] == 15:
                name = (e[1:11]+e[14:26]+e[28:32]).decode("utf-16le") + name
                continue
            key = name.split("\0")[0] or e[:11].decode("ascii")
            name = ""
            cl, size = struct.unpack_from("<HI",e,26)
            content = bytearray()
            while len(content) < size:
                assert 2 <= cl < 2831 and len(content) < len(self.disk)
                start = (51+cl-2)*512
                content.extend(self.disk[start:start+512])
                pos = 512 + cl*3//2
                val = int.from_bytes(self.disk[pos:pos+2],"little")
                cl = (val >> 4 if cl % 2 else val) & 4095
            result[key] = bytes(content[:size])
        return result

    def peripheral(self, cpu, address, size, name):
        a,b,c,d = (cpu.reg_read(i) for i in REG)
        ret = 0
        if name in ("__stack_chk_fail","flash_unlock","shell_printf"):
            raise AssertionError(name)
        if name == getattr(self, "fail_io", None):
            cpu.reg_write(REG[0],1)  # RES_ERROR from a disk operation
            cpu.reg_write(PC,cpu.reg_read(LR))
            return
        if name == "force_rbw":
            # set_rbw still selects the actual filter from the linked table.
            # Stub only the SPI transfer and return the selected entry's RBWx10.
            addr, size = self.symbols["RBW_choices"]
            assert size==9*12 and a < 9
            ret = int.from_bytes(cpu.mem_read(addr + a*12 + 6, 2), "little")
            self.put("SI4463_rbw_selected",a)
        elif name == "touch_check":
            ret = 2
        elif name == "adc_vbat_read":
            ret = getattr(self, "vbat", 4056)
        elif name == "chVTGetSystemTimeX":
            ret = self.now
        elif name == "SD_Inserted":
            ret = int(self.card)
        elif name == "get_fattime":
            ret = (46<<25) | (12<<21) | (27<<16)
        elif name in ("disk_initialize", "disk_status"):
            ret = int(not self.card)
        elif name in ("disk_read","disk_write"):
            sectors = len(self.disk)//512
            assert a == 0 and c < sectors and 0 < d <= sectors-c and self.card
            start, end = c*512,(c+d)*512
            if name == "disk_read":
                self.reads += 1
                cpu.mem_write(b,bytes(self.disk[start:end]))
            else:
                self.disk[start:end] = cpu.mem_read(b,end-start)
                self.writes += 1
        elif name == "disk_ioctl":
            assert a == 0 and b == 0
        elif name == "ili9341_bulk":
            assert a == 0 and c == 480 and 0 <= b < b+d <= 320
            self.pixels[b*960:(b+d)*960] = cpu.mem_read(self.addr("spi_buffer"),d*960)
            self.rows.update(range(b,b+d))
        cpu.reg_write(REG[0],ret)
        cpu.reg_write(PC,cpu.reg_read(LR))

    def call(self, name, *args):
        cpu = self.cpu
        # Observe stack writes made by this emulated call only.
        base, capacity = self.symbols["waThread1"]
        top = (base + capacity) & ~7
        available = 1536 if capacity >= 1536 + 312 else 1224
        assert capacity >= available
        pattern = b"\xa5"*available
        cpu.mem_write(top-len(pattern),pattern)
        cpu.mem_write(0x40000024, struct.pack('<I', self.now & 0xffffffff))
        cpu.reg_write(SP, top)
        cpu.reg_write(LR, STOP | 1)
        for reg, val in zip(REG, args):
            cpu.reg_write(reg, val)
        try:
            cpu.emu_start(self.addr(name)|1, STOP, count=28000000)
        except uc.UcError as exc:
            raise RuntimeError(f"{name} PC={cpu.reg_read(PC):08x}") from exc
        assert cpu.reg_read(PC) == STOP, (name, hex(cpu.reg_read(PC)))
        assert cpu.reg_read(SP) == top
        after = bytes(cpu.mem_read(top-len(pattern),len(pattern)))
        used = len(after.lstrip(b"\xa5"))
        assert used < len(pattern)-16, (name,used)
        self.stack[name] = max(used,self.stack.get(name,0))
        return cpu.reg_read(REG[0])

    def tap(self, x, y):
        self.now += 3000
        self.put("completed", 0)
        self.put("remote_mouse_down", 1)
        self.call("touch_set", x, y)
        self.call("handle_touch_interrupt")
        self.call("ui_process")
        self.put("remote_mouse_down", 0)

    def trace(self, tones):
        start = self.get("_f_start")
        count = self.get("_f_count")
        span = self.get("_f_delta")*count + self.get("_f_error")
        step = span/count
        assert count == 449
        samples = []
        for i in range(count+1):
            mhz = (start + i*step) / 1e6
            floor = -102.0 + 2*math.sin(12*i) + 1.25*math.cos(0.71*i)
            samples.append(max([floor] + [level - 5*((mhz-center)/max(1,step/1e6))**2
                                           for center,level in tones]))
        self.cpu.mem_write(self.addr("measured"), struct.pack("<450f",*samples))
        self.put("completed", 1)
        self.call("ui_process")
        self.put("completed", 0)

    def save(self, name):
        assert len(self.rows) == 320 and not self.get("overflow")
        OUT.mkdir(parents=True,exist_ok=True)
        rgb = bytearray()
        for (v,) in struct.iter_unpack(">H", self.pixels):
            rgb.extend(((v>>11)*255//31, ((v>>5)&63)*255//63, (v&31)*255//31))
        (OUT/(name+".ppm")).write_bytes(b"P6\n480 320\n255\n" + rgb)
        print(name, self.get("n_prims"), self.get("n_points"), self.get("n_text"))
        self.rows.clear()


def choose_row(b,i,n):
    y = 24 + int((i+.5)*min(34,248//n))
    if b.get("list_sel") != i:
        b.tap(108,y)
        assert b.get("list_sel") == i
    b.tap(108,y)


def message(b):
    ptr = b.get("ez_note")
    return b.cstr(ptr) if ptr else ""


def board():
    b = Bench()
    # SET_ULTRA from the Settings list with config_save stubbed in Bench.
    b.call("list_choose", 2)
    b.put("bs_band", 9)
    b.call("go", 0)
    b.call("ez_redraw")
    return b


def snap(b, name):
    b.rows.clear()
    b.put("M", 0)
    b.call("ez_redraw")
    b.save(name)


def samples(b, values, complete=True):
    assert len(values) == 450
    b.cpu.mem_write(b.addr("measured"), struct.pack("<450f", *values))
    b.put("completed", int(complete))
    b.call("ui_process")
    b.put("completed", 0)


def menu_index(b, label):
    table, size = b.symbols["menu_label"]
    labels = [b.cstr(addr) for addr in struct.unpack("<"+"I"*(size//4), b.cpu.mem_read(table, size))]
    return labels.index(label)


def open_menu(b, label):
    assert b.get("ez_screen")==0
    i = menu_index(b, label)
    count = b.symbols["menu_label"][1] // 4
    y = 24 + int((i+0.5)*min(44,248//count))
    if b.get("menu_sel") != i:
        b.tap(104, y)
        assert b.get("menu_sel")==i
    b.tap(104, y)
