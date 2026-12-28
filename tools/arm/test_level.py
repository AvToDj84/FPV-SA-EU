"""Offline EasySA checks. GPL-3.0-or-later."""
import struct
from bench import Bench, choose_row, snap, uc, arm, REG, PC, LR, open_menu


CONFIG = 0x0803c000


class LevelBench(Bench):
    def __init__(self, ultra=1):
        super().__init__()
        self.ultra = ultra
        self.scenario = "pass"
        self.ref = []
        self.acquired = []
        self.saves, self.erases, self.programs = 0, 0, 0
        for name in ("flash_erase_page","flash_program_half_word","chThdSleep",
                     "test_acquire","test_validate","set_calibration_freq","marker_to_value",
                     "sendConfig","determine_direct_test_freq","determine_lpf_test_level","ili9341_clear_screen"):
            a = self.addr(name)
            self.cpu.hook_add(uc.UC_HOOK_CODE, self.peripheral, name, begin=a, end=a)
        # Simulated settings with a distinct nonzero output correction.
        base = self.addr("config")
        self.cpu.mem_write(base+3136, bytes([ultra,0,1]))
        self.cpu.mem_write(base+100,struct.pack("<f",1.125))
        self.cpu.mem_write(base+3150,bytes([1]))
        self.call("config_save")
        assert self.call("config_recall")==0
        self.saves, self.erases, self.programs = 0, 0, 0
        # Live correction distinct from flash must survive the preliminary test.
        self.cpu.mem_write(base+100,struct.pack("<f",1.25))
        self.call("update_min_max_freq")
        open_menu(self, "Settings")
        self.call("ez_redraw")

    def peripheral(self,cpu,address,size,name):
        a,b = (cpu.reg_read(r) for r in REG[:2])
        ret = 0
        if name=="config_save":
            self.saves += 1
            return  # do run config_save
        elif name=="flash_unlock":
            pass
        elif name=="flash_erase_page":
            assert a in (CONFIG,CONFIG+2048)
            self.erases += 1
            cpu.mem_write(a,bytes([255])*2048)
        elif name=="flash_program_half_word":
            assert CONFIG <= a < CONFIG+3176 and a % 2 == 0
            self.programs += 1
            if self.scenario!="verify" or a!=CONFIG:
                cpu.mem_write(a,struct.pack("<H",b))
        elif name=="test_acquire":
            self.acquired.append(a)
            level = -82.0 if self.scenario=="cable" and a==6 else -35.3
            self.put("peakFreq",30000000)
            self.cpu.mem_write(self.addr("peakLevel"),struct.pack("<f",level))
            self.cpu.mem_write(self.addr("measured"),struct.pack("<450f",*([level]*450)))
        elif name=="test_validate":
            ret = 2 if (self.scenario=="bad-bpf" and a==6) or (self.scenario=="bad-test" and a==3) else 1
        elif name=="set_calibration_freq":
            self.ref.append(a)
        elif name=="marker_to_value":
            stage = self.get("calibration_stage")
            level = -35.3
            if self.scenario=="late" and stage==3: level=-100.0
            if self.scenario=="nan" and stage==5: level=float("nan")
            cpu.reg_write(arm.UC_ARM_REG_S0,struct.unpack("<I",struct.pack("<f",level))[0])
        elif name=="touch_check" and self.get("test_wait"):
            ret = 3
        elif name not in ("chThdSleep","ili9341_clear_screen","sendConfig","determine_direct_test_freq","determine_lpf_test_level"):
            return super().peripheral(cpu,address,size,name)
        cpu.reg_write(REG[0],ret)
        cpu.reg_write(PC,cpu.reg_read(LR))

    def cfg(self):
        return bytes(self.cpu.mem_read(*self.symbols["config"]))

    def saved(self):
        return bytes(self.cpu.mem_read(CONFIG,4096))

    def start_level(self):
        choose_row(self,4,11)
        assert self.get("ez_screen")==10 and self.get("level_phase")==1
        assert not self.get("sweep_mode") and not self.saves
        self.tap(110,297)
        assert self.get("sweep_mode")==8

    def finish_test(self):
        before = self.cfg(), self.saved()
        self.call("selftest",0)
        assert self.get("sweep_mode")==1
        self.put("completed",1)
        self.call("ui_process")
        self.put("completed",0)
        assert not self.saves and not self.get("sweep_mode")
        assert self.get("st_phase")==2
        assert (self.cfg(), self.saved())==before

    def run_level(self,scenario):
        self.scenario = scenario
        self.tap(110,297)
        assert self.get("sweep_mode")==4 and self.get("level_phase")==2
        assert not self.saves
        before = self.cfg(), self.saved()
        if scenario=="pass" and self.ultra: snap(self,"level-running")
        self.call("calibrate")
        self.put("sweep_mode",0)  # Thread1 after SWEEP_CALIBRATE
        self.put("completed",0)
        self.call("ui_process")
        assert self.ref[-1]==0xffffffff, self.ref
        assert not any(self.get(n) for n in ("in_calibration","force_signal_path","in_selftest","staging_levels"))
        assert self.cfg()[3136]==self.ultra and self.cfg()[3138]==1
        assert self.cfg()[100:104]==struct.pack("<f",1.25)
        if scenario in ("pass","verify"):
            assert (self.saves,self.erases,self.programs)==(1,2,1588), (self.saves,self.erases,self.programs)
            if scenario=="pass":
                assert self.get("level_phase")==3
                assert self.cfg()==self.saved()[:3176] and self.cfg()[3137]==1
                assert self.call("config_recall")==0
            else:
                assert self.get("level_phase")==5 and self.cfg()==before[0]
                assert self.call("config_recall")!=0
        else:
            assert self.get("level_phase")==4 and (self.cfg(),self.saved())==before
            assert not self.saves and not self.erases and not self.programs
        print("Level",scenario,"saves",self.saves,"acquisitions",len(self.acquired),"stack writes",max(self.stack.values()))


def level():
    b=LevelBench()
    snap(b,"settings")
    choose_row(b,4,11)
    snap(b,"level-connect")
    b.tap(380,295)
    assert b.get("level_phase")==0 and not b.saves
    b.start_level()
    b.finish_test()
    assert b.acquired==list(range(14)), b.acquired
    snap(b,"level-confirm")
    b.run_level("pass")
    snap(b,"level-success")
    b.tap(110,295)
    assert b.get("level_phase")==0 and b.get("list_kind")==0
    b=LevelBench(0)
    b.start_level()
    b.finish_test()
    b.run_level("pass")
    b=LevelBench()
    b.start_level()
    b.finish_test()
    b.tap(380,295)  # cancel a pass and start a second test
    b.start_level()
    b.put("sweep_mode",1)   # interrupted before calling selftest()
    b.call("ui_process")
    assert b.get("st_failed") and not b.saves
    b.tap(110,297)
    assert b.get("sweep_mode")==8 and not b.saves
    for case in ("cable","late","bad-bpf","nan","verify"):
        b=LevelBench()
        b.start_level()
        b.finish_test()
        b.run_level(case)
        if case in ("late","verify"): snap(b,"level-"+case)
    b=LevelBench()
    b.scenario="bad-test"
    b.start_level()
    b.finish_test()
    assert b.get("st_failed") and b.get("level_phase")==1
    b.tap(110,297)
    assert b.get("sweep_mode")==8 and not b.saves
    print("PASS gated normal calibration, Ultra on/off, one verified save, failed or interrupted test, bad cable, mid-run rollback, readback failure and output preservation")


if __name__ == "__main__":
    level()
