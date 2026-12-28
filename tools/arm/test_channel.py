"""Offline EasySA checks. GPL-3.0-or-later."""
import struct
import math
from bench import board, message, open_menu, samples, snap


def keypad(b, key_x, value, unit):
    b.tap(key_x, 297)
    assert b.get("ez_screen")==8
    keys = bytes(b.cpu.mem_read(*b.symbols["ez_kp_order"]))
    for code in [10 if c=="." else int(c) for c in str(value)] + [unit]:
        i = keys.index(code)
        b.tap(60+120*(i%4),124+56*(i//4))


def channel():
    b = board()
    b.mount(b"")
    open_menu(b,"Channel Power")
    assert b.get("ez_screen") == 12 and b.get("cp_width")==125000
    assert b.get("cp_center") == 433920000
    print("Auto RBW", b.get("actual_rbw_x10")*100, "Hz")
    v = [-96.]*150 + [-55.]*150 + [-89.]*150
    v[190] = -35
    def compare(values, rbw):
        b.put("actual_rbw_x10", rbw//100)
        samples(b, values)
        assert b.get("cp_valid") and not b.get("cp_bad")
        width = b.get("cp_width")
        assert b.get("_f_start") == b.get("cp_center")-width*3//2
        actual = struct.unpack("<3f", b.cpu.mem_read(*b.symbols["channel_power"]))
        for c in range(3):
            mw = sum(10**(db/10) for db in values[150*c:150*c+150])*width/(150*rbw)
            assert abs(actual[c]-10*math.log10(mw))<0.001, (width,rbw,actual[c],mw)
        return actual
    expected = compare(v, 3000)
    snap(b, "channel")
    samples(b, [-5.]*450, False)
    csv_x = next(x for x in range(200,450,3) if b.call("ez_status_key_at",x)==1)
    b.tap(csv_x,10)
    data = b.files()["EZ_261227_123456.csv"].decode("ascii").splitlines()
    assert len(data)==2 and data[0].startswith("Center (Hz),Width (Hz),RBW (Hz)")
    cols = [float(x) for x in data[1].split(",")]
    assert cols[:3]==[433920000,125000,3000] and len(cols)==6, data
    assert all(abs(a-e)<0.011 for a,e in zip(cols[3:],expected))
    # Saving again in the same RTC second leaves the first file intact.
    b.tap(csv_x,10)
    assert set(b.files())=={'BANDS   CSV','EZ_261227_123456.csv','EZ_261227_123456_01.csv'}
    assert b.files()["EZ_261227_123456.csv"]==b.files()["EZ_261227_123456_01.csv"]
    b.fail_io="disk_write"
    b.tap(csv_x,10)
    assert "Saved" not in message(b)
    b.fail_io=None
    b.now += 30000
    for w in (250000,500000,62500,125000):
        b.tap(240,298)
        assert b.get("cp_width")==w and not b.get("cp_valid")
        compare(v,5000)
    for f in (868100000,915000000,433920000):
        b.tap(145,298)
        assert b.get("cp_center")==f and not b.get("cp_valid")
    keypad(b,335,"7.5",14)   # kHz outside the supported range
    assert b.get("cp_width")==125000 and "Width" in message(b)
    b.now += 30000
    keypad(b,335,"375",14)
    assert b.get("cp_width")==375000
    keypad(b,45,"5806",13)
    assert b.get("cp_center")==5806000000 and b.get("cp_range")
    compare([-120.]*450, 5000)
    snap(b,"channel-harm")
    for rbw in (0,8500):
        b.put("actual_rbw_x10",rbw)
        samples(b,v)
        assert not b.get("cp_valid") and b.get("cp_bad")
    b.put("actual_rbw_x10",100)
    samples(b, [float("nan")]+v[1:])
    assert not b.get("cp_valid")
    keypad(b,45,"0.1",13)
    assert not b.get("cp_range") and not b.get("cp_valid") and not b.get("sweep_mode") & 1
    snap(b, "channel-limit")
    print("PASS RF input power: independent linear integration within 0.001 dB, four widths, three centers, custom, CSV, invalid RBW, NaN and limits")


def automatic_widths():
    b = board()
    b.call("set_sweep_points", 101)
    b.call("set_RBW", 100)
    open_menu(b,"Channel Power")
    assert b.get("ez_screen")==12
    flat = [-89.9]*450
    for w in (25000,25600,31250,62500,125000,250000,375000,500000,999998,1000000,
              2500000,5000000,10000000,12500000,20000000):
        b.put("cp_width", w)
        b.call("cp_apply")
        samples(b, flat)
        rbw = b.get("actual_rbw_x10")*100
        assert b.get("cp_valid") and rbw and b.get("cp_rbw")*100==rbw, (w,rbw)
        levels = struct.unpack("<3f", b.cpu.mem_read(*b.symbols["channel_power"]))
        expected = flat[0] + 10*math.log10(w/rbw)
        assert max(abs(db-expected) for db in levels)<.001, (w,rbw,levels,expected)
    center = b.get("cp_center")
    b.call("ez_remote_jog",1)
    b.call("ui_process")
    assert b.get("cp_center")==center+20000000 and not b.get("cp_valid")
    b.tap(434,297)
    assert b.get("_f_count")==100 and b.get("actual_rbw_x10")==100
    print("PASS 15 automatic widths, jog and restoring the previous sweep")


if __name__ == "__main__":
    channel()
    automatic_widths()
