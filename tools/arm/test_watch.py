"""Offline EasySA checks. GPL-3.0-or-later."""
import struct
from bench import board, open_menu, menu_index, message, samples, snap


def watch():
    b = board()
    b.put("menu_sel", menu_index(b,"Watch"))
    snap(b, "menu")
    b.put("bs_hold", 1)
    open_menu(b,"Watch")
    assert b.get("bs_watch")
    tones = [(5658, -35), (5740, -80), (5806, -63)]
    for n in range(8):
        b.trace(tones)
        if n == 3:
            snap(b, "watch-learn")
            samples(b, [-10]*450, False)
            b.tap(63, 10)
            assert b.get("bs_paused")
            b.trace([(5880, -18)])
            b.tap(63, 10)
        assert not b.get("bs_n") and not b.get("watch_ready")
    b.trace(tones)
    assert b.get("watch_ready") and not b.get("bs_n")
    snap(b, "watch-quiet")
    moved = [(5658, -34.9), (5740, -48), (5806, -54), (5880, -49)]
    b.trace(moved)
    assert b.get("bs_n") == 2, b.get("bs_n")
    bins = struct.unpack("<4h", b.cpu.mem_read(*b.symbols["bs_idx"]))
    assert abs(5640+bins[0]*320/449-5880)<1
    snap(b, "watch-events")
    b.tap(145, 298)
    assert b.get("watch_step") == 2
    b.trace(moved)
    assert b.get("bs_n")==2
    b.put("actual_rbw_x10", 300)
    b.trace(moved)
    assert not b.get("watch_ready") and not b.get("bs_n")
    for i in range(8):
        b.trace(moved)
    assert b.get("watch_ready") and not b.get("bs_n")
    b.tap(335, 298)
    assert not b.get("watch_ready") and not b.get("bs_n")
    for i in range(8):
        samples(b, [-100]*450)
    samples(b, [-45] + [-100]*448 + [-50])
    assert b.get("bs_n")==2
    b.put("_f_start", b.get("_f_start")+100000)
    b.trace(moved)
    assert not b.get("watch_ready") and not b.get("bs_n")
    b.tap(433, 298)
    open_menu(b,"Band Scan")
    assert not b.get("bs_watch") and b.get("bs_hold")
    print("PASS Watch: eight completed live sweeps, pause, reference, ranking, threshold, edges, grid, RBW, reset and HOLD isolation")



def watch_export():
    b=board()
    b.mount(b"")
    flat=[-89.9]*450
    open_menu(b, "Watch")
    ref=[-100.]*450
    ref[100]=-53.1
    for _ in range(8): samples(b, ref)
    event=[-100.]*450
    event[101]=-50  # One-bin movement of a steady signal.
    event[320]=-63
    samples(b, event)
    assert b.get("bs_n")==1
    assert struct.unpack("<h",b.cpu.mem_read(b.addr("bs_idx"),2))[0]==320
    b.tap(64,10)
    assert b.get("bs_paused")
    samples(b, flat, False)
    csv_x=next(x for x in range(200,450,3) if b.call("ez_status_key_at",x)==1)
    b.tap(csv_x,10)
    csv=b.files()["EZ_261227_123456.csv"].decode("ascii").splitlines()
    assert csv[0]=="Frequency (Hz),Level (dBm)" and len(csv)==451
    assert [float(r.split(",")[1]) for r in csv[1:]]==event
    b.tap(csv_x,10)
    assert b.files()["EZ_261227_123456_01.csv"]==b.files()["EZ_261227_123456.csv"]
    b.fail_io="disk_write"
    b.tap(csv_x,10)
    assert "Saved" not in message(b)
    b.fail_io=None
    b.now+=30000
    b.tap(64,10)
    samples(b, [float("nan")]+flat[1:])
    assert not b.get("watch_ready") and not b.get("bs_valid")
    b.tap(434,297)
    print("PASS one-bin drift, paused CSV, repeat saves, write error and invalid sample")


if __name__ == "__main__":
    watch()
    watch_export()
