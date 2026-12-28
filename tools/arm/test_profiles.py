"""Offline EasySA checks. GPL-3.0-or-later."""
import struct
from bench import board, open_menu, menu_index, message, snap


def profile_media(b, slot, side):
    key = f"EZP{slot}{side}   PRF".encode("ascii")
    root = next(off for off in range(19*512, 51*512, 32) if b.disk[off:off+11] == key)
    cl, size = struct.unpack_from("<HI", b.disk, root+26)
    assert size == 96 and cl >= 2
    return (51+cl-2)*512


def profiles():
    import zlib
    b = board()
    def open_list():
        assert b.get("ez_screen")==0
        open_menu(b,"SD Profiles")
        assert b.get("ez_screen")==1 and b.get("list_kind")==5
    def do_save(slot=0):
        if slot:
            b.tap(105,24 + 31*slot + 13)
            assert b.get("list_sel")==slot
        b.tap(335,298)
        assert b.get("prof_action")==2, message(b)
        b.tap(105,298)
        assert b.get("ez_screen")==0, message(b)
        return message(b)
    b.call("menu_open",menu_index(b,"SD Profiles"))
    assert "No SD" in message(b) and b.get("ez_screen")==0
    b.mount(b"")
    b.now += 30000
    open_list()
    b.tap(240,298)
    assert "Empty" in message(b) and b.writes==0
    b.now += 30000
    b.tap(335,298)
    snap(b,"profiles-save")
    b.tap(375,298)
    assert b.get("prof_action")==0 and b.writes==0
    fields = dict(sc_target=5805000000, sc_span=4, bs_band=9, bs_hold=1,
        tx_att=60, tx_limit=3, tx_band=1,
        gen_freq=89000000, gen_step=2, gen_mod=1,
        filt_start=2020, filt_stop=50500, cust_lo=442000, cust_hi=444000)
    if "cp_center" in b.symbols: fields.update(cp_center=915000000, cp_width=62500)
    if "watch_step" in b.symbols: fields.update(watch_step=3)
    for key,n in fields.items(): b.put(key,n)
    before = bytes(b.cpu.mem_read(*b.symbols["config"]))
    assert "verified" in do_save()
    off_a = profile_media(b,1,"A")
    first = bytes(b.disk[off_a:off_a+96])
    assert zlib.crc32(first[:92]) == int.from_bytes(first[92:],"little")
    b.put("sc_target",868100000)
    open_list()
    assert "verified" in do_save()
    off_b = profile_media(b,1,"B")
    assert bytes(b.disk[off_a:off_a+96])==first
    b.put("sc_target",868300000)
    open_list()
    assert "verified" in do_save()
    assert struct.unpack_from("<I",b.disk,off_a+4)[0]==3
    assert struct.unpack_from("<I",b.disk,off_b+4)[0]==2
    # Store a custom band and verify the full 64-bit signal target.
    b.put("bs_band",255)
    b.put("sc_target",5806000000)
    open_list()
    assert "verified" in do_save(7)
    b.now += 30000
    open_list()
    snap(b,"profiles")
    writes = b.writes
    b.put("bs_band",0)
    b.put("gen_on",1)
    b.put("sc_target",650000000)
    if "watch_step" in b.symbols: b.put("watch_step",0)
    if "cp_center" in b.symbols: b.put("cp_center",10000000)
    b.tap(110,255)
    b.tap(240,298)
    assert b.get("prof_action")==1
    snap(b,"profiles-load")
    b.tap(100,298)
    assert b.get("bs_band")==255 and b.get("sc_target")==5806000000
    assert b.get("gen_on")==0 and b.writes==writes
    # A changed card or record after the ask screen cancels the load.
    open_list()
    b.tap(240,298)
    b.disk[off_a+23] ^= 0x40
    b.tap(100,298)
    assert b.get("sc_target")==5806000000 and "changed" in message(b)
    b.tap(438,295)
    open_list()
    b.now+=30000
    snap(b,"profiles-recovery")
    b.tap(335,298)
    assert b.get("prof_action")==0 and "damaged" in message(b)
    b.tap(240,298)
    b.tap(100,298)
    fields.update(sc_target=868100000)
    for key,n in fields.items(): assert b.get(key)==n,(key,b.get(key),n)
    assert not b.get("gen_on") and b.writes==writes
    assert bytes(b.cpu.mem_read(*b.symbols["config"]))==before
    # Semantically invalid field even with a valid CRC.
    b.disk[off_b+62]=198
    struct.pack_into("<I",b.disk,off_b+92,zlib.crc32(b.disk[off_b:off_b+92]))
    b.put("sc_target",400000000)
    open_list()
    b.tap(240,298)
    assert "Invalid" in message(b) and b.get("sc_target")==400000000 and b.writes==writes
    b.tap(435,298)
    b.mount(b"")
    for fat in (512,5120): b.disk[fat+3:fat+4608]=bytes([255])*(4608-3)
    open_list()
    assert "failed" in do_save() and not any("EZP" in f for f in b.files())
    print("PASS profiles: missing/full card, empty slot, cancel, A/B rotation, custom band, 64-bit recall, CRC, stale card, fallback, invalid range, generator off, no config writes")


def fat32():
    # A 35.8 MB FAT32 superfloppy with two FATs. Exercise the real profile
    # actions, including re-opening and alternating all eight A/B records.
    b = board()
    b.card = True
    sectors, reserved, fat = 70000,32,550
    d = b.disk = bytearray(sectors*512)
    d[:11] = b"\xeb\x58\x90MSDOS5.0"
    struct.pack_into("<HBH",d,11,512,1,reserved)
    d[16],d[21] = 2,0xf8
    struct.pack_into("<II",d,32,sectors,fat)
    struct.pack_into("<IHH",d,44,2,1,6)
    d[66]=0x29
    d[71:90] = b"MEASURE    FAT32   "
    d[510:512]=b"\x55\xaa"
    struct.pack_into("<I",d,512,0x41615252)
    struct.pack_into("<III",d,512+484,0x61417272,0xffffffff,0xffffffff)
    d[1022:1024]=b"\x55\xaa"
    d[6*512:8*512]=d[:1024]
    for pos in (reserved,reserved+fat):
        struct.pack_into("<III",d,pos*512,0xffffff8,0xfffffff,0xfffffff)
    def open_slot(slot):
        b.call("menu_open",menu_index(b,"SD Profiles"))
        assert b.get("list_kind")==5 and b.get("ez_screen")==1, message(b)
        b.put("list_sel",slot)
    def action(which):
        b.call("profile_action",which,0)
        assert b.get("prof_action")==which, message(b)
        b.call("profile_action",which,1)
    for step in range(3):
        for slot in range(8):
            open_slot(slot)
            b.put("sc_target",5640000000+step*1000000+slot*30000)
            if "cp_center" in b.symbols: b.put("cp_center",433920000+slot*1000000)
            action(2)
            assert "verified" in message(b), message(b)
    root = (reserved+2*fat)*512
    names = [bytes(d[i:i+11]) for i in range(root,root+512,32)]
    assert set(names)=={f"EZP{slot}{side}   PRF".encode() for slot in range(1,9) for side in "AB"}
    writes = b.writes
    for slot in range(8):
        open_slot(slot)
        action(1)
        assert b.get("sc_target")==5642000000+slot*30000
        if "cp_center" in b.symbols: assert b.get("cp_center")==433920000+slot*1000000
    assert b.writes==writes
    # Transport faults must not produce success or erase the newest copy.
    for fault in ("disk_write","disk_ioctl"):
        open_slot(3)
        b.put("sc_target",1000000000)
        b.fail_io = fault
        action(2)
        b.fail_io = None
        assert "failed" in message(b)
        open_slot(3)
        action(1)
        # A failed sync may leave a complete, newer record. Generation 3 must
        # always survive, even if generation 4 has just reached the medium.
        assert b.get("sc_target") in (5642090000,1000000000)
        ent=root+32*names.index(b"EZP4A   PRF")
        cl=struct.unpack_from("<H",d,ent+26)[0]
        addr=root+(cl-2)*512
        assert struct.unpack_from("<IQ",d,addr+4)==(3,5642090000)
    assert d[reserved*512:(reserved+fat)*512]==d[(reserved+fat)*512:root]
    print("PASS FAT32: 8 slots x 3 generations, 16 records, dual FAT, exact 64-bit recall, write and sync faults")


if __name__ == "__main__":
    profiles()
    fat32()
