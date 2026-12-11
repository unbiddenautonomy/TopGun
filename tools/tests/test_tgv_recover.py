"""tgv_recover.py: whole, truncated, and damaged .TGV files become a valid MJPEG .avi with every complete frame."""

import shutil
import struct
import subprocess

import pytest

from scene_renderer import SceneRenderer, Target
from tgv_recover import main, scan, write_avi


def make_tgv(n=12, w=320, h=240, interval_ms=50, boot_id=0x1234ABCD):
    r = SceneRenderer(w, h)
    frames = []
    out = b"TGV1" + struct.pack("<HHII", w, h, 0, boot_id)
    for i in range(n):
        jpeg = r.render((0.0, 0.1 * i, -1.0), (1.0, 0.0, 0.0, 0.0), Target())
        frames.append(jpeg)
        out += b"TGFR" + struct.pack("<II", 1000 + i * interval_ms, len(jpeg)) + jpeg
    return out, frames


def parse_avi(data):
    assert data[:4] == b"RIFF" and data[8:12] == b"AVI "
    assert struct.unpack_from("<I", data, 4)[0] == len(data) - 8
    movi = data.find(b"movi")
    idx = data.find(b"idx1")
    frames = []
    pos = movi + 4
    while pos < idx - 8:
        tag, size = data[pos:pos + 4], struct.unpack_from("<I", data, pos + 4)[0]
        assert tag == b"00dc"
        frames.append(data[pos + 8:pos + 8 + size])
        pos += 8 + size + (size & 1)
    n_idx = struct.unpack_from("<I", data, idx + 4)[0] // 16
    for k in range(n_idx):
        tag, flags, off, size = struct.unpack_from("<4sIII", data, idx + 8 + 16 * k)
        assert tag == b"00dc" and data[movi + off:movi + off + 4] == b"00dc" and size == len(frames[k])
    usec = struct.unpack_from("<I", data, data.find(b"avih") + 8)[0]
    return frames, n_idx, usec


def test_whole_file(tmp_path):
    tgv, frames = make_tgv()
    res = scan(tgv)
    assert res.header_ok and (res.width, res.height, res.boot_id) == (320, 240, 0x1234ABCD)
    assert [f.jpeg for f in res.frames] == frames and res.skipped == 0
    out = tmp_path / "a.avi"
    write_avi(res.frames, res.width, res.height, out)
    got, n_idx, usec = parse_avi(out.read_bytes())
    assert got == frames and n_idx == len(frames) and usec == 50000


def test_cut_off_tail_and_damaged_record(tmp_path):
    tgv, frames = make_tgv()
    cut = tgv[:-500]                          # the last record is incomplete
    damaged = bytearray(cut)
    second = damaged.find(b"TGFR", 20)
    struct.pack_into("<I", damaged, second + 8, 999999)   # absurd length in record 2
    res = scan(bytes(damaged))
    assert [f.jpeg for f in res.frames] == [frames[0]] + frames[2:-1]
    assert res.skipped == 2


def test_missing_header_still_recovers(tmp_path):
    tgv, frames = make_tgv(n=3)
    res = scan(b"\x00" * 7 + tgv[16:])
    assert not res.header_ok and len(res.frames) == 3 and (res.width, res.height) == (320, 240)


def test_command_line(tmp_path, capsys):
    tgv, frames = make_tgv(n=5)
    src = tmp_path / "TG1234AB.TGV"
    src.write_bytes(tgv)
    assert main([str(src), str(tmp_path / "out.avi")]) == 0
    assert "5 frames" in capsys.readouterr().out
    (tmp_path / "empty.TGV").write_bytes(b"TGV1" + bytes(12))
    assert main([str(tmp_path / "empty.TGV"), str(tmp_path / "x.avi")]) == 1


@pytest.mark.skipif(shutil.which("ffprobe") is None, reason="ffprobe not installed")
def test_ffprobe_reads_the_avi(tmp_path):
    tgv, frames = make_tgv(n=8)
    res = scan(tgv)
    out = tmp_path / "p.avi"
    write_avi(res.frames, res.width, res.height, out)
    probe = subprocess.run(["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0", "-show_entries",
                            "stream=codec_name,width,height,nb_read_frames,r_frame_rate", "-of", "csv=p=0", str(out)],
                           capture_output=True, text=True, check=True)
    assert probe.stdout.strip() == "mjpeg,320,240,20/1,8"
