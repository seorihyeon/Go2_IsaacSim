"""Render two recorded 10 cm step approaches at the same elapsed time."""

from pathlib import Path
import base64, struct, sys
from playwright.sync_api import sync_playwright

root = Path(__file__).resolve().parent


def chunk(name, data):
    return name + struct.pack("<I", len(data)) + data + b"\0" * (len(data) % 2)


def u24(x):
    return x.to_bytes(3, "little")


with sync_playwright() as pw:
    b = pw.chromium.launch(
        channel="msedge", headless=True, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
    )
    page = b.new_page(viewport={"width": 1190, "height": 950})
    page.goto((root / ("preview.html" if "--partial" in sys.argv else "report.html")).as_uri())
    page.wait_for_function("document.body.dataset.case")
    page.evaluate("""async ()=>{
        window.clips=[];az=-.16;el=.19;h=10;distance=100;
        for(let variant of ["box40","sine"]){
            model=variant;await select();
            window.clips.push(positions)
        }
    }""")
    w, h = 1000, 326
    payload = chunk(b"VP8X", bytes([2, 0, 0, 0]) + u24(w - 1) + u24(h - 1)) + chunk(b"ANIM", bytes(6))
    for j in range(40, 141):
        encoded = page.evaluate(
            """j=>{
            const c=document.createElement('canvas');c.width=1000;c.height=326;const g=c.getContext('2d');
            g.fillStyle='#132632';g.fillRect(0,0,1000,326);
            for(let i=0;i<2;i++){
                const x=i*500;
                const p=window.clips[i].subarray(133*j,133*(j+1));drawBody(p,[]);
                g.drawImage($('floor'),72,0,655,358,x+1,44,498,271);
                g.drawImage($('robot'),72,0,655,358,x+1,44,498,271);
                g.fillStyle=i?'#ffb978':'#6ee6cf';g.font='bold 16px Malgun Gothic';
                g.fillText(i?'기존 곡선  ·  미통과':'40% 유지 + 전진 집중  ·  통과',x+17,29);
                g.fillStyle='#d6e7ef';g.font='14px Malgun Gothic';g.fillText('턱 10 cm    '+(j*.04).toFixed(2)+' s',x+360,29)
            }
            return c.toDataURL('image/webp',.88).split(',')[1]
        }""",
            j,
        )
        data = base64.b64decode(encoded)
        assert data[8:12] == b"WEBP"
        offset = 12
        while data[offset : offset + 4] not in (b"VP8 ", b"VP8L"):
            length = struct.unpack_from("<I", data, offset + 4)[0]
            offset += 8 + length + length % 2
        size = struct.unpack_from("<I", data, offset + 4)[0]
        payload += chunk(
            b"ANMF",
            bytes(6)
            + u24(w - 1)
            + u24(h - 1)
            + u24(75 if j < 140 else 1200)
            + bytes([2])
            + data[offset : offset + 8 + size + size % 2],
        )
    b.close()
    (root / "compare.webp").write_bytes(chunk(b"RIFF", b"WEBP" + payload))
    print("RENDER OK")
