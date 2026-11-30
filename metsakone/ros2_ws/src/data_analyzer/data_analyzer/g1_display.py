"""
Even Realities G1 HUD display (stand density + corridor distances).

Draws the HUD and pushes it to the glasses. Where the numbers come from is
the caller's business: g1_hud_node feeds it live corridor data from ROS 2,
and the command line below feeds it sample or simulated values.

How it works
  1. Ask the caller for the current values every POLL_SECONDS.
  2. Draw a 576x136 1-bit image with Pillow (arrows, distances, stand density).
  3. Push it to both arms over BLE using the G1 BMP protocol
     (0x15 data packets -> 0x20 end -> 0x16 CRC), as documented in
     Even Realities' official EvenDemoApp repo.

Requirements
  pip install bleak "pillow>=10.1"

Usage without ROS (e.g. on a Mac), from metsakone/ros2_ws/src/data_analyzer:
  python3 -m data_analyzer.g1_display --preview    # render one frame to preview.png, no glasses needed
  python3 -m data_analyzer.g1_display --simulate   # live view with changing fake values

Before running live: quit the Even Realities phone app (or turn off Bluetooth on
the phone) so the glasses are free to connect to this computer.
"""

import argparse
import asyncio
import io
import math
import re
import zlib

from bleak import BleakClient, BleakScanner
from PIL import Image, ImageDraw, ImageFont

# ---------------------------------------------------------------- settings
POLL_SECONDS = 3                          # how often to ask for new values; one image push takes a few s
REFRESH_SECONDS = 1                       # re-send the view this often even if nothing changed:
                                          # keeps the Bluetooth link alive (G1 drops idle links ~30 s)
INVERT = True                             # True: G1 lights the pixels that are 0 in the BMP (confirmed on device)
DEBUG = False                             # True: print what is sent to / received from the glasses
STRICT_REPLIES = False                    # True = stop with an error when the glasses don't reply
REPLY_FALLBACK_DELAY = 0.3                # seconds to wait instead of a reply that never comes
PACKET_GAP = 0.02                         # seconds between image packets (only without write-response)

# Values the display expects, e.g.:
#   {"stems_ha": 1120, "basal_area": 18.5, "left_m": 4.5, "right_m": 12}
#   stems_ha   : stand density, stems per hectare (runkoluku)
#   basal_area : basal area, m²/ha (pohjapinta-ala)
#   left_m     : distance in meters to the nearest driving corridor on the left
#   right_m    : distance in meters to the nearest driving corridor on the right
#   Use None for a value that isn't known -> shows "--" (and no arrow for a side).
# Optional: "left_dir" / "right_dir" in degrees clockwise from up, if you want
# the arrows to point at the real bearing instead of straight left/right.
KEY_STEMS, KEY_BASAL, KEY_LEFT, KEY_RIGHT = "stems_ha", "basal_area", "left_m", "right_m"

# ---------------------------------------------------------------- G1 protocol constants
UART_TX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # write (phone -> glasses)
UART_RX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # notify (glasses -> phone)
W, H = 576, 136                                   # BMP canvas size the G1 accepts
BMP_ADDR = bytes([0x00, 0x1C, 0x00, 0x00])        # storage address, first packet only
CHUNK = 194                                       # BMP bytes per packet

NAMED_DIRECTIONS = {"up": 0, "right": 90, "down": 180, "left": 270}


# ---------------------------------------------------------------- rendering
def load_font(size: int):
    for name in ("DejaVuSans-Bold.ttf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",  # Ubuntu / Jetson (fonts-dejavu-core)
                 "Arial Bold.ttf", "arialbd.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    try:
        return ImageFont.load_default(size=size)  # Pillow >= 10.1
    except TypeError:
        # Older Pillow (Ubuntu 22.04 ships 9.0) has no sized default font.
        # Tiny, but better than not starting: install fonts-dejavu-core.
        return ImageFont.load_default()


FONT_BIG = load_font(64)
FONT_MID = load_font(40)
FONT_SMALL = load_font(22)

# Column boundaries (x): left | middle | right
COL_L = (0, 170)
COL_M = (170, 406)
COL_R = (406, 576)


def arrow_points(angle_deg: float, cx: float, cy: float, s: float):
    """Block arrow pointing up, rotated clockwise by angle_deg around (cx, cy)."""
    base = [(0, -1), (0.8, -0.05), (0.32, -0.05), (0.32, 1),
            (-0.32, 1), (-0.32, -0.05), (-0.8, -0.05)]
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)
    return [(cx + s * (x * ca - y * sa), cy + s * (x * sa + y * ca)) for x, y in base]


def fmt_distance(v) -> str:
    if v is None:
        return "--"
    v = float(v)
    return f"{v:.1f} m" if v < 10 else f"{round(v)} m"


def to_angle(v, default: float) -> float:
    if v is None:
        return default
    if isinstance(v, str):
        return float(NAMED_DIRECTIONS.get(v.lower(), default))
    return float(v)


def centered_text(d, col, y, text, font):
    w = d.textlength(text, font=font)
    d.text(((col[0] + col[1] - w) / 2, y), text, font=font, fill=1)


def corridor_column(d, col, distance, angle):
    """Arrow on top, distance under it, centred in the column."""
    cx = (col[0] + col[1]) / 2
    if distance is not None:
        d.polygon(arrow_points(angle, cx, 42, 34), fill=1)
    centered_text(d, col, 86, fmt_distance(distance), FONT_MID)


def fmt_stems(v) -> str:
    return "--" if v is None else f"{round(float(v))}"


def fmt_basal(v) -> str:
    # Decimal comma, as in Finnish and in the RViz plot text
    return "--" if v is None else f"{float(v):.1f}".replace(".", ",")


def value_line(d, col, baseline, value, unit):
    """A number with its unit after it in smaller type, on one baseline, centred in the column."""
    gap = 6
    w_value = d.textlength(value, font=FONT_MID)
    w_unit = d.textlength(unit, font=FONT_SMALL)
    x = (col[0] + col[1] - (w_value + gap + w_unit)) / 2
    d.text((x, baseline), value, font=FONT_MID, fill=1, anchor="ls")
    d.text((x + w_value + gap, baseline), unit, font=FONT_SMALL, fill=1, anchor="ls")


def density_column(d, col, stems_ha, basal_area):
    """Stems per hectare above basal area; the lower line shares the corridor distances' baseline."""
    value_line(d, col, 70, fmt_stems(stems_ha), "kpl/ha")
    value_line(d, col, 120, fmt_basal(basal_area), "m²/ha")


def render(data: dict) -> bytes:
    """Return a 1-bit 576x136 BMP file as bytes."""
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)

    # Left: corridor to the left
    corridor_column(d, COL_L, data.get(KEY_LEFT),
                    to_angle(data.get("left_dir"), 270))

    # Middle: stand density (stems/ha) and basal area (m²/ha)
    density_column(d, COL_M, data.get(KEY_STEMS), data.get(KEY_BASAL))

    # Right: corridor to the right
    corridor_column(d, COL_R, data.get(KEY_RIGHT),
                    to_angle(data.get("right_dir"), 90))

    # Thin dividers between columns
    for x in (COL_M[0], COL_R[0]):
        d.line([(x, 20), (x, H - 20)], fill=1, width=1)

    if INVERT:
        img = img.point(lambda p: 1 - p)

    buf = io.BytesIO()
    img.save(buf, format="BMP")   # mode "1" -> 1-bit BMP
    return buf.getvalue()


# ---------------------------------------------------------------- BLE
class Arm:
    """One BLE connection (the G1 has one per arm)."""

    def __init__(self, device):
        self.client = BleakClient(device)
        self.name = device.name
        self.inbox: asyncio.Queue[bytes] = asyncio.Queue()
        self.with_response = False
        self.replies_ok = True   # set False if this arm's replies never arrive

    def _on_notify(self, _, data):
        data = bytes(data)
        if DEBUG:
            print(f"    <- {self.name}: {data[:16].hex(' ')}")
        self.inbox.put_nowait(data)

    async def _acquire_mtu_on_bluez(self):
        # BlueZ (Linux) doesn't report the negotiated MTU until it is acquired
        # and bleak assumes 23 bytes until then, too small for 200-byte image
        # packets. This is the workaround from bleak's own mtu_size example;
        # macOS and Windows report the MTU by themselves.
        backend = getattr(self.client, "_backend", None)
        if type(backend).__name__ != "BleakClientBlueZDBus":
            return
        try:
            await backend._acquire_mtu()
        except Exception as e:
            print(f"  note: {self.name} could not acquire MTU on BlueZ: {e}")

    async def connect(self):
        await self.client.connect()
        await self._acquire_mtu_on_bluez()
        await self.client.start_notify(UART_RX, self._on_notify)
        char = self.client.services.get_characteristic(UART_TX)
        props = char.properties if char else []
        # Write-with-response lets the glasses pace us: slower, but no lost packets
        self.with_response = "write" in props
        max_len = char.max_write_without_response_size if char else "?"
        print(f"connected {self.name}  (mtu={self.client.mtu_size}, "
              f"max packet={max_len}, write-with-response={self.with_response})")
        if isinstance(max_len, int) and max_len < CHUNK + 6:
            print(f"  WARNING: link allows only {max_len}-byte packets, "
                  f"image packets are {CHUNK + 6} bytes")

    async def send(self, data: bytes, expect: int | None = None, timeout=2.0):
        if expect is not None:
            while not self.inbox.empty():
                self.inbox.get_nowait()
        if DEBUG and expect is not None:
            print(f"    -> {self.name}: {data[:16].hex(' ')}")
        await self.client.write_gatt_char(UART_TX, data, response=self.with_response)
        if expect is None:
            return None
        if not self.replies_ok:
            # This arm's replies don't reach us: just give the glasses a moment
            await asyncio.sleep(REPLY_FALLBACK_DELAY)
            return None
        try:
            while True:
                reply = await asyncio.wait_for(self.inbox.get(), timeout)
                if reply and reply[0] == expect:
                    return reply
        # Both names: on Python 3.10 (ROS 2 Humble) asyncio.TimeoutError is not
        # yet the built-in TimeoutError, so catching only one would miss it.
        except (TimeoutError, asyncio.TimeoutError):
            if STRICT_REPLIES:
                raise TimeoutError(
                    f"{self.name}: no 0x{expect:02x} reply from the glasses within {timeout} s"
                ) from None
            print(f"  note: {self.name} sent no reply - continuing without waiting for replies")
            self.replies_ok = False
            return None

    async def send_bmp(self, bmp: bytes):
        n = 0
        for i in range(0, len(bmp), CHUNK):
            idx = i // CHUNK
            header = bytes([0x15, idx & 0xFF]) + (BMP_ADDR if idx == 0 else b"")
            await self.send(header + bmp[i:i + CHUNK])
            if not self.with_response:
                await asyncio.sleep(PACKET_GAP)  # give the glasses time to keep up
            n += 1
        if DEBUG:
            print(f"    {self.name}: sent {n} image packets")
        await self.send(bytes([0x20, 0x0D, 0x0E]), expect=0x20)
        crc = zlib.crc32(BMP_ADDR + bmp) & 0xFFFFFFFF   # CRC-32/XZ, big endian
        await self.send(bytes([0x16]) + crc.to_bytes(4, "big"), expect=0x16)


async def find_glasses(timeout=15):
    print(f"scanning for G1 ({timeout} s)...")
    found = await BleakScanner.discover(timeout=timeout, return_adv=True)
    pairs: dict[str, dict] = {}
    named = []
    for dev, adv in found.values():
        name = adv.local_name or dev.name or ""
        if not name:
            continue
        named.append(name)
        # Matches "G1_45_L_92333" and also prefixed names like "Even G1_45_L_92333"
        m = re.search(r"G1_(\d+)_([LR])_", name)
        if m:
            print(f"  found {name}")
            pairs.setdefault(m.group(1), {})[m.group(2)] = dev
    for channel, sides in pairs.items():
        if "L" in sides and "R" in sides:
            return Arm(sides["L"]), Arm(sides["R"])

    print("No complete G1 pair found. Bluetooth devices seen in this scan:")
    for n in sorted(set(named)):
        print("  ", n)
    raise RuntimeError(
        "Glasses not advertising. Make sure the Even app is closed and the "
        "glasses are not paired/connected in this computer's Bluetooth "
        "settings, then try again."
    )


# ---------------------------------------------------------------- main loop
def simulated_values():
    """Fake data that changes every call - for testing updates without ROS."""
    import itertools
    import random
    for i in itertools.count():
        yield {
            "stems_ha": None if i % 9 == 8 else 600 + (i * 70) % 1100,
            "basal_area": None if i % 9 == 8 else round(random.uniform(8, 28), 1),
            "left_m": None if i % 7 == 6 else round(random.uniform(2, 30), 1),
            "right_m": round(random.uniform(2, 30), 1),
        }


async def connect_glasses():
    while True:
        try:
            left, right = await find_glasses()
            await left.connect()
            await right.connect()
            return left, right
        except Exception as e:
            print("could not connect:", e)
            print("retrying in 5 s...")
            await asyncio.sleep(5)


async def disconnect(*arms):
    for arm in arms:
        try:
            await arm.client.disconnect()
        except Exception:
            pass


async def run(get_data):
    """
    Show get_data() on the glasses until cancelled.

    get_data is called every POLL_SECONDS and must return the values dict
    described at the top of this file, quickly and without raising. The
    image is pushed when it changes, and re-sent every REFRESH_SECONDS as a
    keep-alive. Lost connections are re-established automatically.
    """
    loop = asyncio.get_running_loop()
    left, right = await connect_glasses()

    shown = None          # last image pushed to the glasses
    last_push = 0.0

    while True:
        data = get_data()
        bmp = render(data)
        changed = bmp != shown
        due = loop.time() - last_push >= REFRESH_SECONDS
        if changed or due:
            try:
                if not (left.client.is_connected and right.client.is_connected):
                    raise ConnectionError("glasses disconnected")
                # One arm at a time: more reliable on some Bluetooth adapters
                await left.send_bmp(bmp)
                await right.send_bmp(bmp)
                shown, last_push = bmp, loop.time()
                print("updated:" if changed else "refreshed:", data)
            except Exception as e:
                print("Bluetooth error:", e, "- reconnecting...")
                await disconnect(left, right)
                left, right = await connect_glasses()
                shown = None   # force a full re-send after reconnecting
                continue

        await asyncio.sleep(POLL_SECONDS)


def main():
    p = argparse.ArgumentParser(
        description="G1 HUD without ROS. For live corridor data run: ros2 run data_analyzer g1_hud_node")
    p.add_argument("--preview", action="store_true", help="render a sample frame to preview.png")
    p.add_argument("--simulate", action="store_true", help="show changing fake values on the glasses")
    args = p.parse_args()
    if args.preview:
        sample = {"stems_ha": 1120, "basal_area": 18.5, "left_m": 4.5, "right_m": 12}
        Image.open(io.BytesIO(render(sample))).save("preview.png")
        print("wrote preview.png")
    elif args.simulate:
        sim = simulated_values()
        try:
            asyncio.run(run(lambda: next(sim)))
        except KeyboardInterrupt:
            print("stopped")
    else:
        p.print_help()


if __name__ == "__main__":
    main()
