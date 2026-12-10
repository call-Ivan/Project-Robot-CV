#!/usr/bin/env python3

import argparse
import http.client
import socket
import sys
import threading
import time
from urllib.parse import urlparse

LOCAL_PORT = 4210
ROBOT_PORT = 4211
STABLE_FRAMES = 3
MARKER_GAP_S = 1.0
RESEND_S = 0.3
HB_STALE_S = 3.0
PING_S = 2.0
KNOWN_DICTS = ("4X4_50", "4X4_100", "5X5_100", "6X6_250")
MAX_JPEG_BYTES = 800000

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
running = True
lock = threading.Lock()
print_lock = threading.Lock()
log_file = None

robot_addr = None
last_hb = None
hb_warned = False
replies = {}

args = None
cv2_module = None
numpy_module = None
cv2_unavailable = False

stream_lock = threading.Lock()
stream_token = 0
stream_url = None
stream_stop = None


def out(text):
    stamp = time.strftime("%H:%M:%S")
    line = "%s %s" % (stamp, text)
    with print_lock:
        print(line, flush=True)
        if log_file is not None:
            log_file.write(line + "\n")
            log_file.flush()


def send_line(text):
    with lock:
        addr = robot_addr
    if addr is None:
        out("robot not seen yet")
        return False
    try:
        sock.sendto(text.encode("utf-8"), addr)
    except OSError as exc:
        out("send failed: %s" % exc)
        return False
    return True


def set_robot(ip):
    global robot_addr
    dest = (ip, ROBOT_PORT)
    with lock:
        changed = robot_addr != dest
        robot_addr = dest
    if changed:
        out("robot at %s" % ip)


def note_reply(marker_id):
    with lock:
        replies[marker_id] = time.monotonic()


def replied_since(marker_id, since):
    with lock:
        t = replies.get(marker_id)
    return t is not None and t >= since


def parse_marker_reply(line):
    parts = line.split(":")
    if parts[0] not in ("ACK", "SKIP") or len(parts) < 2:
        return None
    try:
        return int(parts[1], 10)
    except ValueError:
        return None


def handle_heartbeat(line):
    global last_hb, hb_warned
    fields = line.split(":")[1:]
    with lock:
        previous = last_hb[1] if last_hb else None
        last_hb = (time.monotonic(), fields)
        warned = hb_warned
        hb_warned = False
    if warned:
        out("heartbeat back")
    if previous != fields:
        out("robot %s" % describe_hb(fields))


def describe_hb(fields):
    if len(fields) < 5:
        return ":".join(fields)
    state, markers, last, flash, detail = fields[:5]
    text = "%s markers=%s last=%s flash=%s" % (state, markers, last, "on" if flash == "1" else "off")
    if detail != "-":
        text += " (%s)" % detail
    return text


def handle_packet_line(line, addr):
    if line.startswith("STREAM:"):
        try:
            start_marker_stream(line[len("STREAM:"):].strip())
        except Exception as exc:
            out("marker stream error: %s" % exc)
        return
    set_robot(addr[0])
    if line == "HELLO":
        out(line)
        try:
            sock.sendto(b"HELLO_ACK\n", (addr[0], ROBOT_PORT))
        except OSError as exc:
            out("ack failed: %s" % exc)
        return
    if line.startswith("HB:"):
        handle_heartbeat(line)
        return
    marker_id = parse_marker_reply(line)
    if marker_id is not None:
        note_reply(marker_id)
    out(line)


def check_heartbeat():
    global hb_warned
    with lock:
        stale = last_hb is not None and not hb_warned and \
            (time.monotonic() - last_hb[0]) > HB_STALE_S
        if stale:
            hb_warned = True
    if stale:
        out("no heartbeat from the robot for %.0f s" % HB_STALE_S)


def maybe_ping(state):
    now = time.monotonic()
    if now - state.get("last", 0.0) < PING_S:
        return
    with lock:
        addr = robot_addr
    if addr is None:
        return
    state["last"] = now
    try:
        sock.sendto(b"PING\n", addr)
    except OSError:
        pass


def recv_loop():
    ping_state = {}
    while True:
        maybe_ping(ping_state)
        with lock:
            if not running:
                break
        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            check_heartbeat()
            continue
        except OSError:
            break
        text = data.decode("utf-8", errors="replace")
        for line in text.splitlines():
            if line:
                handle_packet_line(line, addr)
        check_heartbeat()


HELP = ("continue (c) | stop (s) | poweroff | reboot | marker <id> | "
        "flash on|off|toggle | testdrive <ms> | testturn <ms> | status | quit")


def print_status():
    with lock:
        addr = robot_addr
        hb = last_hb
    out("robot: %s" % (addr[0] if addr else "not seen"))
    if hb is None:
        out("heartbeat: none yet")
    else:
        out("heartbeat: %s, %.1f s ago" % (describe_hb(hb[1]), time.monotonic() - hb[0]))
    with stream_lock:
        url = stream_url
    out("marker stream: %s" % (url or "none"))


def parse_ints(parts, count_min, count_max):
    if not (count_min <= len(parts) <= count_max):
        return None
    try:
        return [int(p, 10) for p in parts]
    except ValueError:
        return None


def handle_stdin(line):
    parts = line.strip().split()
    if not parts:
        return True
    cmd = parts[0].lower()
    rest = parts[1:]
    if cmd == "quit":
        return False
    if cmd in ("continue", "c") and not rest:
        send_line("CONTINUE\n")
    elif cmd in ("stop", "s") and not rest:
        send_line("STOP\n")
    elif cmd == "poweroff" and not rest:
        send_line("POWEROFF\n")
    elif cmd == "reboot" and not rest:
        send_line("REBOOT\n")
    elif cmd == "marker":
        nums = parse_ints(rest, 1, 1)
        if nums is None or nums[0] < 0:
            out("usage: marker <id>")
        else:
            send_line("MARKER:%d\n" % nums[0])
    elif cmd == "flash":
        if len(rest) != 1 or rest[0].lower() not in ("on", "off", "toggle"):
            out("usage: flash on|off|toggle")
        else:
            send_line("FLASH:%s\n" % rest[0].upper())
    elif cmd in ("testdrive", "testturn"):
        nums = parse_ints(rest, 1, 1)
        if nums is None or not 100 <= nums[0] <= 5000:
            out("usage: %s <ms 100..5000>  (manual, remote on)" % cmd)
        else:
            send_line("TEST:%s:%d\n" % ("TURN" if cmd == "testturn" else "DRIVE", nums[0]))
    elif cmd == "status":
        print_status()
    elif cmd == "help":
        out(HELP)
    else:
        out("unknown command. " + HELP)
    return True


def load_cv2():
    global cv2_module, numpy_module, cv2_unavailable
    if cv2_unavailable:
        return None
    if cv2_module is not None:
        return cv2_module
    try:
        import cv2
        import numpy
    except ImportError:
        cv2_unavailable = True
        out('pip install -r tools/requirements.txt')
        return None
    if not hasattr(cv2, "aruco"):
        cv2_unavailable = True
        out('this OpenCV has no aruco module: pip install -r tools/requirements.txt')
        return None
    cv2_module = cv2
    numpy_module = numpy
    return cv2


def open_detector(cv2, name):
    dictionary_id = getattr(cv2.aruco, "DICT_" + name)
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
    else:
        dictionary = cv2.aruco.Dictionary_get(dictionary_id)
    if hasattr(cv2.aruco, "DetectorParameters"):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, params)
    return (dictionary, params)


def detect_markers(cv2, detector, image):
    if isinstance(detector, tuple):
        corners, ids, _rejected = cv2.aruco.detectMarkers(
            image, detector[0], parameters=detector[1])
    else:
        corners, ids, _rejected = detector.detectMarkers(image)
    return corners, ids


def mean_side(corner):
    pts = corner.reshape(-1, 2) if hasattr(corner, "reshape") else corner
    count = len(pts)
    if count == 0:
        return 0.0
    total = 0.0
    for index in range(count):
        x1, y1 = float(pts[index][0]), float(pts[index][1])
        x2, y2 = float(pts[(index + 1) % count][0]), float(pts[(index + 1) % count][1])
        total += ((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5
    return total / count


def closest_marker(corners, ids):
    if ids is None or corners is None or len(ids) == 0:
        return None, 0.0
    best_id, best_side = None, -1.0
    for index in range(len(ids)):
        raw = ids[index]
        marker_id = int(raw.ravel()[0]) if hasattr(raw, "ravel") else int(raw)
        side = mean_side(corners[index])
        if side > best_side:
            best_side, best_id = side, marker_id
    return best_id, best_side


class MarkerTrack:
    def __init__(self, stable_frames=STABLE_FRAMES, gap_s=MARKER_GAP_S, resend_s=RESEND_S):
        self.stable_frames = stable_frames
        self.gap_s = gap_s
        self.resend_s = resend_s
        self.streak_id = None
        self.streak = 0
        self.active_id = None
        self.active_since = 0.0
        self.last_seen = 0.0
        self.last_sent = None
        self.sends = 0
        self.done = False

    def consider(self, marker_id, now, replied):
        if marker_id is None:
            self.streak_id = None
            self.streak = 0
            if self.active_id is not None and (now - self.last_seen) > self.gap_s:
                self.active_id = None
            return None
        if marker_id == self.streak_id:
            self.streak += 1
        else:
            self.streak_id = marker_id
            self.streak = 1
        if self.streak < self.stable_frames:
            return None
        self.last_seen = now
        if marker_id != self.active_id:
            self.active_id = marker_id
            self.active_since = now
            self.last_sent = None
            self.sends = 0
            self.done = False
        if self.done:
            return None
        if replied(marker_id, self.active_since):
            self.done = True
            return None
        if self.last_sent is None or (now - self.last_sent) >= self.resend_s:
            self.last_sent = now
            self.sends += 1
            return "send"
        return None


def note_frame(detector, track, jpeg, token, state):
    cv2, numpy = cv2_module, numpy_module
    image = cv2.imdecode(numpy.frombuffer(jpeg, dtype=numpy.uint8), cv2.IMREAD_GRAYSCALE)
    if image is None:
        return
    corners, ids = detect_markers(cv2, detector, image)
    marker_id, side = closest_marker(corners, ids)
    min_side = args.min_side * image.shape[1]
    if marker_id is not None and side < min_side:
        if state.get("far_id") != marker_id:
            state["far_id"] = marker_id
            out("aruco id=%d too far (side %.0f px < %.0f)" % (marker_id, side, min_side))
        marker_id = None
    elif marker_id is not None:
        state["far_id"] = None

    action = track.consider(marker_id, time.monotonic(), replied_since)
    if action != "send" or not token_is_current(token):
        return
    sighting = (marker_id, track.active_since)
    with lock:
        known = robot_addr is not None
    if not known:
        if state.get("warned") != sighting:
            state["warned"] = sighting
            out("aruco id=%d, robot not seen yet" % marker_id)
        return
    if send_line("MARKER:%d\n" % marker_id) and state.get("announced") != sighting:
        state["announced"] = sighting
        out("aruco id=%d side=%.0f px -> MARKER (repeats until ACK/SKIP)" % (marker_id, side))


def content_length_of(header):
    for line in header.split(b"\r\n"):
        if not line.lower().startswith(b"content-length:"):
            continue
        raw = line.split(b":", 1)[1].strip()
        try:
            length = int(raw)
        except ValueError:
            return None
        if length < 0 or length > MAX_JPEG_BYTES:
            return None
        return length
    return None


def pop_mjpeg_frames(buf):
    frames = []
    while True:
        start = buf.find(b"--frame")
        if start < 0:
            if len(buf) > 80:
                buf = buf[-80:]
            break
        if start > 0:
            buf = buf[start:]
            continue
        header_end = buf.find(b"\r\n\r\n")
        if header_end < 0:
            break
        body_at = header_end + 4
        length = content_length_of(buf[:header_end])
        if length is not None:
            if len(buf) < body_at + length:
                break
            frames.append(buf[body_at:body_at + length])
            buf = buf[body_at + length:]
            continue
        next_at = buf.find(b"--frame", body_at)
        if next_at < 0:
            break
        jpeg = buf[body_at:next_at]
        if jpeg.endswith(b"\r\n"):
            jpeg = jpeg[:-2]
        frames.append(jpeg)
        buf = buf[next_at:]
    return frames, buf


def token_is_current(token):
    with stream_lock:
        return token == stream_token


class LatestFrame:
    def __init__(self):
        self.cond = threading.Condition()
        self.frame = None

    def put(self, frame):
        with self.cond:
            self.frame = frame
            self.cond.notify()

    def take(self, timeout):
        with self.cond:
            if self.frame is None:
                self.cond.wait(timeout)
            frame, self.frame = self.frame, None
            return frame


def read_stream(parsed, stop_event, token, slot):
    port = parsed.port or 80
    path = parsed.path or "/"
    if parsed.query:
        path = "%s?%s" % (path, parsed.query)
    conn = http.client.HTTPConnection(parsed.hostname, port, timeout=3)
    try:
        conn.request("GET", path)
        resp = conn.getresponse()
        if resp.status != 200:
            out("stream http %d" % resp.status)
            return
        buf = b""
        while not stop_event.is_set() and token_is_current(token):
            chunk = resp.read1(16384) if hasattr(resp, "read1") else resp.read(4096)
            if not chunk:
                break
            buf += chunk
            frames, buf = pop_mjpeg_frames(buf)
            if frames:
                slot.put(frames[-1])
            if len(buf) > 2 * MAX_JPEG_BYTES:
                buf = buf[-80:]
    finally:
        conn.close()


def reader_loop(url, stop_event, token, slot):
    parsed = urlparse(url)
    while not stop_event.is_set() and token_is_current(token):
        try:
            read_stream(parsed, stop_event, token, slot)
        except Exception as exc:
            if stop_event.is_set() or not token_is_current(token):
                return
            out("marker stream error: %s" % exc)
        if stop_event.wait(1.0):
            return


def detector_loop(url, stop_event, token):
    parsed = urlparse(url)
    if parsed.scheme != "http" or parsed.hostname is None:
        out("bad stream url: %s" % url)
        return
    try:
        detector = open_detector(cv2_module, args.dict)
    except Exception as exc:
        out("aruco detector failed: %s" % exc)
        return
    slot = LatestFrame()
    reader = threading.Thread(target=reader_loop, args=(url, stop_event, token, slot), daemon=True)
    reader.start()
    track = MarkerTrack()
    state = {}
    while not stop_event.is_set() and token_is_current(token):
        jpeg = slot.take(0.5)
        if jpeg is None:
            track.consider(None, time.monotonic(), replied_since)
            continue
        try:
            note_frame(detector, track, jpeg, token, state)
        except Exception as exc:
            out("marker frame error: %s" % exc)


def start_marker_stream(url):
    global stream_token, stream_url, stream_stop
    if not url:
        return
    with stream_lock:
        if url == stream_url:
            return
        stream_url = url
    out("marker stream %s" % url)
    if args.no_aruco or load_cv2() is None:
        return
    with stream_lock:
        stream_token += 1
        token = stream_token
        if stream_stop is not None:
            stream_stop.set()
        stop = threading.Event()
        stream_stop = stop
    threading.Thread(target=detector_loop, args=(url, stop, token), daemon=True).start()


def stop_marker_stream():
    with stream_lock:
        if stream_stop is not None:
            stream_stop.set()


def parse_args(argv):
    p = argparse.ArgumentParser(description="SLEDynamics laptop console")
    p.add_argument("--dict", default="4X4_50", choices=KNOWN_DICTS, help="ArUco dictionary")
    p.add_argument("--no-aruco", action="store_true", help="no marker detection, manual 'marker <id>' only")
    p.add_argument("--min-side", type=float, default=0.08,
                   help="min marker side as a fraction of the frame width (stop distance), default 0.08")
    p.add_argument("--robot", metavar="IP", help="robot IP, if it is known before its first packet")
    p.add_argument("--log", metavar="FILE", help="also append every line to FILE")
    return p.parse_args(argv)


def main():
    global running, args, log_file
    args = parse_args(sys.argv[1:])
    if args.log:
        log_file = open(args.log, "a", encoding="utf-8")
    if args.robot:
        set_robot(args.robot)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", LOCAL_PORT))
    sock.settimeout(0.5)
    threading.Thread(target=recv_loop, daemon=True).start()
    out("listening on 0.0.0.0:%d" % LOCAL_PORT)
    out("aruco off" if args.no_aruco else "aruco dict %s, min side %.2f of frame width"
        % (args.dict, args.min_side))
    out(HELP)
    try:
        for line in sys.stdin:
            if not handle_stdin(line):
                break
    except KeyboardInterrupt:
        pass
    finally:
        with lock:
            running = False
        stop_marker_stream()
        sock.close()
        if log_file is not None:
            log_file.close()


if __name__ == "__main__":
    main()
