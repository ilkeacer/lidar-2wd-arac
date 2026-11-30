#!/usr/bin/env python3
"""LDS08RR taramalarindan konum tahminiyle canli 2B harita olustur."""

import argparse
import math
import socket
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch


class DeltaParser:
    def __init__(self):
        self.buffer = bytearray()
        self.valid_packets = 0
        self.bad_checksums = 0

    def feed(self, incoming):
        self.buffer.extend(incoming)
        packets = []

        while True:
            start = self.buffer.find(b"\xaa")
            if start < 0:
                self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 8:
                break

            length = int.from_bytes(self.buffer[1:3], "big")
            if (length < 10 or length > 128 or self.buffer[3] != 1
                    or self.buffer[4] != 0x61 or self.buffer[5] not in (0xAD, 0xAE)):
                del self.buffer[0]
                continue

            total = length + 2
            if len(self.buffer) < total:
                break
            packet = bytes(self.buffer[:total])
            expected = int.from_bytes(packet[-2:], "big")
            if sum(packet[:-2]) & 0xFFFF != expected:
                self.bad_checksums += 1
                del self.buffer[0]
                continue

            del self.buffer[:total]
            self.valid_packets += 1
            packets.append(packet)

        return packets


def decode(packet):
    frequency_hz = packet[8] / 20.0
    if packet[5] != 0xAD:
        return frequency_hz, None, []

    data_length = int.from_bytes(packet[6:8], "big")
    if data_length < 8 or (data_length - 5) % 3:
        return frequency_hz, None, []
    sample_count = (data_length - 5) // 3
    if not sample_count or 13 + sample_count * 3 + 2 != len(packet):
        return frequency_hz, None, []

    start_angle = int.from_bytes(packet[11:13], "big") / 100.0
    step = 360.0 / (16 * sample_count)
    points = []
    for i in range(sample_count):
        offset = 13 + 3 * i
        quality = packet[offset]
        distance_mm = int.from_bytes(packet[offset + 1:offset + 3], "big") / 4.0
        if quality and distance_mm > 0:
            points.append((math.radians((start_angle + i * step) % 360), distance_mm))
    return frequency_hz, start_angle, points


class OccupancyGrid:
    """Dunya koordinatlarinda bos ve kalici engel hucrelerini biriktir."""

    def __init__(self, size_m=12.0, resolution_m=0.05):
        self.resolution_m = resolution_m
        self.cell_count = round(size_m / resolution_m)
        self.half_size_m = self.cell_count * resolution_m / 2
        self.center = self.cell_count // 2
        self.log_odds = np.zeros((self.cell_count, self.cell_count), dtype=np.float32)
        self.hit_support = np.zeros((self.cell_count, self.cell_count), dtype=np.uint8)

    def clear(self):
        self.log_odds.fill(0)
        self.hit_support.fill(0)

    def _cell(self, x_m, y_m):
        return (math.floor(x_m / self.resolution_m) + self.center,
                math.floor(y_m / self.resolution_m) + self.center)

    @staticmethod
    def _line(x0, y0, x1, y1):
        """Baslangic ve bitis dahil, Bresenham cizgisindeki hucreleri uret."""
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        error = dx - dy
        while True:
            yield x0, y0
            if x0 == x1 and y0 == y1:
                return
            twice_error = 2 * error
            if twice_error > -dy:
                error -= dy
                x0 += sx
            if twice_error < dx:
                error += dx
                y0 += sy

    def add_scan(self, points, pose=(0.0, 0.0, 0.0), hit_threshold=8):
        free = set()
        occupied = set()
        visible_hits = []
        margin = self.half_size_m - self.resolution_m
        sensor_x, sensor_y = self._cell(pose[0], pose[1])
        if not (0 <= sensor_x < self.cell_count and 0 <= sensor_y < self.cell_count):
            return visible_hits

        for angle, distance_mm in points:
            direction = angle + pose[2]
            ray_x = distance_mm * 0.001 * math.cos(direction)
            ray_y = distance_mm * 0.001 * math.sin(direction)
            if not math.isfinite(ray_x) or not math.isfinite(ray_y):
                continue

            # Tasinan sensorun isinini dunya haritasinin kenarinda kes.
            fraction = 1.0
            for origin, ray in ((pose[0], ray_x), (pose[1], ray_y)):
                if ray > 0:
                    fraction = min(fraction, (margin - origin) / ray)
                elif ray < 0:
                    fraction = min(fraction, (-margin - origin) / ray)
            if fraction <= 0:
                continue
            hit_inside = fraction >= 1.0
            x_m = pose[0] + ray_x * min(1.0, fraction)
            y_m = pose[1] + ray_y * min(1.0, fraction)
            end_x, end_y = self._cell(x_m, y_m)
            if not (0 <= end_x < self.cell_count and 0 <= end_y < self.cell_count):
                continue

            cells = list(self._line(sensor_x, sensor_y, end_x, end_y))
            free.update(cells[:-1] if hit_inside else cells)
            if hit_inside:
                occupied.add(cells[-1])
                visible_hits.append((x_m, y_m))

        # Kisa sureli insan/nesne donusleri once aday olarak tutulur.
        support_cells = set()
        for x, y in occupied:
            for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.cell_count and 0 <= ny < self.cell_count:
                    support_cells.add((nx, ny))
        free.difference_update(occupied)
        for x, y in free:
            self.log_odds[y, x] = max(-4.0, self.log_odds[y, x] - 0.35)
            if (x, y) not in support_cells:
                self.hit_support[y, x] = max(0, int(self.hit_support[y, x]) - 2)
        for x, y in support_cells:
            self.hit_support[y, x] = min(15, int(self.hit_support[y, x]) + 1)
        for x, y in occupied:
            if self.hit_support[y, x] >= hit_threshold:
                self.log_odds[y, x] = min(4.0, self.log_odds[y, x] + 0.8)
        return visible_hits

    def classes(self):
        result = np.ones(self.log_odds.shape, dtype=np.uint8)
        result[self.log_odds <= -0.7] = 0
        result[self.log_odds >= 1.0] = 2
        return result

    def stable_obstacles(self):
        return self.log_odds >= 1.5

    def match_field(self):
        """Engellerin 10 cm yakinindaki eslesmelere azalan puan ver."""
        mask = self.stable_obstacles()
        pad = np.pad(mask, 2, mode="constant")
        field = np.zeros(mask.shape, dtype=np.float32)
        n = self.cell_count
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                distance = max(abs(dx), abs(dy))
                weight = (1.0, 0.7, 0.35)[distance]
                shifted = pad[2 + dy:2 + dy + n, 2 + dx:2 + dx + n]
                np.maximum(field, shifted * weight, out=field)
        return field


class SlamMapper:
    """Yakin taramalari kalici haritaya eslestirerek 2B pozu takip et."""

    def __init__(self, grid=None):
        self.grid = grid if grid is not None else OccupancyGrid()
        self.pose = np.zeros(3, dtype=np.float64)  # x, y (m), yon (radyan)
        self.path = [(0.0, 0.0)]
        self.pending_pose = None
        self.bootstrap_scans = 0
        self.ready = False
        self.status = "Ilk harita olusuyor"

    def clear(self):
        self.grid.clear()
        self.pose[:] = 0
        self.path = [(0.0, 0.0)]
        self.pending_pose = None
        self.bootstrap_scans = 0
        self.ready = False
        self.status = "Ilk harita olusuyor"

    @staticmethod
    def _sample_points(points):
        # Her 5 dereceden en fazla bir nokta: yakin insan cok sayida
        # donus uretse bile eslestirme puanini tek basina belirleyemez.
        angular_bins = {}
        for angle, distance_mm in points:
            if 150 <= distance_mm <= 6000:
                key = int((angle % (2 * math.pi)) / math.radians(5))
                angular_bins.setdefault(key, (angle, distance_mm))
        return np.asarray([(distance * 0.001 * math.cos(angle),
                            distance * 0.001 * math.sin(angle))
                           for angle, distance in angular_bins.values()], dtype=np.float64).reshape(-1, 2)

    def _score(self, field, local_points, pose):
        cos_a, sin_a = math.cos(pose[2]), math.sin(pose[2])
        world_x = pose[0] + cos_a * local_points[:, 0] - sin_a * local_points[:, 1]
        world_y = pose[1] + sin_a * local_points[:, 0] + cos_a * local_points[:, 1]
        cell_x = np.floor(world_x / self.grid.resolution_m).astype(int) + self.grid.center
        cell_y = np.floor(world_y / self.grid.resolution_m).astype(int) + self.grid.center
        inside = ((cell_x >= 0) & (cell_x < self.grid.cell_count)
                  & (cell_y >= 0) & (cell_y < self.grid.cell_count))
        values = np.zeros(len(local_points), dtype=np.float32)
        values[inside] = field[cell_y[inside], cell_x[inside]]
        return float(values.mean()), int(np.count_nonzero(values >= 0.7))

    def _match(self, local_points):
        field = self.grid.match_field()
        start = self.pose.copy()
        base_raw, base_matches = self._score(field, local_points, start)
        best = start.copy()
        best_raw, best_matches = base_raw, base_matches
        best_value = base_raw

        def try_pose(candidate):
            nonlocal best, best_raw, best_matches, best_value
            raw, matches = self._score(field, local_points, candidate)
            translation = math.hypot(candidate[0] - start[0], candidate[1] - start[1])
            rotation = abs(candidate[2] - start[2])
            value = raw - 0.05 * (translation / 0.2) ** 2 \
                        - 0.03 * (rotation / math.radians(4)) ** 2
            if value > best_value:
                best, best_raw, best_matches, best_value = candidate, raw, matches, value

        for angle_deg in (-4, -2, 0, 2, 4):
            for dx in (-0.2, -0.1, 0.0, 0.1, 0.2):
                for dy in (-0.2, -0.1, 0.0, 0.1, 0.2):
                    try_pose(start + (dx, dy, math.radians(angle_deg)))
        coarse = best.copy()
        for angle_deg in (-1, 0, 1):
            for dx in (-0.05, 0.0, 0.05):
                for dy in (-0.05, 0.0, 0.05):
                    try_pose(coarse + (dx, dy, math.radians(angle_deg)))
        return best, best_raw, best_matches, base_raw, base_matches

    def _world_hits(self, points):
        x, y, heading = self.pose
        return [(x + distance * 0.001 * math.cos(angle + heading),
                 y + distance * 0.001 * math.sin(angle + heading))
                for angle, distance in points]

    def process(self, points):
        if len(points) < 40:
            self.status = "Az olcum: harita korunuyor"
            return self._world_hits(points)

        if not self.ready:
            self.bootstrap_scans += 1
            self.pending_pose = None
            self.status = "Ilk harita olusuyor"
            hits = self.grid.add_scan(points, self.pose)
            if self.bootstrap_scans >= 20 and np.count_nonzero(self.grid.stable_obstacles()) >= 80:
                self.ready = True
            return hits

        local_points = self._sample_points(points)
        if len(local_points) < 25:
            self.status = "Az olcum: harita korunuyor"
            return self._world_hits(points)

        best, best_raw, best_matches, base_raw, base_matches = self._match(local_points)
        distance = math.hypot(best[0] - self.pose[0], best[1] - self.pose[1])
        angle_change = abs(best[2] - self.pose[2])
        moved = distance >= 0.075 or angle_change >= math.radians(1.5)
        confident = best_raw >= 0.35 and best_matches >= 18

        if moved and confident and best_raw - base_raw >= 0.08:
            previous = self.pending_pose
            self.pending_pose = best.copy()
            if previous is None or math.hypot(best[0] - previous[0], best[1] - previous[1]) > 0.12 \
                    or abs(best[2] - previous[2]) > math.radians(2.5):
                self.status = "Hareket teyidi bekleniyor"
                return self._world_hits(points)
            self.pose = best
            self.pose[2] = math.atan2(math.sin(self.pose[2]), math.cos(self.pose[2]))
            self.pending_pose = None
            if math.hypot(self.pose[0] - self.path[-1][0],
                          self.pose[1] - self.path[-1][1]) >= 0.05:
                self.path.append((float(self.pose[0]), float(self.pose[1])))
            self.status = "Konum eslesti"
        elif base_raw >= 0.35 and base_matches >= 18:
            self.pending_pose = None
            self.status = "Konum sabit"
        else:
            self.pending_pose = None
            self.status = "Eslesme zayif: harita korunuyor"
            return self._world_hits(points)

        return self.grid.add_scan(points, self.pose, hit_threshold=15)


class TcpLidar:
    """ESP'nin Wi-Fi TCP akisina baglan; kesilince yeniden dene."""

    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.socket = None
        self.next_retry = 0.0
        self.generation = 0
        self.started = time.monotonic()
        self.target_host = None if host == "auto" else host
        self.discovery = None
        if host == "auto":
            self.discovery = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.discovery.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.discovery.bind(("0.0.0.0", 8766))
            self.discovery.setblocking(False)

    @property
    def connected(self):
        return self.socket is not None

    def _drop_connection(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None

    def close(self):
        self._drop_connection()
        if self.discovery is not None:
            self.discovery.close()
            self.discovery = None

    def read(self):
        if self.socket is None:
            if self.discovery is not None:
                try:
                    while True:
                        message, address = self.discovery.recvfrom(128)
                        if message == b"LIDAR_SLAM_ESP_V1" and address[0] != self.target_host:
                            self.target_host = address[0]
                            self.next_retry = 0.0
                            print(f"ESP bulundu: {self.target_host}")
                except BlockingIOError:
                    pass
            if self.target_host is None and time.monotonic() - self.started >= 3.0:
                self.target_host = "192.168.4.1"  # ESP'nin kendi Wi-Fi agi
            if self.target_host is None:
                return b""
            if time.monotonic() < self.next_retry:
                return b""
            try:
                self.socket = socket.create_connection((self.target_host, self.port), timeout=0.7)
                self.socket.settimeout(0.05)
                self.generation += 1
                print(f"Wi-Fi baglandi: {self.target_host}:{self.port}")
            except OSError as exc:
                print(f"Wi-Fi bekleniyor: {exc}")
                self.next_retry = time.monotonic() + 2.0
                return b""

        try:
            data = self.socket.recv(4096)
            if data:
                return data
        except socket.timeout:
            return b""
        except OSError as exc:
            print(f"Wi-Fi baglantisi kesildi: {exc}")
        else:
            print("Wi-Fi baglantisi kapandi.")
        self._drop_connection()
        self.next_retry = time.monotonic() + 1.0
        return b""


def main():
    cli = argparse.ArgumentParser(description="LiDAR ile 2B konum tahmini ve doluluk haritasi")
    cli.add_argument("--transport", choices=("wifi", "serial"), default="wifi")
    cli.add_argument("--host", default="auto")
    cli.add_argument("--tcp-port", type=int, default=8765)
    cli.add_argument("--port", default="/dev/ttyACM0")
    cli.add_argument("--baud", type=int, default=460800)
    cli.add_argument("--map-size", type=float, default=12.0, help="Kare haritanin kenari (metre)")
    args = cli.parse_args()

    parser = DeltaParser()
    grid = OccupancyGrid(size_m=args.map_size)
    mapper = SlamMapper(grid)
    plt.ion()
    fig, axis = plt.subplots(figsize=(8, 8))
    colors = ListedColormap(["#f8fafc", "#aebac6", "#203247"])
    extent = (-grid.half_size_m, grid.half_size_m,
              -grid.half_size_m, grid.half_size_m)
    image = axis.imshow(grid.classes(), origin="lower", extent=extent,
                        cmap=colors, vmin=-0.5, vmax=2.5, interpolation="nearest")
    scatter = axis.scatter([], [], s=5, c="#087dc1", linewidths=0, alpha=0.75)
    path_line, = axis.plot([0], [0], color="#d33235", linewidth=1.5, alpha=0.7)
    heading_line, = axis.plot([0, 0.3], [0, 0], color="#d33235", linewidth=2,
                              zorder=5)
    pose_marker = axis.scatter([0], [0], marker="+", s=110, c="#d33235",
                               linewidths=2, zorder=6)
    axis.set_xlim(extent[:2])
    axis.set_ylim(extent[2:])
    axis.set_aspect("equal")
    axis.set_xlabel("X (metre)")
    axis.set_ylabel("Y (metre)")
    axis.set_xticks(np.arange(math.ceil(-grid.half_size_m), grid.half_size_m + 1, 1))
    axis.set_yticks(np.arange(math.ceil(-grid.half_size_m), grid.half_size_m + 1, 1))
    axis.grid(color="#667788", alpha=0.25, linewidth=0.5)
    axis.legend(handles=[Patch(color="#f8fafc", label="Bos"),
                         Patch(color="#aebac6", label="Bilinmeyen"),
                         Patch(color="#203247", label="Engel")],
                loc="upper right", fontsize=8)
    axis.set_title("LiDAR verisi bekleniyor")
    fig.tight_layout(rect=(0, 0, 1, 0.94))

    def on_key(event):
        if event.key == "t":
            mapper.clear()
            image.set_data(grid.classes())
            scatter.set_offsets(np.empty((0, 2)))
            path_line.set_data([0], [0])
            heading_line.set_data([0, 0.3], [0, 0])
            pose_marker.set_offsets(np.asarray([[0, 0]]))
            fig.canvas.draw_idle()
            print("Harita temizlendi.")
        elif event.key == "m":
            target = Path(__file__).resolve().parent / "kaydedilen_harita.png"
            fig.savefig(target, dpi=180)
            print(f"Harita kaydedildi: {target}")

    fig.canvas.mpl_connect("key_press_event", on_key)
    fig.show()

    scan_points = []
    previous_angle = None
    last_report = time.monotonic()
    total_bytes = 0
    frequency_hz = 0.0
    scan_count = 0
    last_draw = 0.0

    source = (TcpLidar(args.host, args.tcp_port) if args.transport == "wifi"
              else serial.Serial(args.port, args.baud, timeout=0.05))
    last_generation = 0
    try:
        if args.transport == "serial":
            print(f"{args.port} acildi ({args.baud} baud). LiDAR verisi bekleniyor...")
        while plt.fignum_exists(fig.number):
            if args.transport == "wifi":
                incoming = source.read()
                if source.generation != last_generation:
                    parser = DeltaParser()
                    scan_points.clear()
                    previous_angle = None
                    last_generation = source.generation
                if not source.connected and axis.get_title() != "ESP Wi-Fi baglantisi bekleniyor":
                    axis.set_title("ESP Wi-Fi baglantisi bekleniyor")
                    fig.canvas.draw_idle()
            else:
                incoming = source.read(max(1, min(source.in_waiting, 4096)))
            total_bytes += len(incoming)
            for packet in parser.feed(incoming):
                frequency_hz, start_angle, points = decode(packet)
                if start_angle is None:
                    continue
                if (previous_angle is not None and start_angle < previous_angle - 180
                        and scan_points):
                    visible_hits = mapper.process(scan_points)
                    scan_count += 1
                    now = time.monotonic()
                    if now - last_draw >= 0.3:
                        image.set_data(grid.classes())
                        scatter.set_offsets(np.asarray(visible_hits).reshape(-1, 2))
                        pose_marker.set_offsets(mapper.pose[:2].reshape(1, 2))
                        path = np.asarray(mapper.path)
                        path_line.set_data(path[:, 0], path[:, 1])
                        heading_line.set_data(
                            [mapper.pose[0], mapper.pose[0] + 0.3 * math.cos(mapper.pose[2])],
                            [mapper.pose[1], mapper.pose[1] + 0.3 * math.sin(mapper.pose[2])])
                        axis.set_title(
                            f"LiDAR SLAM | {frequency_hz:.2f} tur/sn | "
                            f"Konum: ({mapper.pose[0]:+.2f}, {mapper.pose[1]:+.2f}) m, "
                            f"{math.degrees(mapper.pose[2]):+.1f} derece\n"
                            f"{mapper.status} | {len(visible_hits)} nokta | "
                            "T: temizle   M: PNG kaydet")
                        fig.canvas.draw_idle()
                        last_draw = now
                    scan_points.clear()
                previous_angle = start_angle
                scan_points.extend(points)

            now = time.monotonic()
            if now - last_report >= 2:
                print(f"Bayt: {total_bytes}, gecerli paket: {parser.valid_packets}, "
                      f"CRC hatasi: {parser.bad_checksums}, hiz: {frequency_hz:.2f} tur/sn, "
                      f"tur: {scan_count}, konum: ({mapper.pose[0]:+.2f}, "
                      f"{mapper.pose[1]:+.2f}, {math.degrees(mapper.pose[2]):+.1f}), "
                      f"durum: {mapper.status}")
                last_report = now
            plt.pause(0.001)
    finally:
        source.close()


if __name__ == "__main__":
    main()
