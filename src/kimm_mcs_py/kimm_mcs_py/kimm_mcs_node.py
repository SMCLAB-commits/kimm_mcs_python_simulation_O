import rclpy
from rclpy.node import Node
import serial
import math
from threading import Lock
import transforms3d.euler as euler

from kimm_ugv_msgs.msg import UgvCtrlCmd
from sensor_msgs.msg import NavSatFix, PointCloud
from geometry_msgs.msg import QuaternionStamped
from std_msgs.msg import ByteMultiArray

try:
    from ublox_msgs.msg import NavPVT
except Exception:
    NavPVT = None

try:
    from nmea_msgs.msg import Sentence
except Exception:
    Sentence = None


class KimmMcsNode(Node):
    def __init__(self):
        super().__init__("kimm_mcs")

        self.port = self.declare_parameter("serial_port", "/dev/ttyUSB0").value
        self.baud_rate = self.declare_parameter("baud_rate", 57600).value

        # 시뮬레이션 플래그(처리 로직은 동일, I/O는 실제 시리얼 사용)
        self.simulation = self._as_bool(
            self.declare_parameter("simulation", False).value, False
        )

        self.sim_op_mode = int(self.declare_parameter("sim_operation_mode", 0).value)
        self.sim_cycle_modes = self._as_bool(
            self.declare_parameter("sim_cycle_modes", False).value, False
        )

        # 디버깅 옵션: 원본 바이트 덤프 / 체크섬 비교 출력
        self.debug_rx_raw = self._as_bool(
            self.declare_parameter("debug_rx_raw", False).value, False
        )
        self.debug_rx_checksum = self._as_bool(
            self.declare_parameter("debug_rx_checksum", True).value, True
        )

        self.get_logger().info(
            f"[params] simulation={self.simulation}, sim_operation_mode={self.sim_op_mode}, "
            f"sim_cycle_modes={self.sim_cycle_modes}, debug_rx_raw={self.debug_rx_raw}, "
            f"debug_rx_checksum={self.debug_rx_checksum}"
        )

        self._sim_tick = 0  # 0.1s 타이머 틱 (시뮬 적분용)

        self.pub = self.create_publisher(UgvCtrlCmd, "mcs_cmd", 10)

        self.sub_ugv = self.create_subscription(
            PointCloud, "ugv_sen", self.sub_ugv_callback, 10
        )
        self.sub_gps = self.create_subscription(
            NavSatFix, "fix", self.sub_gps_callback, 10
        )
        self.sub_heading = self.create_subscription(
            QuaternionStamped, "heading", self.sub_heading_callback, 10
        )
        self.sub_lp = self.create_subscription(
            ByteMultiArray, "lp_status", self.sub_lp_callback, 10
        )

        if NavPVT is not None:
            self.sub_navpvt = self.create_subscription(
                NavPVT, "ublox/navpvt", self.sub_navpvt_callback, 10
            )
            self.get_logger().info("[sat] using ublox_msgs/NavPVT.numSV")

        if Sentence is not None:
            self.sub_nmea = self.create_subscription(
                Sentence, "nmea_sentence", self.sub_nmea_callback, 10
            )
            self.get_logger().info("[sat] using nmea_msgs/Sentence (GSV)")

        self.recv_buffer = bytearray()
        self.lock = Lock()

        # 상태 변수 초기화
        self.fd = None
        self.recved_packet = bytearray(256)
        self.f_gmcs_connected = False
        self.f_emergency = False
        self.info_time = self.get_clock().now().nanoseconds / 1e9
        self._last_status_print = 0.0  # 상태 로그 주기 제어(공통)

        # C++ 멤버에 해당하는 데이터들
        self.GPS_SAT_N = 0
        self.ROLL_ANGLE = 0.0
        self.PITCH_ANGLE = 0.0
        self.YAW_ANGLE = 0.0
        self.UGV_LAT = 0.0
        self.UGV_LON = 0.0
        self.UGV_ALT = 0.0
        self.GROUND_SPEED = 0
        self.SIMULATION_ONOFF = 1 if self.simulation else 0
        self.ERROR_STATE = 0
        self.EMERGENCY_CONTROLLING = 0
        self.SYSTEM_VOLTAGE1 = 0
        self.LP1_STATE = 0
        self.LP2_STATE = 0

        # 수신 제어 관련 변수들
        self.operation_mode = 0
        self.stick_steer_cmd = 0.0  # deg [-90,90]
        self.stick_brake_cmd = 0.0  # %
        self.stick_accel_cmd = 0.0  # %
        self.stick_ruddr_cmd = 0

        self.waypt_altitude_cmd = 0.0  # m
        self.waypt_max_spd_cmd = 0.0  # kph or m/s (파라미터에 따름)
        self.waypt_head_ang_cmd = 0.0  # deg

        self.takeoff_altitude_cmd = 0.0
        self.takeoff_climbrate_cmd = 0.0
        self.takeoff_head_ang_cmd = 0.0

        self.landing_site_cmd = 0.0
        self.landing_climbrate_cmd = 0.0
        self.landing_head_ang_cmd = 0.0

        self.emergency_mode = False

        self.tar_waypt_latitude = 0.0
        self.tar_waypt_longitude = 0.0

        self.switch_cmd_1_8 = 0
        self.switch_cmd_9_16 = 0

        self.lp1_landing_cmd = 0
        self.lp1_takeoff_cmd = 0
        self.lp1_landing_done = 0
        self.lp1_takeoff_done = 0
        self.lp2_landing_cmd = 0
        self.lp2_takeoff_cmd = 0
        self.lp2_landing_done = 0
        self.lp2_takeoff_done = 0

        # 시뮬레이션 기준 시작 위치(실 GPS 없을 때)
        self.lat_0 = 34.6109320
        self.lon_0 = 127.2078780
        self.lat_cur = self.lat_0
        self.lon_cur = self.lon_0
        self.simul_time = 0.0

        # UGV 실시간 센서 데이터
        self.ugv_real_str = 0.0
        self.ugv_real_brk = 0.0
        self.ugv_real_vel = 0.0
        self.ugv_real_volt = 0.0

        # ICD/통신 파라미터
        self.icd_frame_variant = self.declare_parameter(
            "icd_frame_variant", "long"
        ).value

        # ID/메시지 ID 파라미터화
        self.source_id = int(self.declare_parameter("source_id", 0x01).value)
        self.dest_id = int(self.declare_parameter("dest_id", 0x02).value)
        self.message_id_down = int(self.declare_parameter("message_id_down", 101).value)

        # Waypoint 속도 단위 확정 ("kph" or "mps")
        self.waypoint_speed_unit = self.declare_parameter(
            "waypoint_speed_unit", "kph"
        ).value

        # 사내 확장 비트 사용 여부(기본 끔)
        self.enable_icd_extensions = bool(
            self.declare_parameter("enable_icd_extensions", False).value
        )

        # ── 항상 시리얼 오픈 (시뮬레이션이어도 GMCS Uplink를 받아야 함)
        try:
            self.fd = serial.Serial(self.port, self.baud_rate, timeout=0.1)
            self.get_logger().info(f"Serial port {self.port} opened")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port {self.port}: {e}")
            rclpy.shutdown()

        # 시뮬 적분 타이머(시뮬레이션일 때만 내부 상태를 업데이트)
        self._t = 0.0
        if self.simulation:
            self.sim_timer = self.create_timer(0.1, self._sim_timer_cb)

        # 주기 타이머
        self.read_timer = self.create_timer(0.1, self.read_serial_data)
        self.write_timer = self.create_timer(0.1, self.send_packet)

        self.v_max_mps = float(
            self.declare_parameter("v_max_mps", 5.0).value
        )  # 최대 전진속도 [m/s]
        self.wheelbase_m = float(
            self.declare_parameter("wheelbase_m", 1.2).value
        )  # 휠베이스 L [m]
        self.delta_max_deg = float(
            self.declare_parameter("delta_max_deg", 30.0).value
        )  # 최대 조향각 δ_max [deg]
        self.k_heading = float(
            self.declare_parameter("k_heading", 0.8).value
        )  # 경로점 헤딩 추종 게인(δ = k * heading_error)

        self.sim_ignore_gps = self._as_bool(
            self.declare_parameter("sim_ignore_gps", True).value, True
        )
        self.sim_ignore_heading = self._as_bool(
            self.declare_parameter("sim_ignore_heading", True).value, True
        )
        self.sim_downlink_use_sim_speed = self._as_bool(
            self.declare_parameter("sim_downlink_use_sim_speed", True).value, True
        )

    # ─────────────────────────── utils ───────────────────────────
    def _as_bool(self, v, default=False):
        if isinstance(v, bool):
            return v
        if isinstance(v, str):
            return v.strip().lower() in ("1", "true", "yes", "on")
        if isinstance(v, int):
            return v != 0
        return default

    def _hexdump(self, b: bytes, max_len: int = 256) -> str:
        s = " ".join(f"{x:02X}" for x in b)
        return s if len(s) <= max_len else s[:max_len] + " ...(trunc)"

    def _log_status(self, tx_checksum: int):
        self.get_logger().info("==================== From GMCS ====================")
        self.get_logger().info(f"operation mode : {self.operation_mode}")
        if self.operation_mode == 1:
            self.get_logger().info(
                f"str : {self.stick_steer_cmd:.3f} deg, "
                f"brk : {self.stick_brake_cmd:.3f}, "
                f"acc : {self.stick_accel_cmd:.3f} %"
            )
        if self.operation_mode == 2:
            self.get_logger().info(
                f"tar lat : {self.tar_waypt_latitude:.6f}, "
                f"tar lon : {self.tar_waypt_longitude:.6f}, "
                f"spd : {self.waypt_max_spd_cmd:.3f}, "
                f"head : {self.waypt_head_ang_cmd:.3f}"
            )
        if self.operation_mode == 5:
            self.get_logger().info(
                f"take off heading angle : {self.takeoff_head_ang_cmd:.3f}"
            )
        if self.operation_mode == 6:
            self.get_logger().info(
                f"landing heading angle : {self.landing_head_ang_cmd:.3f}"
            )

        self.get_logger().info("==================== From DCS ====================")
        self.get_logger().info(
            f"UGV str : {self.ugv_real_str:.3f}, "
            f"UGV vel : {self.ugv_real_vel:.3f}, "
            f"UGV brk : {self.ugv_real_brk:.3f}, "
            f"UGV voltage : {self.ugv_real_volt:.3f}"
        )
        self.get_logger().info(
            f"LP1 - charge : {(self.LP1_STATE >> 7) & 0x01}, "
            f"fix : {(self.LP1_STATE >> 6) & 0x01}, "
            f"up/down : {(self.LP1_STATE >> 5) & 0x01}, "
            f"T/L ready : {(self.LP1_STATE >> 4) & 0x01}, "
            f"T/L ok : {(self.LP1_STATE >> 3) & 0x01}, "
            f"UAV OCC : {(self.LP1_STATE >> 2) & 0x01}"
        )
        self.get_logger().info(
            f"LP2 - charge : {(self.LP2_STATE >> 7) & 0x01}, "
            f"fix : {(self.LP2_STATE >> 6) & 0x01}, "
            f"up/down : {(self.LP2_STATE >> 5) & 0x01}, "
            f"T/L ready : {(self.LP2_STATE >> 4) & 0x01}, "
            f"T/L ok : {(self.LP2_STATE >> 3) & 0x01}, "
            f"UAV OCC : {(self.LP2_STATE >> 2) & 0x01}"
        )
        spd = (
            (self.GROUND_SPEED / 10.0)
            if (self.simulation and self.sim_downlink_use_sim_speed)
            else float(self.ugv_real_vel)
        )
        self.get_logger().info(
            f"UGV lat/lon/alt : {self.UGV_LAT:.7f}, {self.UGV_LON:.7f}, {self.UGV_ALT:.1f} | "
            f"heading : {self.YAW_ANGLE:.1f} | spd : {spd:.2f} m/s"
        )

        # 실기/시뮬 동일 문구로 TX checksum 표기
        self.get_logger().info(f"TX checksum: {tx_checksum}")

    def _u16_hi(self, x):
        return (x >> 8) & 0xFF

    def _u16_lo(self, x):
        return x & 0xFF

    def _angle_to_short(self, angle_deg: float) -> int:
        return int((angle_deg + 180.0) / 360.0 * 65535) & 0xFFFF

    def _norm180(self, ang_deg: float) -> float:
        # 어떤 각도든 [-180, +180) 범위로 정규화
        return ((float(ang_deg) + 180.0) % 360.0) - 180.0

    def _heading_to_u16(self, heading_deg: float) -> int:
        # uplink용 0 ~ 360
        return int(((heading_deg % 360.0) / 360.0) * 65535) & 0xFFFF

    def _double_to_int32_1e7(self, v: float) -> int:
        iv = int(round(v * 1e7))
        if iv > 2147483647:
            iv = 2147483647
        if iv < -2147483648:
            iv = -2147483648
        return iv

    # ─────────────────────────── read (GMCS→Node) ───────────────────────────
    def read_serial_data(self):
        if self.fd is None or not self.fd.is_open:
            return

        try:
            data = self.fd.read(self.fd.in_waiting or 1)
            if data:
                self.recv_buffer.extend(data)

                # 안전장치: 한 번에 너무 많이 돌지 않도록
                for _ in range(256):
                    # 1) 헤더 탐색
                    header_pos = self.recv_buffer.find(b"\xaa\x55")
                    if header_pos == -1:
                        # 헤더 못 찾으면 버퍼 과대 방지
                        if len(self.recv_buffer) > 1024:
                            self.recv_buffer.clear()
                        break

                    # 헤더 앞부분 버리기
                    if header_pos > 0:
                        del self.recv_buffer[:header_pos]

                    # 최소 길이(헤더+payload_len 읽기용) 확인
                    if len(self.recv_buffer) < 4:
                        break

                    # 2) payload length로 프레임 길이/체크섬 범위 판별
                    payload_len = self.recv_buffer[2]
                    if payload_len == 61:
                        total_len = 63  # long variant
                        cks_range_end = 61  # sum(2..60)
                        cks_pos_msb, cks_pos_lsb = 61, 62
                    elif payload_len == 31:
                        total_len = 34  # short variant
                        cks_range_end = 32  # sum(2..31)
                        cks_pos_msb, cks_pos_lsb = 32, 33
                    else:
                        # 예상 외 길이 → 헤더 한 바이트부터 밀어가며 재탐색
                        del self.recv_buffer[0]
                        continue

                    # 3) 프레임 전체 도착했는지 확인
                    if len(self.recv_buffer) < total_len:
                        # 더 읽을 데이터 대기
                        break

                    packet = self.recv_buffer[:total_len]

                    # (옵션) 원본 패킷 덤프
                    if self.debug_rx_raw:
                        self.get_logger().info(f"[RX raw] {self._hexdump(packet)}")

                    # 4) 체크섬 검증
                    checksum_calc = sum(packet[2:cks_range_end]) & 0xFFFF
                    checksum_recv = (packet[cks_pos_msb] << 8) | packet[cks_pos_lsb]

                    if self.debug_rx_checksum:
                        variant = "long" if total_len == 63 else "short"
                        self.get_logger().info(
                            f"[RX cks] calc={checksum_calc} recv={checksum_recv} len={total_len} variant={variant}"
                        )

                    if checksum_calc != checksum_recv:
                        # 실패 시, 바디 덤프로 디버깅 지원
                        if self.debug_rx_checksum:
                            self.get_logger().warning(
                                f"[RX cks mismatch] body={self._hexdump(packet[2:cks_range_end])}"
                            )
                        # 헤더 한 바이트 밀고 재시도
                        del self.recv_buffer[0]
                        continue

                    # 5) 정상 프레임 → 처리
                    self.process_packet(packet)
                    del self.recv_buffer[:total_len]

                    # 루프 계속: 버퍼에 남은 다른 프레임도 처리 시도
                    if not self.recv_buffer:
                        break

        except Exception as e:
            self.get_logger().warning(f"Error reading serial data: {e}")

    # ─────────────────────────── write (Node→GMCS) ───────────────────────────
    def send_packet(self):
        # 공통 패킷 빌드 함수
        def build_downlink_packet():
            long_variant = str(self.icd_frame_variant).lower() == "long"

            if long_variant:
                pkt = bytearray(63)
                pkt[0:2] = b"\xaa\x55"
                pkt[2] = 61
            else:
                pkt = bytearray(34)
                pkt[0:2] = b"\xaa\x55"
                pkt[2] = 31

            # Uplink Echo-Back (ICD: uplink 3~31 → downlink 3~31 복사)
            if self.recved_packet and len(self.recved_packet) >= 32:
                pkt[3:32] = self.recved_packet[3:32]

            if long_variant:
                # ============ ICD Long Variant Layout ============
                pkt[32] = 0

                # 33: GPS 위성 수
                pkt[33] = self.GPS_SAT_N & 0xFF

                # 34~39: Roll/Pitch/Yaw (−180~+180 → u16)
                ru = self._angle_to_short(self.ROLL_ANGLE)
                pu = self._angle_to_short(self.PITCH_ANGLE)
                yu = self._angle_to_short(self.YAW_ANGLE)
                pkt[34], pkt[35] = (ru >> 8) & 0xFF, ru & 0xFF
                pkt[36], pkt[37] = (pu >> 8) & 0xFF, pu & 0xFF
                pkt[38], pkt[39] = (yu >> 8) & 0xFF, yu & 0xFF

                # 40~47: Lat/Lon (int32, deg × 1e7, big-endian)
                lat_i = self._double_to_int32_1e7(self.UGV_LAT)
                lon_i = self._double_to_int32_1e7(self.UGV_LON)
                pkt[40:44] = lat_i.to_bytes(4, "big", signed=True)
                pkt[44:48] = lon_i.to_bytes(4, "big", signed=True)

                # 48~49: Alt −100~+1000 m → u16
                alt_u16 = int(((self.UGV_ALT + 100.0) / 1100.0) * 65535) & 0xFFFF
                pkt[48], pkt[49] = (alt_u16 >> 8) & 0xFF, alt_u16 & 0xFF

                # 50: Ground Speed (m/s × 10) [1 byte]
                v_for_downlink = (
                    (self.GROUND_SPEED / 10.0)
                    if (self.simulation and self.sim_downlink_use_sim_speed)
                    else float(self.ugv_real_vel)
                )
                gs_byte = int(max(0.0, v_for_downlink) * 10.0) & 0xFF
                pkt[50] = gs_byte

                # 51~52: Course Heading (~180 ~ 180)
                ch = self._angle_to_short(self.YAW_ANGLE)
                pkt[51], pkt[52] = (ch >> 8) & 0xFF, ch & 0xFF

                # 53: Simulation ON/OFF 등 상태 비트
                pkt[53] = (self.SIMULATION_ONOFF & 0x01) << 7

                # 54: Error/EMG 상태 비트
                pkt[54] = ((self.ERROR_STATE & 0x01) << 7) | (
                    (self.EMERGENCY_CONTROLLING & 0x01) << 6
                )

                # 55~56: System Voltage1 (V × 100)
                v1 = int(float(self.SYSTEM_VOLTAGE1) * 100.0) & 0xFFFF
                pkt[55], pkt[56] = (v1 >> 8) & 0xFF, v1 & 0xFF

                # 57~60: Reserved
                pkt[57:61] = b"\x00\x00\x00\x00"

                # 체크섬(long): sum(2..60) → [61],[62]
                checksum = sum(pkt[2:61]) & 0xFFFF
                pkt[61], pkt[62] = (checksum >> 8) & 0xFF, checksum & 0xFF

            else:
                # ============ ICD Short Variant ============
                checksum = sum(pkt[2:32]) & 0xFFFF
                pkt[32], pkt[33] = (checksum >> 8) & 0xFF, checksum & 0xFF

            return pkt, checksum

        # 연결되어 있지 않으면 송신 보류
        if not self.fd or not self.fd.is_open or not self.f_gmcs_connected:
            return

        with self.lock:
            pkt, checksum = build_downlink_packet()
            try:
                self.fd.write(pkt)
            except Exception as e:
                self.get_logger().warning(f"Failed to send packet: {e}")

            now = self.get_clock().now().nanoseconds / 1e9
            if now - self.info_time > 1.0:
                self.info_time = now
                self._log_status(checksum)

    # ─────────────────────────── packet ───────────────────────────
    def process_packet(self, packet):
        # 1) 헤더/길이/체크섬 검증 (short/long 변형 모두 지원)
        if len(packet) < 4 or packet[0] != 0xAA or packet[1] != 0x55:
            self.get_logger().info("packet is broken")
            return

        payload_len = packet[2]
        if payload_len == 61:
            cks_range_end = 61  # sum 2..60
            cks_pos_msb, cks_pos_lsb = 61, 62
            total_len_expected = 63
        elif payload_len == 31:
            cks_range_end = 32  # sum 2..31
            cks_pos_msb, cks_pos_lsb = 32, 33
            total_len_expected = 34
        else:
            self.get_logger().info(f"unsupported payload length: {payload_len}")
            return

        if len(packet) != total_len_expected:
            self.get_logger().info("packet length mismatch")
            return

        checksum_calc = sum(packet[2:cks_range_end]) & 0xFFFF
        checksum_recv = (packet[cks_pos_msb] << 8) | packet[cks_pos_lsb]
        self.get_logger().info(
            f"checksum calc: {checksum_calc}, checksum recv: {checksum_recv}"
        )
        if checksum_calc != checksum_recv:
            self.get_logger().info(
                f"checksum mismatch: calc {checksum_calc}, recv {checksum_recv}"
            )
            return

        # 2) 유효 패킷 → 상태 갱신
        with self.lock:
            self.recved_packet = bytearray(packet)
            self.f_gmcs_connected = True

            self.payload_length = packet[2]
            self.packet_sequency = packet[3]
            self.source_id = packet[4]
            self.destination_id = packet[6]
            self.message_id = packet[9]
            self.operation_mode = packet[10]

            self.f_emergency = self.operation_mode == 255

            # === Operation Mode 별 해석 ===
            if self.operation_mode == 1:
                self.stick_steer_cmd = (
                    ((packet[11] << 8) | packet[12]) * 180.0 / 65535.0
                ) - 90.0  # deg [-90,90]
                self.stick_brake_cmd = (
                    ((packet[13] << 8) | packet[14]) * 100.0 / 65535.0
                )  # %
                self.stick_accel_cmd = (
                    ((packet[15] << 8) | packet[16]) * 100.0 / 65535.0
                )  # %
                self.stick_ruddr_cmd = 0
            else:
                self.stick_steer_cmd = 0.0
                self.stick_brake_cmd = 0.0
                self.stick_accel_cmd = 0.0
                self.stick_ruddr_cmd = 0

            # Waypoint(2): 속도 단위(kph/mps) 반영
            if self.operation_mode == 2:
                self.waypt_altitude_cmd = (
                    ((packet[11] << 8) | packet[12]) * 1000.0 / 65535.0
                )

                u16_spd = (packet[13] << 8) | packet[14]
                unit = str(getattr(self, "waypoint_speed_unit", "kph")).lower()
                if unit == "kph":
                    # ICD가 kph라면: 0xFFFF = 3600 kph
                    self.waypt_max_spd_cmd = (u16_spd * 3600.0) / 65535.0  # kph
                else:
                    # m/s 해석
                    self.waypt_max_spd_cmd = (u16_spd * 1000.0) / 65535.0  # m/s

                self.waypt_head_ang_cmd = (
                    ((packet[15] << 8) | packet[16]) * 360.0 / 65535.0
                )

            # Take-off(5): 등락률(−100~+100 m/s) 복원
            if self.operation_mode == 5:
                self.takeoff_altitude_cmd = (
                    ((packet[11] << 8) | packet[12]) * 1000.0 / 65535.0
                )
                self.takeoff_climbrate_cmd = (
                    ((packet[13] << 8) | packet[14]) * 200.0 / 65535.0
                ) - 100.0
                self.takeoff_head_ang_cmd = (
                    ((packet[15] << 8) | packet[16]) * 360.0 / 65535.0
                )

            # Landing(6): 등락률(−100~+100 m/s) 복원
            if self.operation_mode == 6:
                self.landing_site_cmd = float(packet[11])
                self.landing_climbrate_cmd = (
                    ((packet[13] << 8) | packet[14]) * 200.0 / 65535.0
                ) - 100.0
                self.landing_head_ang_cmd = (
                    ((packet[15] << 8) | packet[16]) * 360.0 / 65535.0
                )

            # 3) 타깃 위경도 (int32 1e-7 스케일)
            temp_lat = (
                (packet[21] << 24) | (packet[22] << 16) | (packet[23] << 8) | packet[24]
            )
            temp_lon = (
                (packet[25] << 24) | (packet[26] << 16) | (packet[27] << 8) | packet[28]
            )
            if temp_lat & 0x80000000:
                temp_lat -= 0x100000000
            if temp_lon & 0x80000000:
                temp_lon -= 0x100000000
            self.tar_waypt_latitude = temp_lat * 1e-7
            self.tar_waypt_longitude = temp_lon * 1e-7

            # 4) LP 상태/스위치
            lp_byte = packet[29]
            self.lp1_landing_cmd = (lp_byte >> 7) & 0x01
            self.lp1_takeoff_cmd = (lp_byte >> 6) & 0x01
            self.lp1_landing_done = (lp_byte >> 5) & 0x01
            self.lp1_takeoff_done = (lp_byte >> 4) & 0x01
            self.lp2_landing_cmd = (lp_byte >> 3) & 0x01
            self.lp2_takeoff_cmd = (lp_byte >> 2) & 0x01
            self.lp2_landing_done = (lp_byte >> 1) & 0x01
            self.lp2_takeoff_done = lp_byte & 0x01

            self.switch_cmd_1_8 = packet[30] - 256 if packet[30] > 127 else packet[30]
            self.switch_cmd_9_16 = packet[31] - 256 if packet[31] > 127 else packet[31]

            # 5) 퍼블리시
            msg = UgvCtrlCmd()
            msg.operation_mode = self.operation_mode
            msg.stick_steer_cmd = self.stick_steer_cmd
            msg.stick_brake_cmd = self.stick_brake_cmd
            msg.stick_accel_cmd = self.stick_accel_cmd
            msg.stick_ruddr_cmd = self.stick_ruddr_cmd
            msg.waypt_altitude_cmd = self.waypt_altitude_cmd
            msg.waypt_max_spd_cmd = self.waypt_max_spd_cmd
            msg.waypt_head_ang_cmd = self.waypt_head_ang_cmd
            msg.takeoff_altitude_cmd = self.takeoff_altitude_cmd
            msg.takeoff_climbrate_cmd = self.takeoff_climbrate_cmd
            msg.takeoff_head_ang_cmd = self.takeoff_head_ang_cmd
            msg.landing_site_cmd = self.landing_site_cmd
            msg.landing_climbrate_cmd = self.landing_climbrate_cmd
            msg.landing_head_ang_cmd = self.landing_head_ang_cmd
            msg.emergency_mode = int(self.f_emergency)
            msg.tar_waypt_latitude = self.tar_waypt_latitude
            msg.tar_waypt_longitude = self.tar_waypt_longitude
            msg.switch_cmd_1_8 = self.switch_cmd_1_8
            msg.switch_cmd_9_16 = self.switch_cmd_9_16
            self.pub.publish(msg)

    # ─────────────────────────── callbacks ───────────────────────────
    def sub_ugv_callback(self, msg):
        if len(msg.channels) >= 3:
            self.ugv_real_str = float(msg.channels[0].values[0])
            self.ugv_real_brk = float(msg.channels[1].values[0])
            self.ugv_real_vel = float(msg.channels[2].values[0])  # send_packet에서 사용

        if len(msg.channels) >= 4 and len(msg.channels[3].values) > 0:
            self.SYSTEM_VOLTAGE1 = float(
                msg.channels[3].values[0]
            )  # V 값 → send_packet에서 V×100 스케일
            self.ugv_real_volt = self.SYSTEM_VOLTAGE1

    def sub_gps_callback(self, msg: NavSatFix):
        if self.simulation and self.sim_ignore_gps:
            return  # 시뮬 모드에서는 실 GPS 좌표 무시
        self.UGV_LAT = msg.latitude
        self.UGV_LON = msg.longitude
        self.UGV_ALT = msg.altitude

    def sub_navpvt_callback(self, msg):
        # Ublox NavPVT → 실제 위성 수: numSV
        try:
            n = getattr(msg, "numSV", None) or getattr(msg, "num_sv", None)
            if n is not None:
                self.GPS_SAT_N = int(n) & 0xFF
        except Exception:
            pass

    def sub_nmea_callback(self, msg):
        # $GxGSV: 4번째 필드가 "총 위성 수"
        # 예) $GPGSV,<총문장수>,<문장번호>,<위성수>,...
        try:
            s = msg.sentence.strip()
            if len(s) > 6 and s[0] == "$" and s[3:6] == "GSV":
                parts = s.split(",")
                if len(parts) >= 4 and parts[3].isdigit():
                    self.GPS_SAT_N = int(parts[3]) & 0xFF
        except Exception:
            pass

    def sub_heading_callback(self, msg: QuaternionStamped):
        if self.simulation and self.sim_ignore_heading:
            return  # 시뮬 모드에서는 실 헤딩 무시
        quaternion = (
            msg.quaternion.w,
            msg.quaternion.x,
            msg.quaternion.y,
            msg.quaternion.z,
        )
        roll, pitch, yaw = euler.quat2euler(quaternion, axes="sxyz")
        self.YAW_ANGLE = self._norm180(math.degrees(yaw))
        self.ROLL_ANGLE = self._norm180(math.degrees(roll))
        self.PITCH_ANGLE = self._norm180(math.degrees(pitch))

    def sub_lp_callback(self, msg: ByteMultiArray):
        if len(msg.data) > 0:
            self.LP1_STATE = msg.data[0]
            if len(msg.data) > 1:
                self.LP2_STATE = msg.data[1]

    # ─────────────────────────── simulation integrator ───────────────────────────
    def _sim_timer_cb(self):
        # simulation==True 일 때, GMCS에서 받은 명령을 기반으로 내부 상태를 적분.
        dt = 0.1
        self._sim_integrate(dt)

    def _sim_integrate(self, dt: float):

        # Ackermann(바이시클) 모델로 내부 상태를 적분한다.
        # - op 1(스틱): accel% → v, steer_deg → δ (클램프) → yaw_rate = v/L * tan(δ)
        # - op 2(웨이포인트): 속도 명령 → v, heading error → δ = k*err(클램프)
        # - op 5/6: 정지 (GPS/헤딩 변화 없음)

        # op 5/6이면 정지: 위치/헤딩을 그대로 유지하고 리턴
        if self.operation_mode in (5, 6):
            self.GROUND_SPEED = 0
            # 시뮬 중엔 다운링크 속도도 0으로 (실 센서 있으면 위 스위치가 우선)
            if self.simulation and self.sim_downlink_use_sim_speed:
                self.ugv_real_vel = 0.0
            return

        # op 1/2만 이동
        # 1) 목표 속도 v 설정
        if self.operation_mode == 1:
            v = max(0.0, min(100.0, self.stick_accel_cmd)) / 100.0 * self.v_max_mps
        elif self.operation_mode == 2:
            unit = str(getattr(self, "waypoint_speed_unit", "kph")).lower()
            if unit == "kph":
                v_cmd = max(0.0, float(self.waypt_max_spd_cmd)) / 3.6  # kph→m/s
            else:
                v_cmd = max(0.0, float(self.waypt_max_spd_cmd))  # m/s
            v = min(self.v_max_mps, v_cmd)
        else:
            # 다른 모드는 여기서 처리 안 함(안전망)
            return

        # 2) 조향각 δ 설정 (deg)
        if self.operation_mode == 1:
            # 조이스틱 스티어 입력(deg)을 차량 조향각으로 사용(클램프)
            delta_deg = max(
                -self.delta_max_deg,
                min(self.delta_max_deg, float(self.stick_steer_cmd)),
            )
        else:  # op 2
            # 헤딩 추종: δ = k * heading_error (deg), 클램프
            heading_err = self._norm180(
                self.waypt_head_ang_cmd - self.YAW_ANGLE
            )  # [-180,180)
            delta_deg = max(
                -self.delta_max_deg,
                min(self.delta_max_deg, self.k_heading * heading_err),
            )

        # 3) 요레이트 계산 (Ackermann/bicycle)
        L = max(0.001, self.wheelbase_m)
        delta_rad = math.radians(delta_deg)
        yaw_rate = (
            0.0 if abs(delta_deg) < 1e-6 else (v / L) * math.tan(delta_rad)
        )  # [rad/s]

        # 4) 요각 적분 (deg, [-180,180) 유지)
        self.YAW_ANGLE = self._norm180(self.YAW_ANGLE + math.degrees(yaw_rate * dt))

        # 5) 위경도 적분 (지구 반경 근사) ─ 위치는 op 1/2에서만 갱신
        R = 6378137.0
        yaw_rad = math.radians(self.YAW_ANGLE)
        d_north = v * dt * math.cos(yaw_rad)
        d_east = v * dt * math.sin(yaw_rad)
        # 초기 위치가 0이면 기준점에서 시작
        if self.UGV_LAT == 0.0 and self.UGV_LON == 0.0:
            self.UGV_LAT = self.lat_0
            self.UGV_LON = self.lon_0
        self.UGV_LAT += (d_north / R) * (180.0 / math.pi)
        self.UGV_LON += (d_east / (R * math.cos(math.radians(self.UGV_LAT)))) * (
            180.0 / math.pi
        )

        # 6) 속도/전송값 업데이트
        self.GROUND_SPEED = max(0, int(v * 10.0))  # 0.1 m/s 단위
        if self.ugv_real_vel == 0.0:  # 외부 센서가 없으면 다운링크에 반영
            self.ugv_real_vel = v

        self._sim_tick += 1

    def destroy_node(self):
        if self.fd is not None and self.fd.is_open:
            self.fd.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = KimmMcsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
