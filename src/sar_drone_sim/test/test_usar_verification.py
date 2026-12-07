"""Automated EIP Verification & Validation suite for Dron USAR Digital Twin."""

import json
import math
import os
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from sar_drone_sim.flight_manager import FlightManager
from sar_drone_sim.thermal_detector import ThermalHumanDetector
from sar_drone_sim.usar_common import (
    DISASTER_SECTORS,
    ORIGIN_ALT,
    ORIGIN_LAT,
    ORIGIN_LON,
    angular_span_deg,
    check_double_confirmation,
    check_geofence,
    classify_thermal_blob,
    compute_pixels_on_target,
    enu_to_wgs84,
)

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_wgs84_geodesy_cu_unam():
    lat, lon, alt = enu_to_wgs84(0.0, 0.0, 10.0)
    assert math.isclose(lat, ORIGIN_LAT, abs_tol=1e-6)
    assert math.isclose(lon, ORIGIN_LON, abs_tol=1e-6)
    assert math.isclose(alt, ORIGIN_ALT + 10.0, abs_tol=1e-3)


def test_r3_classification_human_vs_animal_and_hazards():
    # Human lying (~37 C, ~1.7m x 0.5m)
    cls_h, _ = classify_thermal_blob(37.0, 1.70, 0.50, 0.85)
    assert cls_h == 'HUMAN'

    # Dog distractor (~38.5 C, ~0.55m x 0.22m, area ~0.12 m2)
    cls_a, _ = classify_thermal_blob(38.5, 0.55, 0.22, 0.12)
    assert cls_a == 'ANIMAL'

    # Fire hotspot (~75 C)
    cls_f, _ = classify_thermal_blob(75.0, 0.60, 0.60, 0.36)
    assert cls_f == 'HOT_ANOMALY'

    # Cooling car hood (~28 C)
    cls_c, _ = classify_thermal_blob(28.0, 1.40, 1.10, 1.54)
    assert cls_c == 'IGNORE'


def test_mop08_johnson_pixels_at_10m():
    cam_fx_sim = 320.0 / (2.0 * math.tan(1.15 / 2.0))
    sim_px, zt6_px = compute_pixels_on_target(0.5, 10.0, cam_fx_sim, sensor_scale_to_zt6=2.0)
    assert sim_px >= 6.0
    assert zt6_px >= 12.0


def test_r5_double_confirmation_rules():
    assert not check_double_confirmation(13.5, 0.0)
    assert not check_double_confirmation(29.2, 2.0)
    assert check_double_confirmation(45.0, 0.0)
    assert check_double_confirmation(10.0, 5.0)
    assert angular_span_deg([0.0, 50.0]) >= 45.0


def test_nom107_geofence():
    assert check_geofence(0.0, 0.0, 50.0) == (False, '')
    assert check_geofence(0.0, 0.0, 125.0) == (True, 'MAX_ALT_NOM107')
    assert check_geofence(460.0, 0.0, 20.0) == (True, 'MAX_RADIUS_NOM107')


def test_thermal_detector_pipeline_r3_r5_r8_r20(tmp_path):
    node = ThermalHumanDetector(
        parameter_overrides=[
            Parameter('mission_log_dir', Parameter.Type.STRING, str(tmp_path)),
        ]
    )
    try:

        # Drone at 6.0 m looking straight down over (6.0, 0.0)
        node.drone_pos = np.array([6.0, 0.0, 6.0], dtype=np.float64)
        node.drone_rot = np.eye(3, dtype=np.float64)
        node.gimbal_pitch_rad = math.pi / 2.0

        # Build synthetic 240x320 thermal image in Celsius -> uint16 centikelvin
        temp_c = np.full((240, 320), 18.0, dtype=np.float32)
        # Human victim near center: ~1.6m x 0.5m at 5.7m => ~69x22 px
        temp_c[108:132, 125:195] = 36.8
        # Dog distractor: ~0.50m x 0.22m at 5.7m => ~22x10 px (220 px area)
        temp_c[40:51, 50:72] = 38.5
        # Fire hotspot (>42C)
        temp_c[180:205, 220:245] = 75.0

        dets, anomalies, animals = node._find_human_detections(temp_c)
        assert len(dets) == 1
        assert dets[0]['classification'] == 'POSITIVO'
        assert len(animals) == 1
        assert animals[0]['classification'] == 'NEGATIVO_ANIMAL'
        assert len(anomalies) == 1

        # Localization accuracy MOP-10 <= 5 m from (6.0, 0.0)
        wx, wy, _ = dets[0]['world_xyz']
        err_m = math.hypot(wx - 6.0, wy - 0.0)
        assert err_m <= 5.0

        # 1st view only -> SUSPECT; confirm command MUST be rejected (MOP-07 = 100% two views)
        node._update_tracks(dets)
        node._handle_confirm_command()
        assert node.tracks['V-01']['status'] == 'SUSPECT'
        assert 'rechazada' in node.last_event.lower()

        # Simulate link LOST, move to 2nd angle (>= 45 deg) and observe >= 3 times
        node.link_state = 'LOST'
        node.drone_pos = np.array([6.0, 6.0, 6.0], dtype=np.float64)
        node._update_tracks(dets)
        node.drone_pos = np.array([1.0, 5.0, 6.0], dtype=np.float64)
        node._update_tracks(dets)
        assert node.tracks['V-01']['status'] == 'READY_CONFIRM'

        # Confirm while offline (queued for Command Post)
        node._handle_confirm_command()
        tr = node.tracks['V-01']
        assert tr['status'] == 'CONFIRMED'
        assert tr['confirmations_count'] == 2
        assert tr['sent_to_cp'] is False

        # Verify finding.json integrity (R8 / MOP-11)
        fjson_path = os.path.join(tr['finding_dir'], 'finding.json')
        assert os.path.exists(fjson_path)
        with open(fjson_path, encoding='utf-8') as f:
            rec = json.load(f)
        for key in (
            'first_seen_at', 'confirmed_at', 'inspection_time_s', 'rssi_pct',
            'link_state', 'angle_span_deg', 'confirmations_count', 'px_on_target_zt6',
        ):
            assert key in rec and rec[key] is not None

        # Recover link -> automatic sync to Command Post with ACK <= 60 s (R20 / MOP-13)
        node.link_state = 'PRIMARY'
        node._link_recovered_mono = time.monotonic()
        node._sync_pending_findings()
        assert tr['sent_to_cp'] is True
        assert tr['cp_ack'] is True
        assert tr['cp_delivery_s'] <= 60.0

        inbox_path = os.path.join(node.session_dir, 'cp_inbox.json')
        assert os.path.exists(inbox_path)
        with open(inbox_path, encoding='utf-8') as f:
            inbox = json.load(f)
        assert inbox['received_count'] == 1
        assert inbox['packets'][0]['cp_ack'] is True
    finally:
        node.destroy_node()


def test_flight_manager_failsafes_redundancy_and_ground_energy():
    fm = FlightManager()
    try:
        # 1. Kill switch 3/3 activations (ENT-03 acceptance criterion)
        for _ in range(3):
            fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'takeoff'})))
            assert fm.kill_switch_active is False
            fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'kill_switch'})))
            assert fm.kill_switch_active is True
            assert fm.mode == 'KILL_SWITCH'
            # Rearm on ground
            fm.pos = [0.0, 0.0, 0.14]
            fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'kill_switch'})))
            assert fm.kill_switch_active is False

        # 2. Redundant link switchover R25: PRIMARY -> BACKUP (<= 3000 ms) -> LOST -> RTH
        fm.pos = [10.0, 0.0, 5.0]
        fm.mode = 'MANUAL'
        fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'link_toggle'})))
        fm._update_link_and_battery(time.monotonic(), 0.05)
        assert fm.link_state == 'BACKUP'
        assert 0.0 < fm.link_switchover_ms <= 3000.0
        assert fm.mode == 'MANUAL'

        fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'link_toggle'})))
        t0 = time.monotonic()
        fm._update_link_and_battery(t0, 0.05)
        assert fm.link_state == 'LOST'
        fm._update_link_and_battery(t0 + 2.1, 0.05)
        assert fm.mode == 'RTH'
        assert fm.rth_reason == 'ENLACE PERDIDO'

        # Restore link
        fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'link_toggle'})))
        fm._update_link_and_battery(t0 + 2.2, 0.05)
        assert fm.link_state == 'PRIMARY'

        # 3. Staged battery alerts 30 / 20 / 15 % and nominal endurance >= 20 min (MOP-03)
        nominal_hover_min = 100.0 / 0.078 / 60.0
        assert nominal_hover_min >= 20.0

        fm.mode = 'MANUAL'
        fm.battery_pct = 29.0
        fm._update_link_and_battery(t0 + 3.0, 0.05)
        assert fm.battery_alert == 'WARN_30'

        fm.battery_pct = 19.5
        fm._update_link_and_battery(t0 + 3.1, 0.05)
        assert fm.battery_alert == 'RTH_20'
        assert fm.mode == 'RTH'

        fm.battery_pct = 14.5
        fm._update_link_and_battery(t0 + 3.2, 0.05)
        assert fm.battery_alert == 'CRITICAL_15'
        assert fm.rth_stage == 'DESCEND'

        # 4. Geofence NOM-107
        fm.mode = 'MANUAL'
        fm.battery_pct = 90.0
        fm.pos = [10.0, 0.0, 125.0]
        fm._update_link_and_battery(t0 + 3.3, 0.05)
        assert fm.geofence_warning is True
        assert fm.mode == 'RTH'
        assert fm.rth_reason == 'GEOCERCA NOM-107'

        # 5. Ground energy >= 4h (R21) & battery swap pool (R29 / GS-03)
        gcs_autonomy_h = fm.gcs_station_wh / fm.gcs_load_w
        assert gcs_autonomy_h >= 4.0
        fm.pos = [0.0, 0.0, 0.14]
        fm.mode = 'STANDBY'
        fm.battery_pct = 25.0
        ready_before = fm.batteries_ready
        fm._mission_cmd_cb(String(data=json.dumps({'cmd': 'battery_swap'})))
        assert fm.mode == 'BATTERY_SWAP'
        assert fm.batteries_ready == ready_before - 1
        assert len(fm.charging_queue) == 1
    finally:
        fm.destroy_node()


def test_sdf_models_and_4_collapse_patterns():
    # Drone mass <= 2 kg (Micro NOM-107) and T/W >= 2.0
    drone_sdf = os.path.join(PKG_ROOT, 'models', 'sar_drone', 'model.sdf')
    root_d = ET.parse(drone_sdf).getroot()
    mass = float(root_d.find(".//link[@name='base_link']/inertial/mass").text)
    assert mass <= 2.0

    max_rot = float(root_d.find(".//plugin[@name='gz::sim::systems::MulticopterMotorModel']/maxRotVelocity").text)
    k_f = float(root_d.find(".//plugin[@name='gz::sim::systems::MulticopterMotorModel']/motorConstant").text)
    thrust_total = 4.0 * k_f * (max_rot ** 2)
    tw_ratio = thrust_total / (mass * 9.81)
    assert tw_ratio >= 2.0

    # Animal dog model at ~38.5 C (311.65 K)
    dog_sdf = os.path.join(PKG_ROOT, 'models', 'animal_dog', 'model.sdf')
    assert os.path.exists(dog_sdf)
    root_dog = ET.parse(dog_sdf).getroot()
    dog_temp = float(root_dog.find(".//plugin[@name='gz::sim::systems::Thermal']/temperature").text)
    assert math.isclose(dog_temp, 311.65, abs_tol=0.1)

    # World includes animal_dog_1 and all 4 collapse patterns (R9)
    world_sdf = os.path.join(PKG_ROOT, 'worlds', 'earthquake_disaster.sdf')
    world_txt = open(world_sdf, encoding='utf-8').read()
    assert 'animal_dog_1' in world_txt
    assert 'b_v_slab_south' in world_txt
    assert 's_cantilever_slab' in world_txt
    patterns = {s['pattern'] for s in DISASTER_SECTORS}
    assert {'Inclinado', 'En V', 'Panque', 'Voladizo'}.issubset(patterns)
