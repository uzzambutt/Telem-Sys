"""Verification and hardware/log diagnostic CLI for esp32-uav-telemetry.

Pure Python 3 standard library (no external dependencies). Always run via:
    uv run .agents/skills/esp32-uav-telemetry/scripts/telemetry_helper.py <cmd> ...

All subcommands write structured JSON to --output and print a short status line
to stdout. Errors are written to stderr with exit code 1.
"""

import argparse
import csv
import json
import math
from pathlib import Path
import sys


def write_output(data, output_file):
  """Writes structured JSON data to output_file."""
  try:
    out_path = Path(output_file)
    if out_path.parent and str(out_path.parent) not in ('', '.'):
      out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, 'w', encoding='utf-8') as f:
      json.dump(data, f, indent=2)
    print(f'Success! Report written to: {output_file}')
  except (OSError, TypeError) as e:
    print(f'Error writing output file {output_file}: {e}', file=sys.stderr)
    sys.exit(1)


# ---------------------------------------------------------------------------
# Subcommand 1: verify-imu (3D Rodrigues leveling + 360-deg Set Nose math)
# ---------------------------------------------------------------------------
def _rot_x(rad):
  c, s = math.cos(rad), math.sin(rad)
  return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def _rot_y(rad):
  c, s = math.cos(rad), math.sin(rad)
  return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def _rot_z(rad):
  c, s = math.cos(rad), math.sin(rad)
  return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _mm(a, b):
  return [
      [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
      for i in range(3)
  ]


def _mv(a, v):
  return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def _det3(m):
  return (
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
      - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
      + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
  )


def _ortho_error(m):
  max_err = 0.0
  for i in range(3):
    for j in range(3):
      dot = sum(m[k][i] * m[k][j] for k in range(3))
      target = 1.0 if i == j else 0.0
      max_err = max(max_err, abs(dot - target))
  return max_err


def _build_level_rotation(ux, uy, uz):
  if uz < -0.9995:
    return [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
  f = 1.0 / (1.0 + uz)
  return [
      [1.0 - f * ux * ux, -f * ux * uy, -ux],
      [-f * ux * uy, 1.0 - f * uy * uy, -uy],
      [ux, uy, uz],
  ]


def run_verify_imu(args):
  """Simulates mounting, level auto-zero, Set Nose, and pitch/roll maneuvers."""
  r_b2s = _mm(
      _rot_z(math.radians(args.yaw_mount)),
      _mm(
          _rot_y(math.radians(args.pitch_mount)),
          _rot_x(math.radians(args.roll_mount)),
      ),
  )

  # Step 1: Stationary level pose -> body gravity is (0, 0, +1)
  g0_s = _mv(r_b2s, [0.0, 0.0, 1.0])
  gnorm = math.sqrt(sum(x * x for x in g0_s))
  ux, uy, uz = [x / gnorm for x in g0_s]
  r_level = _build_level_rotation(ux, uy, uz)

  # Step 2: Pitch nose UP +30 deg to auto-detect nose heading (Set Nose)
  cal_pitch_rad = math.radians(30.0)
  a_nose_s = _mv(r_b2s, [math.sin(cal_pitch_rad), 0.0, math.cos(cal_pitch_rad)])
  a_leveled = _mv(r_level, a_nose_s)
  psi_rad = -math.atan2(a_leveled[1], a_leveled[0])
  psi_deg = math.degrees(psi_rad) % 360.0
  r_mount = _mm(_rot_z(psi_rad), r_level)

  # Verify zero pose after alignment
  zero_body = _mv(r_mount, g0_s)
  zero_roll = math.degrees(math.atan2(zero_body[1], zero_body[2]))
  zero_pitch = math.degrees(
      math.atan2(zero_body[0], math.hypot(zero_body[1], zero_body[2]))
  )

  # Verify requested pitch maneuver (aviation convention: +pitch = nose UP = sky)
  tp_rad = math.radians(args.test_pitch)
  a_pitch_s = _mv(r_b2s, [math.sin(tp_rad), 0.0, math.cos(tp_rad)])
  b_pitch = _mv(r_mount, a_pitch_s)
  meas_pitch = math.degrees(
      math.atan2(b_pitch[0], math.hypot(b_pitch[1], b_pitch[2]))
  )
  pitch_cross_roll = math.degrees(math.atan2(b_pitch[1], b_pitch[2]))

  # Verify requested roll maneuver (+roll = right wing DOWN)
  tr_rad = math.radians(args.test_roll)
  a_roll_s = _mv(r_b2s, [0.0, math.sin(tr_rad), math.cos(tr_rad)])
  b_roll = _mv(r_mount, a_roll_s)
  meas_roll = math.degrees(math.atan2(b_roll[1], b_roll[2]))
  roll_cross_pitch = math.degrees(
      math.atan2(b_roll[0], math.hypot(b_roll[1], b_roll[2]))
  )

  # Verify gyro pitch-up rate (-10 deg/s around body +Y left wing)
  g_body = _mv(r_mount, _mv(r_b2s, [0.0, -10.0, 0.0]))

  det = _det3(r_mount)
  ortho_err = _ortho_error(r_mount)

  passed = (
      abs(det - 1.0) < 1e-6
      and ortho_err < 1e-6
      and abs(zero_roll) < 1e-4
      and abs(zero_pitch) < 1e-4
      and abs(meas_pitch - args.test_pitch) < 1e-3
      and abs(pitch_cross_roll) < 1e-3
      and abs(meas_roll - args.test_roll) < 1e-3
      and abs(roll_cross_pitch) < 1e-3
      and abs(g_body[1] + 10.0) < 1e-3
      and abs(g_body[0]) < 1e-3
  )

  return {
      'passed': passed,
      'mounting_input_deg': {
          'roll': args.roll_mount,
          'pitch': args.pitch_mount,
          'yaw': args.yaw_mount,
      },
      'raw_gravity_sensor_frame': [round(x, 5) for x in g0_s],
      'computed_yaw_offset_deg': round(psi_deg, 3),
      'matrix_properties': {
          'determinant': round(det, 6),
          'max_orthogonality_error': ortho_err,
          'proper_right_handed': abs(det - 1.0) < 1e-6,
      },
      'zero_pose_check': {
          'body_accel_g': [round(x, 5) for x in zero_body],
          'roll_deg': round(zero_roll, 4),
          'pitch_deg': round(zero_pitch, 4),
      },
      'pitch_maneuver_check': {
          'expected_pitch_deg': args.test_pitch,
          'measured_pitch_deg': round(meas_pitch, 4),
          'cross_coupling_roll_deg': round(pitch_cross_roll, 4),
          'sky_direction_ok': (args.test_pitch >= 0) == (meas_pitch >= 0),
      },
      'roll_maneuver_check': {
          'expected_roll_deg': args.test_roll,
          'measured_roll_deg': round(meas_roll, 4),
          'cross_coupling_pitch_deg': round(roll_cross_pitch, 4),
      },
      'gyro_pitch_up_check': {
          'expected_body_gyro_dps': [0.0, -10.0, 0.0],
          'measured_body_gyro_dps': [round(x, 4) for x in g_body],
          'pitch_rate_formula': 'pitch = alpha * (pitch - gy * dt) + (1 - alpha) * atan2(ax, hypot(ay, az))',
      },
  }


# ---------------------------------------------------------------------------
# Subcommand 2: diagnose-rf (NRF24 SPI diagnostics & ESP-NOW Core checks)
# ---------------------------------------------------------------------------
def _parse_hex_byte(token):
  t = token.strip().lower()
  val = int(t, 16) if t.startswith('0x') else int(t, 16)
  if not (0 <= val <= 0xFF):
    raise ValueError(f'Byte out of range: {token}')
  return val


def run_diagnose_rf(args):
  """Diagnoses NRF24L01+ SPI register traces or ESP-NOW setup issues."""
  if args.link == 'espnow':
    core = args.esp_core_major
    notes = [
        'Lock Wi-Fi channel via esp_wifi_set_promiscuous(true) -> esp_wifi_set_channel(CH) -> esp_wifi_set_promiscuous(false) BEFORE esp_now_init().',
        'Set peerInfo.channel = 0 (use active interface channel) to prevent ESP_ERR_ESPNOW_CHAN on ESP-IDF 5.x.',
        'Never call Serial.printf() or Wire I2C inside onDataRecv (Core 0 Wi-Fi task); copy into a portMUX_TYPE-guarded struct and process in loop() on Core 1.',
        'Guard esp_now_register_recv_cb with ESP_ARDUINO_VERSION_MAJOR >= 3 (esp_now_recv_info_t* gives real rx_ctrl->rssi) vs Core 2.x (uint8_t* mac + promiscuous RSSI hook).',
        'Guard esp_now_register_send_cb with ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0) (wifi_tx_info_t* vs uint8_t* mac_addr).',
        'Both TX and RX must set identical WIFI_PROTOCOL_LR (or both standard 11B/G/N) and identical channel (e.g., Ch 6).',
    ]
    return {
        'link': 'espnow',
        'esp_core_major': core,
        'status': 'CONFIGURATION_GUIDE',
        'max_single_packet_bytes': 250,
        'recommended_settings': {
            'mode': 'WIFI_PROTOCOL_LR (Long Range)',
            'channel': 6,
            'tx_power_quarter_dbm': 80,
            'peer_mac': 'FF:FF:FF:FF:FF:FF (zero-config broadcast + magic + CRC-16)',
            'peer_info_channel': 0,
        },
        'glitch_prevention_checklist': notes,
    }

  # NRF24L01+ PA+LNA diagnosis
  triplets = []
  if args.spi_readings:
    for item in args.spi_readings.split(','):
      parts = item.strip().split(':')
      if len(parts) != 3:
        print(
            f'Invalid SPI triplet "{item}". Expected status:cfg:aw (e.g. 0x00:0x7F:0x7F).',
            file=sys.stderr,
        )
        sys.exit(1)
      try:
        triplets.append(tuple(_parse_hex_byte(p) for p in parts))
      except ValueError as e:
        print(f'Invalid hex byte in "{item}": {e}', file=sys.stderr)
        sys.exit(1)

  statuses = [t[0] for t in triplets]
  cfgs = [t[1] for t in triplets]
  aws = [t[2] for t in triplets]
  all_vals = statuses + cfgs + aws

  diagnosis = 'NO_SPI_SAMPLES_PROVIDED'
  root_causes = []
  next_steps = []

  if triplets:
    has_00 = any(v == 0x00 for v in all_vals)
    has_ff = any(v == 0xFF for v in all_vals)
    has_7f = any(v == 0x7F for v in all_vals)
    loopback_sig = all(t == (0x00, 0xFF, 0xFF) for t in triplets)
    healthy_sig = any((t[0] & 0x0E) == 0x0E and t[2] in (0x01, 0x02, 0x03) for t in triplets)

    if healthy_sig:
      diagnosis = 'SPI_HEALTHY'
      root_causes = ['NRF24L01+ SPI communication is responding with valid STATUS/SETUP_AW registers.']
      next_steps = [
          'If TX shows ack=0 / fail>0 while both radios report rf_ok=true: separate PA+LNA antennas by >= 1-2 m and start at RF24_PA_LOW to prevent LNA saturation.',
          'Verify identical RF_CHANNEL, RF_PIPE_ADDRESS, RF24_250KBPS, RF24_CRC_16, enableDynamicPayloads(), enableAckPayload(), and setRetries(5, 8) on both nodes.',
      ]
    elif loopback_sig:
      diagnosis = 'ESP32_SPI_LOOPBACK_PASS'
      root_causes = [
          'D23 (MOSI) -> D19 (MISO) loopback succeeded (0x00 echoed in status, 0xFF echoed in cfg/aw).',
          'The ESP32 board, firmware, and VSPI pins are 100% healthy; the fault is strictly in external wiring, power, or the NRF24 module itself.',
      ]
      next_steps = [
          'Remove the D23-D19 jumper and verify 3.2V-3.35V directly across NRF24 Pin 2 (VCC) and Pin 1 (GND).',
          'Swap in a known-good NRF24 module to separate a wiring fault from a DOA NRF24 chip.',
      ]
    elif has_7f or (has_00 and has_ff):
      diagnosis = 'FLOATING_MISO_OR_CROSSTALK'
      root_causes = [
          'GPIO 19 (MISO) is floating (high-Z); the NRF24 chip is not driving MISO.',
          '0x7F (01111111) is capacitive crosstalk coupled from adjacent MOSI (0x00 -> 0xFF) onto an undriven MISO wire.',
          'Common causes: CSN (GPIO 5) not reaching Pin 4, MISO (GPIO 19) disconnected/broken wire, no 3.3V power at chip, or DOA NRF24 module.',
      ]
    elif all(v == 0xFF for v in all_vals):
      diagnosis = 'SOLID_0XFF_MISO_HIGH'
      root_causes = [
          'GPIO 19 (MISO) is reading solid HIGH (3.3V) on every bit.',
          '#1 cause: MISO (GPIO 19) accidentally plugged into IRQ (Pin 8, active-low idle HIGH) right next to MISO (Pin 7), or 2x4 header mirrored/shifted.',
      ]
    elif all(v == 0x00 for v in all_vals):
      diagnosis = 'SOLID_0X00_NO_POWER_OR_LOW'
      root_causes = [
          'No 3.3V power reaching NRF24, missing common GND, CSN/SCK disconnected, MISO shorted to GND, or dead NRF24 module.',
      ]
    else:
      diagnosis = 'PARTIAL_OR_NOISY_SPI'
      root_causes = [
          'Noisy SPI signal on long jumper wires (default RF24 10 MHz clock is too fast for loose breadboard wiring) or 3.3V brownout without decoupling cap.',
      ]

    if diagnosis not in ('SPI_HEALTHY', 'ESP32_SPI_LOOPBACK_PASS'):
      if args.adapter_board:
        root_causes.insert(
            0,
            'CRITICAL ADAPTER TRAP: 8-pin NRF24 adapter boards have an AMS1117-3.3 regulator and MUST be powered from ESP32 VIN (5V), NEVER 3.3V!',
        )
      next_steps = [
          'Run 10-second ESP32 SPI loopback test: unplug NRF24, jumper D23 (MOSI) directly to D19 (MISO) — expect status=0x00, cfg=0xFF, aw=0xFF.',
          'Anchor wiring to Pin 1 (SQUARE solder pad = GND): Row1=[1:GND, 3:CE(GPIO17/TX2), 5:SCK(18), 7:MISO(19)], Row2=[2:VCC, 4:CSN(5), 6:MOSI(23), 8:IRQ(NC)].',
          'Lower RF24 SPI speed to 4 MHz: RF24 radio(NRF_CE_PIN, NRF_CSN_PIN, 4000000); and pass &SPI to radio.begin(&SPI).',
          'Verify 3.2V-3.35V across NRF24 VCC/GND with a 10uF-100uF + 0.1uF capacitor (or power 8-pin adapter from 5V/VIN).',
          'If ESP32 loopback passes and power/wiring are verified, the NRF24 module is DOA — swap in a spare NRF24 or switch both ESP32s to zero-config ESP-NOW Long Range.',
      ]

  return {
      'link': 'nrf24',
      'adapter_board_used': bool(args.adapter_board),
      'samples_analyzed': len(triplets),
      'diagnosis': diagnosis,
      'root_causes': root_causes,
      'recommended_actions': next_steps,
  }


# ---------------------------------------------------------------------------
# Subcommand 3: check-power (LiPo / AMS1117 dropout / 3.3V safety analyzer)
# ---------------------------------------------------------------------------
def run_check_power(args):
  """Evaluates supply voltage safety, AMS1117 dropout, and I2C NACK risk."""
  v = args.source_volts
  pin = args.target_pin
  chem = args.chemistry
  tx_dbm = args.tx_power_dbm

  # Component electrical thresholds
  ams1117_dropout = 1.2
  esp32_abs_max = 3.6
  mpu6050_abs_max = 3.46
  min_stable_3v3 = 3.0

  hazards = []
  warnings = []
  recommendations = []
  estimated_3v3 = v if pin == '3v3' else max(0.0, min(3.3, v - ams1117_dropout))

  if pin == '3v3':
    if v > esp32_abs_max:
      hazards.append(
          f'CRITICAL OVER-VOLTAGE: {v:.2f}V on 3V3 exceeds ESP32/BMP280/GY-271 abs-max ({esp32_abs_max}V) and MPU6050 abs-max ({mpu6050_abs_max}V). Immediate chip destruction risk!'
      )
    elif v > mpu6050_abs_max:
      hazards.append(
          f'OVER-VOLTAGE RISK: {v:.2f}V on 3V3 exceeds bare MPU6050 VDD max ({mpu6050_abs_max}V). Use a regulator or series silicon diode (~0.7V drop).'
      )
    if chem == 'lipo1s':
      warnings.append(
          'NEVER connect USB cable while a battery is wired directly to 3V3 (back-feeds onboard regulator).'
      )
      if v <= 3.45:
        hazards.append(
            f'LIPO OVER-DISCHARGE HAZARD: A 1S LiPo at {v:.2f}V is nearly empty (<5% charge). ESP32 TX spikes (~300-400 mA) will sag voltage below 3.0V, causing brownouts and permanent cell damage/puffing.'
        )
      recommendations.append(
          'Best: Use a 5V boost converter (MT3608) into VIN, or a 3.3V buck-boost / ultra-LDO (AP2112K-3.3) into 3V3.'
      )
      recommendations.append(
          'Emergency bench workaround (3.8V-4.05V 1S LiPo only): Place 1x silicon diode (1N4007, ~0.7V drop) in series to 3V3 + 100-470uF cap, with USB unplugged.'
      )
  else:  # target_pin == 'vin'
    if v < 4.5:
      hazards.append(
          f'AMS1117 BROWNOUT / I2C NACK RISK: {v:.2f}V into VIN minus ~{ams1117_dropout}V regulator dropout yields only ~{estimated_3v3:.2f}V on 3V3 (< {min_stable_3v3}V). Expect I2C TRANSACTION FAILED / NACK errors during radio TX spikes!'
      )
      recommendations.append(
          'Supply regulated 5.0V (USB power bank, 5V UBEC/buck, or MT3608 boost from 1S LiPo) into VIN.'
      )
    elif v > 12.0:
      hazards.append(
          f'OVER-VOLTAGE ON VIN: {v:.2f}V exceeds safe AMS1117 thermal/voltage limits. Use a 5V buck converter / UBEC.'
      )
    elif v > 7.5:
      warnings.append(
          f'{v:.2f}V on VIN will dissipate significant heat in the linear AMS1117 during 350 mA Wi-Fi/ESP-NOW bursts. Prefer a 5V buck/BEC for sustained flight.'
      )

  if tx_dbm >= 17.0 and estimated_3v3 < 3.15:
    warnings.append(
        f'High TX power ({tx_dbm:.1f} dBm) draws ~300-380 mA spikes on a marginal {estimated_3v3:.2f}V rail. Drop TX power to LOW/MIN (8-14 dBm) and I2C clock to 100 kHz.'
    )

  recommendations.append(
      'Place a 100uF-470uF electrolytic capacitor across power/GND to buffer ESP32 2.4 GHz transmit current bursts.'
  )

  verdict = 'UNSAFE' if hazards else ('CAUTION' if warnings else 'SAFE')
  return {
      'verdict': verdict,
      'inputs': {
          'source_volts': v,
          'target_pin': pin,
          'chemistry': chem,
          'tx_power_dbm': tx_dbm,
      },
      'estimated_3v3_rail_volts': round(estimated_3v3, 2),
      'hazards': hazards,
      'warnings': warnings,
      'recommendations': recommendations,
  }


# ---------------------------------------------------------------------------
# Subcommand 4: validate-logs (CSV & TXT flight telemetry log validator)
# ---------------------------------------------------------------------------
def run_validate_logs(args):
  """Validates generated CSV and/or TXT telemetry files for schema and data health."""
  if not args.csv and not args.txt:
    print('Error: specify at least one of --csv or --txt.', file=sys.stderr)
    sys.exit(1)
  if args.max_rows <= 0:
    print('Error: --max-rows must be > 0.', file=sys.stderr)
    sys.exit(1)

  result = {'passed': True, 'csv_report': None, 'txt_report': None, 'errors': []}

  if args.csv:
    csv_path = Path(args.csv)
    if not csv_path.is_file():
      print(f'Error: CSV file not found: {args.csv}', file=sys.stderr)
      sys.exit(1)

    row_count = 0
    bad_col_rows = 0
    non_finite_cells = 0
    seq_gaps = 0
    prev_seq = None
    truncated = False
    header = []

    with open(csv_path, 'r', encoding='utf-8', newline='') as f:
      reader = csv.reader(f)
      try:
        header = next(reader)
      except StopIteration:
        result['passed'] = False
        result['errors'].append('CSV file is completely empty.')
        header = []

      col_idx = {name: i for i, name in enumerate(header)}
      if header and len(header) != args.expected_cols:
        result['passed'] = False
        result['errors'].append(
            f'CSV header has {len(header)} columns; expected {args.expected_cols}.'
        )

      for row in reader:
        if row_count >= args.max_rows:
          truncated = True
          break
        row_count += 1
        if len(row) != args.expected_cols:
          bad_col_rows += 1
          continue
        # Check numeric columns (skip LocalTime=0 and RF_TX_PWR/RF_PA text col)
        for i, cell in enumerate(row):
          cname = header[i] if i < len(header) else ''
          if i == 0 or cname in ('RF_PA', 'RF_TX_PWR'):
            continue
          try:
            val = float(cell)
            if math.isnan(val) or math.isinf(val):
              non_finite_cells += 1
          except ValueError:
            non_finite_cells += 1

        if 'Seq' in col_idx:
          try:
            seq = int(row[col_idx['Seq']])
            if prev_seq is not None and seq > prev_seq + 1:
              seq_gaps += seq - prev_seq - 1
            prev_seq = seq
          except ValueError:
            pass

    if bad_col_rows > 0:
      result['passed'] = False
      result['errors'].append(f'{bad_col_rows} CSV rows had wrong column counts.')
    if non_finite_cells > 0:
      result['passed'] = False
      result['errors'].append(f'{non_finite_cells} CSV numeric cells were NaN/Inf/invalid.')

    result['csv_report'] = {
        'path': str(csv_path),
        'header_cols': len(header),
        'rows_checked': row_count,
        'capped_by_max_rows': truncated,
        'bad_col_rows': bad_col_rows,
        'non_finite_cells': non_finite_cells,
        'detected_seq_gaps': seq_gaps,
    }

  if args.txt:
    txt_path = Path(args.txt)
    if not txt_path.is_file():
      print(f'Error: TXT file not found: {args.txt}', file=sys.stderr)
      sys.exit(1)

    lines = txt_path.read_text(encoding='utf-8', errors='replace').splitlines()
    has_banner = any('FLIGHT LOG' in ln for ln in lines[:10])
    has_summary = any('FLIGHT LOG SUMMARY' in ln for ln in lines[-12:])
    if not has_banner:
      result['passed'] = False
      result['errors'].append('TXT file missing flight log header banner.')
    if not has_summary:
      result['errors'].append('TXT file missing closing FLIGHT LOG SUMMARY footer (recording may still be active or exited uncleanly).')

    result['txt_report'] = {
        'path': str(txt_path),
        'total_lines': len(lines),
        'has_banner': has_banner,
        'has_summary_footer': has_summary,
    }

  return result


def main():
  parser = argparse.ArgumentParser(
      description='ESP32 UAV Telemetry Verification & Glitch Diagnostic CLI'
  )
  sub = parser.add_subparsers(dest='command', required=True)

  # verify-imu
  p_imu = sub.add_parser(
      'verify-imu',
      help='Verify 3D Rodrigues leveling and 360-deg Set Nose alignment math',
  )
  p_imu.add_argument('--roll-mount', type=float, required=True, help='Simulated IMU mounting roll (deg)')
  p_imu.add_argument('--pitch-mount', type=float, required=True, help='Simulated IMU mounting pitch (deg)')
  p_imu.add_argument('--yaw-mount', type=float, required=True, help='Simulated IMU mounting yaw/side rotation (deg)')
  p_imu.add_argument('--test-pitch', type=float, required=True, help='Test aircraft pitch maneuver (deg, + = nose up)')
  p_imu.add_argument('--test-roll', type=float, required=True, help='Test aircraft roll maneuver (deg, + = right wing down)')
  p_imu.add_argument('--output', required=True, help='Output JSON report path')

  # diagnose-rf
  p_rf = sub.add_parser(
      'diagnose-rf',
      help='Diagnose NRF24L01+ SPI register traces or ESP-NOW setup issues',
  )
  p_rf.add_argument('--link', choices=['nrf24', 'espnow'], required=True, help='Wireless link type')
  p_rf.add_argument('--spi-readings', default='', help='Comma-separated status:cfg:aw hex triplets (e.g. 0x00:0x7F:0x7F,0xFF:0xFF:0xFF)')
  p_rf.add_argument('--adapter-board', action='store_true', help='Using an 8-pin NRF24 5V->3.3V socket adapter board')
  p_rf.add_argument('--esp-core-major', type=int, choices=[2, 3], default=3, help='Arduino ESP32 core major version (2 or 3)')
  p_rf.add_argument('--output', required=True, help='Output JSON report path')

  # check-power
  p_pwr = sub.add_parser(
      'check-power',
      help='Analyze battery/BEC voltage against AMS1117 dropout and 3.3V sensor limits',
  )
  p_pwr.add_argument('--source-volts', type=float, required=True, help='Supply voltage (V)')
  p_pwr.add_argument('--target-pin', choices=['vin', '3v3'], required=True, help='ESP32 input pin (vin or 3v3)')
  p_pwr.add_argument('--chemistry', choices=['lipo1s', 'lipo2s', 'lipo3s', 'usb', 'bec5v', 'aa'], required=True, help='Power source type')
  p_pwr.add_argument('--tx-power-dbm', type=float, required=True, help='Configured radio TX power (dBm)')
  p_pwr.add_argument('--output', required=True, help='Output JSON report path')

  # validate-logs
  p_log = sub.add_parser(
      'validate-logs',
      help='Validate generated CSV and TXT flight telemetry logs',
  )
  p_log.add_argument('--csv', default='', help='Path to CSV telemetry file')
  p_log.add_argument('--txt', default='', help='Path to TXT flight log file')
  p_log.add_argument('--expected-cols', type=int, required=True, help='Expected CSV column count')
  p_log.add_argument('--max-rows', type=int, required=True, help='Maximum number of CSV rows to inspect')
  p_log.add_argument('--output', required=True, help='Output JSON report path')

  args = parser.parse_args()

  if args.command == 'verify-imu':
    data = run_verify_imu(args)
  elif args.command == 'diagnose-rf':
    data = run_diagnose_rf(args)
  elif args.command == 'check-power':
    data = run_check_power(args)
  elif args.command == 'validate-logs':
    data = run_validate_logs(args)
  else:
    print(f'Unknown command: {args.command}', file=sys.stderr)
    sys.exit(1)

  write_output(data, args.output)
  if args.command in ('verify-imu', 'validate-logs') and not data.get('passed', False):
    sys.exit(1)


if __name__ == '__main__':
  main()
