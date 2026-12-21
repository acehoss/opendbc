#ifndef SAFETY_MODES_CHRYSLER_SUSW_H
#define SAFETY_MODES_CHRYSLER_SUSW_H

#include "opendbc/safety/declarations.h"

// 2023 Jeep Renegade (FCA small-wide, "SUSW").
//
// Bus layout at the panda:
//   bus 0: CAN CH, car side (EPS, ABS, ENGINE and the LKAS actuation message)
//   bus 1: private fusion bus. A separate gateway copies three raw CAN C messages onto it,
//          nothing is ever forwarded to or from this bus
//   bus 2: CAN CH, camera side
//
// Lateral control only, on top of the stock ACC: the vehicle messages openpilot sends are
// LKAS_COMMAND and the cluster's LaneSense HUD frame LKA_HUD_2 (#1899). Engagement (G3) follows
// ACC_STATUS_1.ACC_ENGAGED off the gateway bus ANDed with LaneSense on, where LaneSense is
// openpilot's own toggle as shown on the cluster: LANESENSE_DISABLED in openpilot's accepted
// LKA_HUD_2, counted only while that stream is live. The camera's LANESENSE_DISABLED is no longer
// read: the camera switches its LaneSense off by itself ~5 s into an ignored hands-off warning, and
// cannot steer while openpilot runs anyway. Independently of openpilot software, a rising edge of
// the LaneSense button (BCM, bus 0) drops controls_allowed on that frame. openpilot is the single
// LKAS_COMMAND arbiter:
// after its first accepted frame, the stock camera stays blocked while the accepted openpilot
// stream is live. Stock is forwarded only before that first frame or after the stream is silent
// for the timeout because openpilot is dead, hung, or refused. With controls disallowed, the
// lateral checks accept only torque-zero commands, so the idle stream cannot actuate. Its failure
// mode is no LKAS assist from either source, not unexpected actuation.
// LKA_HUD_2 at the cluster follows the same single-sender rule: once openpilot's own frame has
// been accepted, the camera's copy stays blocked while openpilot's stream is live, and comes back
// within CHRYSLER_SUSW_HUD_TX_TIMEOUT if openpilot stops sending it.

// Provisional: 5 frames at 100 Hz. This is the hole the EPS sees when openpilot goes silent or is
// refused before stock is forwarded again. The final value comes from the M4 parked-EPS measurement
// of how long a 0x1F6 gap the EPS tolerates (AH-148).
#define CHRYSLER_SUSW_LKAS_TX_TIMEOUT 50000U

// LKA_HUD_2 is a 4 Hz frame (camera and openpilot alike), so its stream counts as live for 1 s:
// up to three late or missing frames are tolerated, and a dead openpilot hands the cluster back to
// the camera after at most 1 s without its frame. Provisional until the cluster's tolerance of a
// gap in 0x547 is observed on the bench (#1899).
#define CHRYSLER_SUSW_HUD_TX_TIMEOUT 1000000U

// The mode's state lives in SafetyState (declarations.h), so that each of the two safety copies
// keeps its own and the copies stay comparable:
//   chrysler_susw_lanesense_disabled  LKA_HUD_2.LANESENSE_DISABLED as last accepted from openpilot
//                                     on bus 0 (#1899). Fail closed: set by init, so openpilot may
//                                     not steer until its own frame has reported LaneSense on, and
//                                     only while that stream is live (CHRYSLER_SUSW_HUD_TX_TIMEOUT).
//   chrysler_susw_lanesense_button_prev  LANESENSE_BUTTON (0x384, bus 0), for the rising-edge kill
//   chrysler_susw_lkas_tx_ts/_seen    openpilot's last accepted LKAS_COMMAND
//   chrysler_susw_hud_tx_ts/_seen     openpilot's last accepted LKA_HUD_2
//   chrysler_susw_lkas_torque_last, chrysler_susw_release_frames  the bounded release, below

// Bounded torque release after a disengage. The EPS faults on a torque cliff: every disengage it
// survived cut <= 205 counts to zero in one frame, both faults (routes 00000133 t=2622.8 and
// 00000149 t=1331.9) cut >= 279, and the stock camera never moves more than 6 counts per frame.
// So once controls_allowed drops, a non-zero command is still accepted while it is a strict decay
// of the last accepted one: same sign, at least CHRYSLER_SUSW_RELEASE_MIN_STEP smaller in
// magnitude (the stock rate, so it cannot hover), control bit set, and for at most
// CHRYSLER_SUSW_RELEASE_MAX_FRAMES frames. Zero is always accepted, as before. The controller
// releases at 60 counts per frame, 383 -> 0 in 7 frames.
#define CHRYSLER_SUSW_RELEASE_MIN_STEP 6
#define CHRYSLER_SUSW_RELEASE_MAX_FRAMES 10U

// Every checked message but CRUISE_BUTTONS puts the checksum in its last byte. CRUISE_BUTTONS
// has a trailing padding byte, so its checksum sits in byte 2 and covers bytes 0-1.
static uint32_t chrysler_susw_checksum_byte(const CANPacket_t *msg) {
  uint32_t checksum_byte = GET_LEN(msg) - 1U;
  if (msg->addr == 0x2FAU) {
    checksum_byte = 2U;
  }
  return checksum_byte;
}

static uint32_t chrysler_susw_get_checksum(const CANPacket_t *msg) {
  return (uint32_t)msg->data[chrysler_susw_checksum_byte(msg)];
}

// FCA CRC-8: poly 0x1D, init 0xFF, final xor 0xFF. Same algorithm as chrysler_compute_checksum(),
// but the covered length is per message: the checksum covers every byte in front of it.
static uint32_t chrysler_susw_compute_checksum(const CANPacket_t *msg) {
  const uint32_t len = chrysler_susw_checksum_byte(msg);
  uint8_t crc = 0xFFU;
  for (uint32_t i = 0U; i < len; i++) {
    crc = crc8_update(crc, msg->data[i], 0x1DU);
  }
  return (uint32_t)(uint8_t)(crc ^ 0xFFU);
}

static uint8_t chrysler_susw_get_counter(const CANPacket_t *msg) {
  uint8_t counter;
  if (msg->addr == 0x2FAU) {
    // Signal: CRUISE_BUTTONS.COUNTER
    counter = (uint8_t)(msg->data[1] & 0xFU);
  } else if (msg->addr == 0xFAU) {
    // Signal: ABS_3.COUNTER
    counter = (uint8_t)((msg->data[4] >> 3) & 0xFU);
  } else {
    // Signal: EPS_2.COUNTER, ENGINE_1.COUNTER, ACC_STATUS_1.COUNTER
    const uint32_t counter_byte = GET_LEN(msg) - 2U;
    counter = (uint8_t)(msg->data[counter_byte] & 0xFU);
  }
  return counter;
}

static safety_config chrysler_susw_init(uint16_t param) {
  SAFETY_UNUSED(param);

  static const CanMsg CHRYSLER_SUSW_TX_MSGS[] = {
    // LKAS_COMMAND, to the EPS on the car side. Static blocking of the camera's copy is disabled so
    // chrysler_susw_fwd_hook() can gate it on the accepted openpilot stream; relay malfunction
    // detection is unaffected, it only keys off .check_relay in the rx path.
    {0x1F6U, 0, 4, .check_relay = true, .disable_static_blocking = true},
    // LKA_HUD_2, the cluster's LaneSense icon, LaneSense state and LKA warnings (#1899). Same
    // dynamic blocking as LKAS_COMMAND. The camera is its only stock sender and sits on bus 2, so
    // the frame on bus 0 means the relay is closed, exactly like LKAS_COMMAND. The cluster is the
    // only reader; the EPS never reads it.
    {0x547U, 0, 8, .check_relay = true, .disable_static_blocking = true},
    // COMMA_HEARTBEAT, on the private fusion bus only. This is the gateway's opt-in for
    // INTERCEPT, so it has to be sendable whether or not controls are allowed, and it is not a
    // vehicle message, so there is no stock ECU to check the relay against.
    {0x5F0U, 1, 8, .check_relay = false},
  };

  static const RxCheck chrysler_susw_rx_checks[] = {
    {.msg = {{0xFAU,  0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // ABS_3
    {.msg = {{0x101U, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ABS_6
    {.msg = {{0x106U, 0, 7, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // EPS_2
    // ACCEL_PEDAL_DRIVER carries neither a counter nor a checksum, only its rate is checked
    {.msg = {{0x1F0U, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    // gatewayed from raw CAN C, checked so a dead gateway link also drops controls
    {.msg = {{0x103U, 1, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // ACC_STATUS_1
    {.msg = {{0x2FAU, 1, 4, 50U,  .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // CRUISE_BUTTONS
    // LKA_HUD_2, the camera's HUD message on the camera side. Since #1899 its content is not read
    // (G3's LaneSense half is openpilot's own LKA_HUD_2); it stays checked as camera liveness, so a
    // camera that goes quiet still drops controls. It is a 4 Hz message and safety_tick() rejects
    // any check declared below 10 Hz outright (frequency < 10U -> rx_checks_invalid), so it is
    // declared at that floor: the lag threshold is max(timestep * MAX_MISSED_MSGS, 1e6) = 1 s either
    // way, which a 250 ms message clears with 4x margin. No counter or checksum is defined for it.
    {.msg = {{0x547U, 2, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    // LANESENSE_BUTTON (BCM, car side), for the button kill. Listed because the rx hook only sees
    // whitelisted messages. 4 Hz plus on change, so declared at the 10 Hz floor like LKA_HUD_2; it
    // carries neither a counter nor a checksum (bytes 0-2 constant in every capture).
    {.msg = {{0x384U, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // set_safety_hooks() has zeroed the rest of the mode's state; LaneSense starts off (fail closed)
  safety.chrysler_susw_lanesense_disabled = true;

  return BUILD_SAFETY_CFG(chrysler_susw_rx_checks, CHRYSLER_SUSW_TX_MSGS);
}

// True while openpilot's accepted stream of one message is live: one has been accepted, and the
// last one is younger than the timeout.
static bool chrysler_susw_op_stream_live(bool seen, uint32_t last_ts, uint32_t timeout) {
  bool live = false;
  if (seen) {
    const uint32_t ts_elapsed = safety_get_ts_elapsed(safety_ts, last_ts);
    live = ts_elapsed < timeout;
  }
  return live;
}

static void chrysler_susw_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    if (msg->addr == 0x106U) {
      // Signal: EPS_2.DRIVER_TORQUE, all of byte 2 and the top 3 bits of byte 3.
      // Same sign convention as LKAS_COMMAND.STEERING_TORQUE, positive is left.
      const int torque_driver_new = from_offset((GET_BYTES_BE(msg, 2, 2) >> 5) & 0x7FFU, 1024);
      update_sample(&safety.torque_driver, torque_driver_new);
    }

    if (msg->addr == 0x101U) {
      // Signal: ABS_6.VEHICLE_SPEED, 12 bits: bit 0 of byte 0 (MSB, set above 34.8 m/s), all of
      // byte 1 and the top 3 bits of byte 2
      safety.vehicle_moving = ((msg->data[0] & 0x01U) != 0U) || (msg->data[1] != 0U) || ((msg->data[2] >> 5) != 0U);
    }

    if (msg->addr == 0xFAU) {
      // Signal: ABS_3.BRAKE_PEDAL_SWITCH
      safety.brake_pressed = GET_BIT(msg, 3U);
    }

    if (msg->addr == 0x1F0U) {
      // Signal: ACCEL_PEDAL_DRIVER.ACCEL_PEDAL_DRIVER, the low nibble of byte 0 and the top 3
      // bits of byte 1. This is the driver's own accelerator: it is exactly 0 across 2596 s of
      // settled ACC-engaged driving. ENGINE_1.THROTTLE_VIRTUAL (0xFC) is the PCM's resolved
      // demand, driver or ACC, and is nonzero on 97.5 % of ACC-engaged frames, so it must not
      // be used here.
      safety.gas_pressed = ((msg->data[0] & 0x0FU) != 0U) || ((msg->data[1] & 0xE0U) != 0U);
    }

    if (msg->addr == 0x384U) {
      // Signal: LANESENSE_BUTTON.LANESENSE_BUTTON, byte 3 bit 6, 1 while held. The button means
      // openpilot off: its rising edge drops controls on this frame, without waiting for openpilot
      // to report its toggle off. openpilot flips its toggle on the same edge, so a press while
      // engaged is off on both sides; a press while disallowed changes nothing here.
      const bool button = GET_BIT(msg, 30U);
      if (button && !safety.chrysler_susw_lanesense_button_prev) {
        exit_controls();
      }
      safety.chrysler_susw_lanesense_button_prev = button;
    }
  }

  // the stock ACC only exists on raw CAN C, which the gateway copies onto bus 1
  if ((msg->bus == 1U) && (msg->addr == 0x103U)) {
    // Signal: ACC_STATUS_1.ACC_ENGAGED
    const bool cruise_engaged = GET_BIT(msg, 21U);
    // G3 at the safety boundary: both halves have to hold. LaneSense is openpilot's own LKA_HUD_2,
    // and only while that stream is live: a dead openpilot reads as LaneSense off. pcm_cruise_check()
    // takes care of the edges, so LaneSense going off drops controls on the next 100 Hz ACC frame
    // and LaneSense coming back re-engages only on a fresh 0 -> 1 of the conjunction. That is also
    // why a button kill sticks: the conjunction stays high, so there is no new rising edge until
    // openpilot has reported LaneSense off and then on again.
    const bool lanesense_on = !safety.chrysler_susw_lanesense_disabled &&
                              chrysler_susw_op_stream_live(safety.chrysler_susw_hud_tx_seen, safety.chrysler_susw_hud_tx_ts,
                                                           CHRYSLER_SUSW_HUD_TX_TIMEOUT);
    pcm_cruise_check(cruise_engaged && lanesense_on);
  }
}

static bool chrysler_susw_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if ((bus_num == 2) && (addr == 0x1F6)) {
    // openpilot owns LKAS_COMMAND while its accepted stream is live. A refused command cannot
    // refresh ownership; stock returns after the last accepted frame reaches the timeout.
    block_msg = chrysler_susw_op_stream_live(safety.chrysler_susw_lkas_tx_seen, safety.chrysler_susw_lkas_tx_ts,
                                             CHRYSLER_SUSW_LKAS_TX_TIMEOUT);
  }

  if ((bus_num == 2) && (addr == 0x547)) {
    // and LKA_HUD_2 at the cluster, the same way: the camera's frame is back as soon as
    // openpilot's has been missing for the timeout
    block_msg = chrysler_susw_op_stream_live(safety.chrysler_susw_hud_tx_seen, safety.chrysler_susw_hud_tx_ts,
                                             CHRYSLER_SUSW_HUD_TX_TIMEOUT);
  }

  return block_msg;
}

static bool chrysler_susw_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits CHRYSLER_SUSW_STEERING_LIMITS = {
    // The stock camera's measured peak (route 000000d8, -346..+383), accepted by the EPS. The EPS's
    // own ceiling is unprobed (AH-149).
    .max_torque = 383,
    // the stock camera rate limits at exactly 6 counts per 10 ms frame in both directions. Ramping
    // up is held one count below that for lateral jerk headroom, since the torque cap and the
    // steering ratio behind it are still borrowed numbers; releasing torque keeps the full 6.
    .max_rate_up = 5,
    .max_rate_down = 6,
    // MAX_RT_INTERVAL is 250 ms and the window rolls on ts_elapsed > MAX_RT_INTERVAL, so 26 command
    // frames fit one window at 100 Hz. This has to clear the fastest legal movement in either
    // direction, 26 * max_rate_down = 156, with the ~1.2x headroom the other torque modes keep.
    // At 150 a legal ramp was blocked at frame 26 and then latched off, because the violation
    // zeroes desired_torque_last while openpilot keeps climbing.
    .max_rt_delta = 180,
    // The driver takes the torque away at allowance + max_torque/multiplier = 220 + 383/3 = 348
    // counts, inside the 247-371 (median ~310) peaks of the 43 deliberate steering inputs on the
    // 2026-10-24..26 drives (#1879) and the 360 count peak measured on route 00000123. Raised from
    // 80 because resting hands (p90 137, p99.5 208) were trimming the assist on 37.6 % of engaged
    // frames (AH-161), then from 160 to 220 because 40 min of hands-on driving on route 00000284
    // ran p90 154 / p99 220 and was still being trimmed. The worst hands-off |DRIVER_TORQUE| seen
    // in 6740 s of driving is 87, far below the allowance, so road noise cannot wind the assist
    // down on its own. The 220 matches SUSW_STEER_THRESHOLD in opendbc/car/chrysler/values.py.
    .driver_torque_allowance = 220,
    .driver_torque_multiplier = 3,
    // EPS_2.TORQUE_MOTOR is the motor's own output, ~0.23-0.25x the command plus ~0.12x the
    // driver, so |command - TORQUE_MOTOR| runs to 397 on stock camera frames. A motor limited
    // check would reject the stock envelope, so this is limited against the driver's torque.
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  if (msg->addr == 0x1F6U) {
    // Signal: LKAS_COMMAND.STEERING_TORQUE
    const int desired_torque = from_offset((GET_BYTES_BE(msg, 0, 2) >> 5) & 0x7FFU, 1024);

    // Signal: LKAS_COMMAND.LKAS_CONTROL_BIT
    const bool steer_req = GET_BIT(msg, 12U);

    // bounded release after a disengage, see CHRYSLER_SUSW_RELEASE_MIN_STEP
    bool release = false;
    if (!safety.controls_allowed && (desired_torque != 0)) {
      // same sign as the last accepted command and at least the step smaller in magnitude, which for a
      // non-zero command is 0 < desired <= last - step, or last + step <= desired < 0
      const int last = safety.chrysler_susw_lkas_torque_last;
      const bool decays = (desired_torque > 0) ? (desired_torque <= (last - CHRYSLER_SUSW_RELEASE_MIN_STEP)) :
                                                 (desired_torque >= (last + CHRYSLER_SUSW_RELEASE_MIN_STEP));
      release = decays && steer_req && (safety.chrysler_susw_release_frames < CHRYSLER_SUSW_RELEASE_MAX_FRAMES);
    }

    if (release) {
      safety.chrysler_susw_release_frames += 1U;
    } else {
      if (steer_torque_cmd_checks(desired_torque, steer_req, CHRYSLER_SUSW_STEERING_LIMITS)) {
        tx = false;
      }
    }

    if (safety.controls_allowed) {
      safety.chrysler_susw_release_frames = 0U;
    }
    if (tx) {
      safety.chrysler_susw_lkas_torque_last = desired_torque;
      safety.chrysler_susw_lkas_tx_ts = safety_ts;
      safety.chrysler_susw_lkas_tx_seen = true;
    }
  }

  if (msg->addr == 0x547U) {
    // LKA_HUD_2 is always accepted on its one allowed bus; every accepted frame refreshes
    // openpilot's ownership of it at the cluster, and its LANESENSE_DISABLED (byte 3 bit 6) is the
    // LaneSense half of G3. Accepting it whatever it says cannot grant anything by itself:
    // engagement still needs a fresh rising edge of ACC_ENGAGED && LaneSense on.
    safety.chrysler_susw_lanesense_disabled = GET_BIT(msg, 30U);
    safety.chrysler_susw_hud_tx_ts = safety_ts;
    safety.chrysler_susw_hud_tx_seen = true;
  }

  return tx;
}

const safety_hooks chrysler_susw_hooks = {
  .init = chrysler_susw_init,
  .rx = chrysler_susw_rx_hook,
  .tx = chrysler_susw_tx_hook,
  .fwd = chrysler_susw_fwd_hook,
  .get_counter = chrysler_susw_get_counter,
  .get_checksum = chrysler_susw_get_checksum,
  .compute_checksum = chrysler_susw_compute_checksum,
};

#endif  // SAFETY_MODES_CHRYSLER_SUSW_H
