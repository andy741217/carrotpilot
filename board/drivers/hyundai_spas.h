#ifndef BOARD_DRIVERS_HYUNDAI_SPAS_H
#define BOARD_DRIVERS_HYUNDAI_SPAS_H

// Turn signals of the EV6 with the ADAS harness, after Carrot's CanfdBlinkerKick.
//
// The parking ECU sends SPAS1 and SPAS2 on the E-CAN 50 times a second, the turn signals are commanded in SPAS2. A frame of ours with the same id
// that starts together with the stock one makes error frames up to bus-off. So a frame from the host is never sent when it comes in: it is held
// here and goes out right behind the next stock frame, when the ECU has nothing to send for 20 ms. Without a stock frame nothing is sent.

#define HYUNDAI_SPAS1 0x165U
#define HYUNDAI_SPAS2 0x16AU
#define HYUNDAI_SPAS_BUS 0U
#define HYUNDAI_SPAS_HOLD_US 50000U  // an older frame is dropped

typedef struct {
  CANPacket_t msg;
  bool pending;
  uint32_t ts;
} hyundai_spas_slot;

static hyundai_spas_slot hyundai_spas_slots[2];

// The steering wheel by SPAS1, to park: the driver does the pedals and the gear. Only at walking pace, not faster than the car's own parking turns it,
// never far from where the wheel is, and not against the driver's hands. The steering takes an angle after state 3 (standby), 4 for 60 ms, then 5.
// Ours is the parking ECU's own frame with the state and the angle changed. Seen on a 2022 EV6: it follows in D, in P it lets go after 0.24 s.
#define HYUNDAI_SPAS_WHEEL 0x125U
#define HYUNDAI_SPAS_STATE_MASK 0x1CU
#define HYUNDAI_SPAS_STANDBY 0x0CU
#define HYUNDAI_SPAS_ASK 0x10U
#define HYUNDAI_SPAS_STEER 0x14U
#define HYUNDAI_SPAS_WHEEL_US 100000U  // an older angle does not count
#define HYUNDAI_SPAS_GAP_US 70000U     // without a frame of ours for longer it has to ask again
#define HYUNDAI_SPAS_MAX_ANGLE 4500    // 0.1 deg
#define HYUNDAI_SPAS_MAX_OFF 400       // from where the wheel is. It follows 0.1 s late
#define HYUNDAI_SPAS_MAX_START 20
#define HYUNDAI_SPAS_MAX_STEP 30       // each 20 ms: 150 deg/s. The car's own parking has up to 400
#define HYUNDAI_SPAS_MAX_TORQUE 600    // of the driver. The turning itself is felt there too
#define HYUNDAI_SPAS_MAX_SPEED 1667    // mm/s, 6 km/h

typedef struct {
  int angle;       // of the wheel
  uint32_t angle_ts;
  bool angle_seen;
  int last;        // that we sent
  uint32_t last_ts;
  bool sent;
} hyundai_spas_steering;

static hyundai_spas_steering hyundai_spas_steer;

static int hyundai_spas_angle(uint8_t low, uint8_t high) {
  const int value = ((int)high << 8) | (int)low;
  return (value > 32767) ? (value - 65536) : value;
}

static bool hyundai_spas_steers(const CANPacket_t *msg) {
  return (msg->addr == HYUNDAI_SPAS1) && (msg->data[11] != 0U);
}

static bool hyundai_spas_steer_going_on(uint32_t now) {
  return hyundai_spas_steer.sent && ((now - hyundai_spas_steer.last_ts) < HYUNDAI_SPAS_GAP_US);
}

// The host is not exact in time, so some steps are longer than others. A longer one is cut, not refused: the steering lets go without our frames
static int hyundai_spas_steer_cut(int angle, uint32_t now) {
  int ret = angle;
  if (hyundai_spas_steer_going_on(now)) {
    ret = CLAMP(angle, hyundai_spas_steer.last - HYUNDAI_SPAS_MAX_STEP, hyundai_spas_steer.last + HYUNDAI_SPAS_MAX_STEP);
  }
  return ret;
}

static bool hyundai_spas_steer_allowed(const CANPacket_t *stock, const CANPacket_t *ours, int angle, uint32_t now) {
  const bool going_on = hyundai_spas_steer_going_on(now);
  const int off = ABS(angle - hyundai_spas_steer.angle);
  const bool start = (ours->data[11] == HYUNDAI_SPAS_ASK) && (off <= HYUNDAI_SPAS_MAX_START);

  return ((stock->data[11] & HYUNDAI_SPAS_STATE_MASK) == HYUNDAI_SPAS_STANDBY) &&  // the car does not park by itself
         (safety.vehicle_speed.max <= HYUNDAI_SPAS_MAX_SPEED) && !safety.controls_allowed &&
         hyundai_spas_steer.angle_seen && ((now - hyundai_spas_steer.angle_ts) < HYUNDAI_SPAS_WHEEL_US) &&
         (ABS(angle) <= HYUNDAI_SPAS_MAX_ANGLE) && (off <= HYUNDAI_SPAS_MAX_OFF) &&
         (safety.torque_driver.max < HYUNDAI_SPAS_MAX_TORQUE) && (safety.torque_driver.min > -HYUNDAI_SPAS_MAX_TORQUE) &&
         (going_on || start);
}

static bool hyundai_spas_match(const CANPacket_t *msg, uint8_t bus_number) {
  return (bus_number == HYUNDAI_SPAS_BUS) && (msg->extended == 0U) && ((msg->addr == HYUNDAI_SPAS1) || (msg->addr == HYUNDAI_SPAS2));
}

static uint32_t hyundai_spas_index(const CANPacket_t *msg) {
  return (msg->addr == HYUNDAI_SPAS1) ? 0U : 1U;
}

// checksum, counter and zeros, and in SPAS2 the turn signal: 0 off, 3 left, 4 right, in SPAS1 the steering wheel: state and angle, checked again
// when it goes out. This is no way to anything else of the parking ECU
static bool hyundai_spas_valid(const CANPacket_t *msg) {
  bool valid = GET_LEN(msg) == ((msg->addr == HYUNDAI_SPAS1) ? 24U : 32U);
  for (uint32_t i = 3U; valid && (i < GET_LEN(msg)); i++) {
    const uint8_t b = msg->data[i];
    const bool signal = (msg->addr == HYUNDAI_SPAS2) && (i == 16U) && ((b == 0x60U) || (b == 0x80U));
    const bool steer = hyundai_spas_steers(msg) && ((i == 12U) || (i == 13U) || ((i == 11U) && ((b == HYUNDAI_SPAS_ASK) || (b == HYUNDAI_SPAS_STEER))));
    valid = (b == 0U) || signal || steer;
  }
  return valid;
}

// For a frame that the safety model allowed. True: it belongs here, the caller must not send it
static bool hyundai_spas_hold(const CANPacket_t *msg, uint8_t bus_number) {
  const bool match = hyundai_spas_match(msg, bus_number);
  if (match) {
    hyundai_spas_slot *slot = &hyundai_spas_slots[hyundai_spas_index(msg)];
    const bool valid = hyundai_spas_valid(msg);
    const uint32_t now = microsecond_timer_get();
    ENTER_CRITICAL();
    if (valid) {
      slot->msg = *msg;
      slot->ts = now;
    }
    slot->pending = valid;
    EXIT_CRITICAL();
  }
  return match;
}

// For every received frame. True: send `out` on the same bus now
static bool hyundai_spas_release(const CANPacket_t *stock, CANPacket_t *out) {
  bool send = false;
  if ((stock->addr == HYUNDAI_SPAS_WHEEL) && (stock->bus == HYUNDAI_SPAS_BUS) && (stock->extended == 0U) && (GET_LEN(stock) == 16U)) {
    hyundai_spas_steer.angle = hyundai_spas_angle(stock->data[3], stock->data[4]);
    hyundai_spas_steer.angle_ts = microsecond_timer_get();
    hyundai_spas_steer.angle_seen = true;
  }
  if (hyundai_spas_match(stock, stock->bus)) {
    hyundai_spas_slot *slot = &hyundai_spas_slots[hyundai_spas_index(stock)];
    const uint32_t now = microsecond_timer_get();
    ENTER_CRITICAL();
    if (slot->pending) {
      const uint32_t checksum = ((uint32_t)stock->data[1] << 8) | stock->data[0];
      send = ((now - slot->ts) < HYUNDAI_SPAS_HOLD_US) && !safety.relay_malfunction && (GET_LEN(stock) == GET_LEN(&slot->msg)) &&
             (hyundai_common_canfd_compute_checksum(stock) == checksum);
      *out = slot->msg;
      // The steering lets go when one or two of ours are missing, so the last one stands in for a late one, until it is too old
      slot->pending = send && hyundai_spas_steers(&slot->msg);
    }
    EXIT_CRITICAL();

    const bool steers = send && hyundai_spas_steers(out);
    if (steers) {
      const int angle = hyundai_spas_steer_cut(hyundai_spas_angle(out->data[12], out->data[13]), now);
      send = hyundai_spas_steer_allowed(stock, out, angle, now);
      if (send) {
        const CANPacket_t ours = *out;
        *out = *stock;
        out->data[11] = (uint8_t)((stock->data[11] & (uint8_t)~HYUNDAI_SPAS_STATE_MASK) | ours.data[11]);
        out->data[12] = (uint8_t)((uint32_t)angle & 0xFFU);
        out->data[13] = (uint8_t)(((uint32_t)angle >> 8) & 0xFFU);
        hyundai_spas_steer.last = angle;
        hyundai_spas_steer.last_ts = now;
      }
      hyundai_spas_steer.sent = send;
    }

    if (send && (steers || (stock->addr == HYUNDAI_SPAS2))) {
      // Go on with the stock counter, so the receiver takes ours as the next frame. With a counter of its own the lamp lit only every 5 s
      out->data[2] = (uint8_t)(stock->data[2] + 1U);
      const uint32_t checksum = hyundai_common_canfd_compute_checksum(out);
      out->data[0] = (uint8_t)(checksum & 0xFFU);
      out->data[1] = (uint8_t)((checksum >> 8) & 0xFFU);
    }
    if (send) {
      out->returned = 0U;
      out->rejected = 0U;
      can_set_checksum(out);
    }
  }
  return send;
}

#endif  // BOARD_DRIVERS_HYUNDAI_SPAS_H
