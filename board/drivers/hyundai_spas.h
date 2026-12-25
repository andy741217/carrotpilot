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

static bool hyundai_spas_match(const CANPacket_t *msg, uint8_t bus_number) {
  return (bus_number == HYUNDAI_SPAS_BUS) && (msg->extended == 0U) && ((msg->addr == HYUNDAI_SPAS1) || (msg->addr == HYUNDAI_SPAS2));
}

static uint32_t hyundai_spas_index(const CANPacket_t *msg) {
  return (msg->addr == HYUNDAI_SPAS1) ? 0U : 1U;
}

// checksum, counter and zeros, and in SPAS2 the turn signal: 0 off, 3 left, 4 right. This is no way to anything else of the parking ECU
static bool hyundai_spas_valid(const CANPacket_t *msg) {
  bool valid = GET_LEN(msg) == ((msg->addr == HYUNDAI_SPAS1) ? 24U : 32U);
  for (uint32_t i = 3U; valid && (i < GET_LEN(msg)); i++) {
    const uint8_t b = msg->data[i];
    const bool signal = (msg->addr == HYUNDAI_SPAS2) && (i == 16U) && ((b == 0x60U) || (b == 0x80U));
    valid = (b == 0U) || signal;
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
  if (hyundai_spas_match(stock, stock->bus)) {
    hyundai_spas_slot *slot = &hyundai_spas_slots[hyundai_spas_index(stock)];
    const uint32_t now = microsecond_timer_get();
    ENTER_CRITICAL();
    if (slot->pending) {
      const uint32_t checksum = ((uint32_t)stock->data[1] << 8) | stock->data[0];
      send = ((now - slot->ts) < HYUNDAI_SPAS_HOLD_US) && !safety.relay_malfunction && (GET_LEN(stock) == GET_LEN(&slot->msg)) &&
             (hyundai_common_canfd_compute_checksum(stock) == checksum);
      *out = slot->msg;
      slot->pending = false;
    }
    EXIT_CRITICAL();

    if (send && (stock->addr == HYUNDAI_SPAS2)) {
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
