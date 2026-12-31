// ESCC for Hyundai CAN-FD cars with an ADAS Driving ECU (DRV). Core decisions only, no hardware access.
//
// Wiring, as the ADAS harness has it: bus 0 = car side E-CAN, bus 2 = DRV side E-CAN, bus 1 = A-CAN (listen only, but for the LFA button of nav_highway.h).
// The DRV stays switched on. Everything it sends reaches the car, except the messages that openpilot is sending itself right now:
// those are held back, so that the car never hears two senders. When openpilot stops for any reason, the DRV gets its messages back.
// Steering and speed only come back once the DRV itself asks for nothing: its own cruise may still be on, and the car must not
// suddenly speed up or steer because openpilot is gone. Until then the car hears no steering or speed command at all.
// One bit is changed on the way to the DRV: LKA_ACTIVE of the power steering (0xEA) says whether the DRV's own request is carried out. With
// openpilot steering and the DRV not, the DRV took it for a fault after 0.14 s, and switched its emergency braking off with it.
// This firmware makes no message of its own, except for one answer when openpilot asks whether it is there. It only fills the empty car slots of the DRV's 0x1EA (cluster_cars.h). 0x160 (emergency braking), 0x1DA and 0x345 are never held back.
#ifndef ESCC_CANFD_CORE_H
#define ESCC_CANFD_CORE_H
#include <stdbool.h>
#include <stdint.h>

#define ESCC_CAR_BUS 0
#define ESCC_DRV_BUS 2
#define ESCC_BLOCK (-1)

// openpilot asks once, before it knows how to drive: is the ESCC there? A 29 bit diagnostic address that no ECU of the car has.
#define ESCC_ASK 0x18DAE5F1U
#define ESCC_ANSWER 0x18DAF1E5U
#define ESCC_ANSWER_VERSION 1U

typedef struct {
  uint32_t addr;
  uint8_t len;
  uint32_t timeout_us;  // openpilot counts as gone after this
} escc_msg_t;

static const escc_msg_t ESCC_MSGS[] = {
  {0x12AU, 16U, 60000U},    // LFA, steering, 100 Hz
  {0x1A0U, 32U, 100000U},   // SCC_CONTROL, speed, 50 Hz
  {0x1E0U, 16U, 250000U},   // LFAHDA_CLUSTER, 20 Hz
  {0x1EAU, 32U, 250000U},   // ADRV_0x1ea, cars on the cluster, 20 Hz
  {0x200U, 8U, 250000U},    // ADRV_0x200, 20 Hz
};
#define ESCC_MSG_COUNT ((int)(sizeof(ESCC_MSGS) / sizeof(ESCC_MSGS[0])))

typedef struct {
  uint32_t last_us[ESCC_MSG_COUNT];
  bool active[ESCC_MSG_COUNT];
  bool waiting[ESCC_MSG_COUNT];  // openpilot is gone, the DRV still asks for something
  bool drv_steers;               // STEER_REQ of the DRV, also while it is held back
} escc_state_t;

static void escc_init(escc_state_t *s) {
  s->drv_steers = false;
  for (int i = 0; i < ESCC_MSG_COUNT; i++) {
    s->last_us[i] = 0U;
    s->active[i] = false;
    s->waiting[i] = false;
  }
}

// little endian bits as in the DBC
static uint32_t escc_bits(const uint8_t *dat, uint8_t start, uint8_t size) {
  uint32_t ret = 0U;
  for (uint8_t i = 0U; i < size; i++) {
    const uint8_t bit = start + i;
    ret |= ((uint32_t)((dat[bit / 8U] >> (bit % 8U)) & 1U)) << i;
  }
  return ret;
}

// The DRV asks the car for nothing. Messages for the cluster are always fine.
static bool escc_drv_idle(uint32_t addr, const uint8_t *dat) {
  bool ret = true;
  if (addr == 0x12AU) {
    ret = escc_bits(dat, 52U, 1U) == 0U;    // STEER_REQ
  } else if (addr == 0x1A0U) {
    const uint32_t mode = escc_bits(dat, 68U, 3U);  // ACCMode: 0 off, 1 on, 2 driver's foot, 4 cancelled
    ret = (mode == 0U) || (mode == 4U);
  } else {
    // cluster
  }
  return ret;
}

static int escc_index(uint32_t addr) {
  int ret = -1;
  for (int i = 0; i < ESCC_MSG_COUNT; i++) {
    if (ESCC_MSGS[i].addr == addr) {
      ret = i;
    }
  }
  return ret;
}

// Regularly, at least every 10 ms, also when the bus is quiet. Keeps an old time from looking new after the timer wraps.
static void escc_tick(escc_state_t *s, uint32_t now_us) {
  for (int i = 0; i < ESCC_MSG_COUNT; i++) {
    if (s->active[i] && ((now_us - s->last_us[i]) > ESCC_MSGS[i].timeout_us)) {
      s->active[i] = false;
      s->waiting[i] = true;
    }
  }
}

// For every received frame, before forwarding. Returns the bus it goes to, or ESCC_BLOCK.
static int escc_route(escc_state_t *s, int bus, uint32_t addr, uint8_t len, const uint8_t *dat, uint32_t now_us) {
  int ret = ESCC_BLOCK;
  const int i = escc_index(addr);
  escc_tick(s, now_us);
  if (bus == ESCC_CAR_BUS) {
    if (i < 0) {
      ret = ESCC_DRV_BUS;
    } else if (len == ESCC_MSGS[i].len) {
      // Only openpilot sends these on the car side. The DRV must not hear its own messages from someone else
      s->active[i] = true;
      s->waiting[i] = false;
      s->last_us[i] = now_us;
    } else {
      // wrong length: neither counted nor passed on
    }
  } else if (bus == ESCC_DRV_BUS) {
    if ((addr == 0x12AU) && (len == 16U)) {
      s->drv_steers = !escc_drv_idle(addr, dat);
    }
    if (i < 0) {
      ret = ESCC_CAR_BUS;
    } else if (s->active[i]) {
      // openpilot is sending it
    } else if (len != ESCC_MSGS[i].len) {
      // cannot be judged
    } else {
      s->waiting[i] = s->waiting[i] && !escc_drv_idle(addr, dat);
      ret = s->waiting[i] ? ESCC_BLOCK : ESCC_CAR_BUS;
    }
  } else {
    // A-CAN: listen only
  }
  return ret;
}

static bool escc_asked(int bus, bool extended, uint32_t addr, uint8_t len, const uint8_t *dat) {
  static const uint8_t QUESTION[8] = {'K', 'S', 'D', 'V', '1', '?', 0U, 0U};
  bool ret = (bus == ESCC_CAR_BUS) && extended && (addr == ESCC_ASK) && (len == 8U);
  for (uint8_t i = 0U; ret && (i < 8U); i++) {
    ret = dat[i] == QUESTION[i];
  }
  return ret;
}

static void escc_answer(uint8_t *dat) {
  static const uint8_t ANSWER[8] = {'K', 'S', 'D', 'V', '1', '!', ESCC_ANSWER_VERSION, 0U};
  for (uint8_t i = 0U; i < 8U; i++) {
    dat[i] = ANSWER[i];
  }
}

// Power steering on its way to the DRV, while openpilot steers. True: data was changed and needs a new checksum.
static bool escc_steering_for_drv(const escc_state_t *s, uint32_t addr, uint8_t len, uint8_t *dat) {
  bool changed = false;
  if ((addr == 0xEAU) && (len == 24U) && s->active[0] && (escc_bits(dat, 48U, 1U) != (s->drv_steers ? 1U : 0U))) {
    dat[6] ^= 1U;  // LKA_ACTIVE
    changed = true;
  }
  return changed;
}
#endif
