// Stand-alone ESCC on a red panda, see escc_canfd_core.h. Built with -DESCC only.
//
// Relay closed (the car as it left the factory) until both sides carry traffic, and again as soon as anything is wrong:
// harness gone, car asleep, a permanent fault, a watchdog reset or no power.
#ifndef BOARD_ESCC_H
#define BOARD_ESCC_H
#include "board/cluster_cars.h"
static cars_state_t cars;

// With ESCC_CLUSTER_ONLY there is no openpilot in the car and nothing is ever held back
#ifdef ESCC_CLUSTER_ONLY
#define ESCC_CAR_BUS 0
#define ESCC_DRV_BUS 2
#define ESCC_BLOCK (-1)
#else
#include "board/escc_canfd_core.h"
static escc_state_t escc;
#ifdef ESCC_NAV
#include "board/nav_highway.h"
static nav_state_t nav;
static CANPacket_t nav_frame;  // its own of 0x4A3, for the kind of frame that ours have to be
static bool nav_frame_seen = false;
#endif
#endif

static void escc_new_checksum(CANPacket_t *msg) {
  const uint32_t crc = hyundai_common_canfd_compute_checksum(msg);
  msg->data[0] = (uint8_t)(crc & 0xFFU);
  msg->data[1] = (uint8_t)((crc >> 8U) & 0xFFU);
  can_set_checksum(msg);
}

// Which bus the frame goes to. The empty car slots of the ADAS unit's own 0x1EA are filled on the way, see cluster_cars.h
static int escc_forward(int bus_number, CANPacket_t *msg) {
  const uint8_t len = dlc_to_len[msg->data_len_code];
  const uint32_t now = microsecond_timer_get();
  #ifdef ESCC_CLUSTER_ONLY
  int ret = ESCC_BLOCK;
  if (bus_number == ESCC_CAR_BUS) {
    ret = ESCC_DRV_BUS;
  } else if (bus_number == ESCC_DRV_BUS) {
    ret = ESCC_CAR_BUS;
  } else {
    // A-CAN: listen only
  }
  #else
  int ret = ESCC_BLOCK;
  if (escc_asked(bus_number, msg->extended != 0U, msg->addr, len, msg->data)) {
    // to the one who asks, and the question goes no further
    CANPacket_t answer;
    (void)memcpy(&answer, msg, sizeof(answer));
    answer.addr = ESCC_ANSWER;
    escc_answer(answer.data);
    can_set_checksum(&answer);
    can_send(&answer, ESCC_CAR_BUS, true);
  } else {
    ret = escc_route(&escc, bus_number, msg->addr, len, msg->data, now);
  }
  #endif

  if (msg->extended != 0U) {
    // not for us
  } else if (bus_number == ESCC_CAR_BUS) {
    cars_ego(&cars, msg->addr, len, msg->data, now);
    cars_openpilot(&cars, msg->addr, len, msg->data, now);
    #ifdef ESCC_NAV
    if ((ret == ESCC_DRV_BUS) && (msg->addr == 0x4A3U) && (len == 8U)) {
      (void)memcpy(&nav_frame, msg, sizeof(nav_frame));
      nav_frame_seen = true;
    }
    nav_openpilot(&nav, msg->addr, len, msg->data, now);
    if ((ret == ESCC_DRV_BUS) && nav_cruise(&nav, msg->addr, len, msg->data, now)) {
      can_set_checksum(msg);
    }
    if ((ret == ESCC_DRV_BUS) && nav_change(&nav, msg->addr, len, msg->data)) {
      can_set_checksum(msg);
    }
    #endif
    #ifndef ESCC_CLUSTER_ONLY
    if (escc_steering_for_drv(&escc, msg->addr, len, msg->data)) {
      escc_new_checksum(msg);
    }
    #endif
  } else if (bus_number != ESCC_DRV_BUS) {
    cars_radar(&cars, msg->addr, len, msg->data, now);
    #ifdef ESCC_NAV
    CANPacket_t press;
    (void)memcpy(&press, msg, sizeof(press));
    if (nav_press(&nav, press.addr, len, press.data, now)) {
      escc_new_checksum(&press);
      can_send(&press, (uint8_t)bus_number, true);
    }
    #endif
  } else {
    bool changed = false;
    #ifdef ESCC_NAV
    nav_listen(&nav, msg->addr, len, msg->data, now);
    // before cars_fill below: the cars as the DRV sent them
    const bool own_cars = nav.on && (ret == ESCC_CAR_BUS) && (msg->addr == 0x1EAU);
    const uint32_t mirror = ((ret == ESCC_BLOCK) || own_cars) ? nav_mirror(&nav, msg->addr) : 0U;
    if (mirror != 0U) {
      CANPacket_t copy;
      (void)memcpy(&copy, msg, sizeof(copy));
      copy.addr = mirror;
      copy.extended = 1U;
      can_set_checksum(&copy);
      can_send(&copy, ESCC_CAR_BUS, true);
    }
    #endif
    if ((ret == ESCC_CAR_BUS) && (msg->addr == 0x1EAU)) {
      changed = cars_fill(&cars, msg->data, len, now);
    }
    if (changed) {
      escc_new_checksum(msg);
    }
  }
  return ret;
}

#define ESCC_START_TICKS 16U  // 2 s of traffic, 8 per second
#define ESCC_QUIET_TICKS 4U   // 0.5 s without

static bool escc_running = false;
static uint32_t escc_rx_cnt[PANDA_CAN_CNT];
static uint8_t escc_good_ticks = 0U;
static uint8_t escc_quiet_ticks = 0U;

static int escc_rx(int bus_number, CANPacket_t *msg) {
  int ret = ESCC_BLOCK;
  if ((bus_number >= 0) && (bus_number < (int)PANDA_CAN_CNT)) {
    escc_rx_cnt[bus_number] += 1U;
    if (escc_running) {
      ret = escc_forward(bus_number, msg);
    }
  }
  return ret;
}

static void escc_stop(void) {
  if (escc_running) {
    escc_running = false;
    set_safety_mode(SAFETY_SILENT, 0U);
  }
  escc_good_ticks = 0U;
  escc_quiet_ticks = 0U;
}

#ifdef ESCC_NAV
static void escc_nav_tick(void) {
  static uint8_t quarter = 0U;
  CANPacket_t out;
  ENTER_CRITICAL();
  // both steering and speed from openpilot: nothing of the DRV's reaches the car
  nav_drive(&nav, escc.active[0] && escc.active[1], cars.v_seen ? cars.v_ego : 0.0f, microsecond_timer_get());
  (void)memcpy(&out, &nav_frame, sizeof(out));
  const uint32_t addr = nav_frame_seen ? nav_next(&nav, out.data) : 0U;
  EXIT_CRITICAL();
  if (addr != 0U) {
    out.addr = addr;
    can_set_checksum(&out);
    can_send(&out, ESCC_DRV_BUS, true);
  }
  quarter = (quarter + 1U) % 4U;
  if (nav_frame_seen && (quarter == 0U)) {
    out.addr = NAV_STATUS;
    out.extended = 1U;
    nav_status(&nav, out.data);
    can_set_checksum(&out);
    can_send(&out, ESCC_CAR_BUS, true);
  }
}
#endif

// 8 Hz
static void escc_tick_8hz(void) {
  static uint32_t last_car = 0U;
  static uint32_t last_drv = 0U;
  const bool car = escc_rx_cnt[ESCC_CAR_BUS] != last_car;
  const bool drv = escc_rx_cnt[ESCC_DRV_BUS] != last_drv;
  last_car = escc_rx_cnt[ESCC_CAR_BUS];
  last_drv = escc_rx_cnt[ESCC_DRV_BUS];

  const bool usable = (harness.status != HARNESS_STATUS_NC) && ((faults & PERMANENT_FAULTS) == 0U) && !safety.relay_malfunction;
  if (!usable) {
    escc_stop();
  } else if (!escc_running) {
    escc_good_ticks = (car && drv && bus_config[ESCC_CAR_BUS].brs_enabled && bus_config[ESCC_DRV_BUS].brs_enabled) ? (escc_good_ticks + 1U) : 0U;
    if (escc_good_ticks >= ESCC_START_TICKS) {
      set_safety_mode(SAFETY_NOOUTPUT, 0U);  // the USB side can send nothing
      cars_init(&cars);
      #ifndef ESCC_CLUSTER_ONLY
      escc_init(&escc);
      #endif
      #ifdef ESCC_NAV
      nav_init(&nav);
      nav_frame_seen = false;
      #endif
      escc_quiet_ticks = 0U;
      escc_running = true;
      set_intercept_relay(true, false);
    }
  } else {
    escc_quiet_ticks = (car && drv) ? 0U : (escc_quiet_ticks + 1U);
    if (escc_quiet_ticks >= ESCC_QUIET_TICKS) {
      escc_stop();
    }
  }

  #ifndef ESCC_CLUSTER_ONLY
  ENTER_CRITICAL();
  escc_tick(&escc, microsecond_timer_get());
  EXIT_CRITICAL();
  #endif
  #ifdef ESCC_NAV
  if (escc_running) {
    escc_nav_tick();
  }
  #endif
  led_set(LED_GREEN, escc_running);
}
#endif
