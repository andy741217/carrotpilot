// Stand-alone ESCC on a red panda, see escc_canfd_core.h. Built with -DESCC only.
//
// Relay closed (the car as it left the factory) until both sides carry traffic, and again as soon as anything is wrong:
// harness gone, car asleep, a permanent fault, a watchdog reset or no power.
#ifndef BOARD_ESCC_H
#define BOARD_ESCC_H
// Without openpilot: nothing is ever held back, only the empty car slots of the ADAS unit's own 0x1EA are filled. See cluster_cars.h
#ifdef ESCC_CLUSTER_ONLY
#include "board/cluster_cars.h"
#define ESCC_CAR_BUS 0
#define ESCC_DRV_BUS 2
#define ESCC_BLOCK (-1)
static cars_state_t cars;

static int escc_cluster_route(int bus_number, CANPacket_t *msg) {
  const uint8_t len = dlc_to_len[msg->data_len_code];
  const uint32_t now = microsecond_timer_get();
  int ret = ESCC_BLOCK;
  if (bus_number == ESCC_CAR_BUS) {
    cars_ego(&cars, msg->addr, len, msg->data, now);
    ret = ESCC_DRV_BUS;
  } else if (bus_number == ESCC_DRV_BUS) {
    if ((msg->addr == 0x1EAU) && (msg->extended == 0U) && cars_fill(&cars, msg->data, len, now)) {
      const uint32_t crc = hyundai_common_canfd_compute_checksum(msg);
      msg->data[0] = (uint8_t)(crc & 0xFFU);
      msg->data[1] = (uint8_t)((crc >> 8U) & 0xFFU);
      can_set_checksum(msg);
    }
    ret = ESCC_CAR_BUS;
  } else {
    cars_radar(&cars, msg->addr, len, msg->data, now);
  }
  return ret;
}
#else
#include "board/escc_canfd_core.h"
static escc_state_t escc;
#endif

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
      #ifdef ESCC_CLUSTER_ONLY
      ret = escc_cluster_route(bus_number, msg);
      #else
      ret = escc_route(&escc, bus_number, msg->addr, dlc_to_len[msg->data_len_code], msg->data, microsecond_timer_get());
      #endif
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
      #ifdef ESCC_CLUSTER_ONLY
      cars_init(&cars);
      #else
      escc_init(&escc);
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
  led_set(LED_GREEN, escc_running);
}
#endif
