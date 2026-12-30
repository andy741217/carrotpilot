// Stand-alone ESCC on a red panda, see escc_canfd_core.h. Built with -DESCC only.
//
// Relay closed (the car as it left the factory) until both sides carry traffic, and again as soon as anything is wrong:
// harness gone, car asleep, a permanent fault, a watchdog reset or no power.
#ifndef BOARD_ESCC_H
#define BOARD_ESCC_H
#include "board/escc_canfd_core.h"

#define ESCC_START_TICKS 16U  // 2 s of traffic, 8 per second
#define ESCC_QUIET_TICKS 4U   // 0.5 s without

static escc_state_t escc;
static bool escc_running = false;
static uint32_t escc_rx_cnt[PANDA_CAN_CNT];
static uint8_t escc_good_ticks = 0U;
static uint8_t escc_quiet_ticks = 0U;

static int escc_rx(int bus_number, const CANPacket_t *msg) {
  int ret = ESCC_BLOCK;
  if ((bus_number >= 0) && (bus_number < (int)PANDA_CAN_CNT)) {
    escc_rx_cnt[bus_number] += 1U;
    if (escc_running) {
      ret = escc_route(&escc, bus_number, msg->addr, dlc_to_len[msg->data_len_code], msg->data, microsecond_timer_get());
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
      escc_init(&escc);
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

  ENTER_CRITICAL();
  escc_tick(&escc, microsecond_timer_get());
  EXIT_CRITICAL();
  led_set(LED_GREEN, escc_running);
}
#endif
