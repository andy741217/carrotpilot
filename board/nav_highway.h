// Test: HDA of the ADAS unit (DRV) on every road. The DRV shows HDA only on a freeway, which it takes from the head unit's map. sunnypilot's
// interceptor therefore calls every road a freeway on the way to the DRV (its options NAV_SEGMENT, NAV_SEGMENT_UPDATE and NAV_PROFILE). Our head unit
// has no map of this country: 0x4A3 and 0x4B4 are all zero and the rest is never sent. So nothing can be changed, all of it has to be made up here.
// No hardware access.
//
// What the DRV gets, all in ADASIS v2.3, and all of it fits together:
//   0x4A3 the road here, 0x4B4 our place on path 8, which moves on as we drive: changed on their way, 5 times a second
//   0x4B8 the map itself, 0x4B9 the road from a place on, 0x4BA a road without curves, so that the DRV has no curve to slow down for
//   0x4C1 the road once more, sunnypilot's option NAV_SEGMENT_UPDATE by its name, 0x4BF where path 8 begins. Neither was ever recorded: our guess
// As recorded from cars with HDA on, the latter go out three times and then three times empty (all bits set).
// Layouts: _hyundai_reversed_ccnc_canfd.dbc in sunnypilot/opendbc f02abfaa, reverse engineered.
//
// HDA also needs the DRV's own LFA (the car's manual says so). After sunnypilot, the DRV takes the LFA button from the camera's 0x50 on the A-CAN. The
// camera's wire is not cut here, so a press is a copy of the camera's last frame right behind it, with only the button set. It ends as soon as the
// DRV shows its LFA, because the button is a toggle, and begins again when its LFA has gone off on the way.
//
// And it needs the DRV's own cruise control. openpilot goes on at any speed, the DRV only from 10 km/h on or behind a car, and then it stays off for the
// whole drive. So while openpilot drives, the DRV hears a press of the cruise button that nobody made: in the button message (0x1CF) on its way to the
// DRV, the car never hears it. Its main button is a toggle, so it is only pressed while the DRV says that its cruise is off.
//
// Only while openpilot sends steering and speed itself: then those of the DRV never reach the car. Without it the car drives with the DRV's, and must
// not be told of a freeway in town.
#ifndef NAV_HIGHWAY_H
#define NAV_HIGHWAY_H
#include <stdbool.h>
#include <stdint.h>

#define NAV_PATH 8U
#define NAV_LIMIT 100U        // km/h
#define NAV_LIMIT_CODE 21U    // up to 100 km/h
#define NAV_LANES 3U
#define NAV_OFFSETS 8191U     // m, the place on the path starts again after it
#define NAV_PIECE 1000U       // m
#define NAV_STRAIGHT 511U     // curvature
#define NAV_STATUS 0x18DAF1E6U  // to the log: a 29 bit diagnostic address that no ECU of the car has
#define NAV_LFA_ICON 47U        // bit of 0x1E0, two of them, 0: off
#define NAV_LFA_BUTTON 56U      // bit of 0x50
#define NAV_LFA_SPEED 5.6f      // m/s: openpilot sends from the start on, and presses in P would be wasted
#define NAV_LFA_FRAMES 2U       // of the camera's 100 a second, for one press
#define NAV_LFA_PAUSE 2000000U  // us between two presses, and before the first one. The DRV shows its LFA some 0.14 s after one
#define NAV_LFA_FRESH 300000U   // us, the DRV sends 0x1E0 every 50 ms
#define NAV_CRUISE_SPEED 4.2f       // m/s, 15 km/h
#define NAV_CRUISE_FRAMES 6U        // 50 a second. As many as when the driver taps the button
#define NAV_CRUISE_WAIT 1000000U    // us after the driver's own press and after openpilot went on: the DRV answers within 0.3 s
#define NAV_CRUISE_PAUSE 3000000U   // us between two presses
#define NAV_CRUISE_TRIES 3U         // each time that openpilot goes on: when it cannot, the car chimes
#define NAV_CRUISE_FRESH 200000U    // us, both send 0x1A0 every 20 ms
#define NAV_BUTTON_MASK 0xAFU       // all in byte 2 of 0x1CF: 0-2 (1 +, 2 -, 3 distance, 4 pause), 3 main, 5 the other main, 7 LFA
#define NAV_BUTTON_MAIN 0x08U
#define NAV_BUTTON_SET 0x02U
// What the DRV itself would do while openpilot drives, for the log: some of the frames that are held back, unchanged under such an address, and
// its cars as they were before we add ours
#define NAV_MIRRORS 4
static const uint32_t NAV_MIRROR[NAV_MIRRORS][3] = {  // address, our address, one in so many
  {0x12AU, 0x18DAF1E7U, 5U},   // LFA, its steering, 20 Hz
  {0x1A0U, 0x18DAF1E8U, 5U},   // SCC_CONTROL, its speed and the car ahead, 10 Hz
  {0x1E0U, 0x18DAF1E9U, 4U},   // LFAHDA_CLUSTER, 5 Hz
  {0x1EAU, 0x18DAF1EAU, 1U},   // the cars beside us and the lane, all 20 Hz
};
#define NAV_STEPS 64U         // of 125 ms: every 8 s all again

// Of 21 made-up maps tried on the EV6 HDA came on with this one: Country_OptADAS of 0x4B8, 1 as it seems: driving assistance is allowed in this
// country. It came on within 0.3 s of the change from 0.
#define NAV_COUNTRY 276U      // ISO 3166
#define NAV_OPT_ADAS 1U

typedef struct {
  bool on;
  uint32_t closing;       // frames that still have to take the freeway back
  float way;              // m on the path
  float v;                // m/s
  uint32_t last_us;
  bool timed;
  uint8_t step;
  uint8_t position_count, segment_count, curve_count, map_count, again_count, begin_count;
  uint8_t piece;
  uint8_t hda;            // what the DRV says: HDA_CntrlModSta of its 0x1E0
  uint8_t acc;            // ACCMode of its 0x1A0
  uint8_t cars;           // the car slots that it fills itself, a bit each
  uint8_t hda_seen;       // times that HDA came on
  uint8_t lfa;            // HDA_LFA_SymSta of its 0x1E0
  uint8_t lfa_option;     // LFA_OptUsmSta of the same: 0 not applied, 1 off, 2 on
  bool lfa_seen;          // its LFA was on
  bool hud_seen;
  uint32_t hud_us;
  uint8_t presses;        // as many as it takes, counted up to 15 for the log
  uint8_t press_left;     // frames of the press that is going on
  uint8_t op_acc;         // ACCMode of openpilot's 0x1A0
  bool op_seen, acc_seen;
  uint32_t op_us, acc_us;
  uint8_t cruise_tries;   // since openpilot went on
  uint8_t cruise_presses; // counted up to 255 for the log
  uint8_t cruise_left;    // frames of the press that is going on
  uint8_t cruise_button;
  uint32_t cruise_us;     // not before this
  bool press_timed;
  uint8_t mirrored[NAV_MIRRORS];
  uint32_t press_us;      // since when we wait for the next press
} nav_state_t;

static void nav_init(nav_state_t *n) {
  n->on = false;
  n->closing = 0U;
  n->way = 0.0f;
  n->v = 0.0f;
  n->last_us = 0U;
  n->timed = false;
  n->step = 0U;
  n->position_count = 0U;
  n->segment_count = 0U;
  n->curve_count = 0U;
  n->map_count = 0U;
  n->again_count = 0U;
  n->begin_count = 0U;
  n->piece = 0U;
  n->hda = 0U;
  n->acc = 0U;
  n->cars = 0U;
  n->hda_seen = 0U;
  n->lfa = 0U;
  n->lfa_option = 0U;
  n->lfa_seen = false;
  n->hud_seen = false;
  n->hud_us = 0U;
  n->presses = 0U;
  n->press_left = 0U;
  n->op_acc = 0U;
  n->op_seen = false;
  n->acc_seen = false;
  n->op_us = 0U;
  n->acc_us = 0U;
  n->cruise_tries = 0U;
  n->cruise_presses = 0U;
  n->cruise_left = 0U;
  n->cruise_button = 0U;
  n->cruise_us = 0U;
  n->press_timed = false;
  n->press_us = 0U;
  for (int i = 0; i < NAV_MIRRORS; i++) {
    n->mirrored[i] = 0U;
  }
}

static void nav_put(uint8_t *dat, uint32_t start, uint32_t size, uint32_t value) {
  for (uint32_t i = 0U; i < size; i++) {
    const uint32_t bit = start + i;
    const uint8_t mask = (uint8_t)(1U << (bit % 8U));
    if (((value >> i) & 1U) != 0U) {
      dat[bit / 8U] |= mask;
    } else {
      dat[bit / 8U] &= (uint8_t)(~mask);
    }
  }
}

static void nav_fill(uint8_t *dat, uint8_t value) {
  for (int i = 0; i < 8; i++) {
    dat[i] = value;
  }
}

static uint32_t nav_place(uint32_t way) {
  return way % NAV_OFFSETS;
}

// Regularly, 8 times a second. drives: openpilot sends steering and speed. v_ego in m/s
static void nav_drive(nav_state_t *n, bool drives, float v_ego, uint32_t now_us) {
  const float dt = (float)(now_us - n->last_us) * 1e-6f;
  if (drives && !n->on) {
    n->step = 0U;
    n->closing = 0U;
  } else if (!drives && n->on) {
    n->closing = 12U;
  } else {
    // as before
  }
  if (n->timed && drives && (dt < 1.0f) && (v_ego > 0.0f) && (v_ego < 90.0f)) {
    n->way += v_ego * dt;
    if (n->way >= (float)NAV_OFFSETS) {
      n->way -= (float)NAV_OFFSETS;
    }
  }
  n->on = drives;
  n->v = v_ego;
  n->last_us = now_us;
  n->timed = true;
}

// The head unit's own messages on their way to the DRV. True: changed. They have no checksum of their own
static bool nav_change(nav_state_t *n, uint32_t addr, uint8_t len, uint8_t *dat) {
  bool ret = false;
  if (n->on && (len == 8U)) {
    if (addr == 0x4A3U) {
      nav_fill(dat, 0U);
      nav_put(dat, 0U, 3U, 1U);                // LinkClass: freeway
      nav_put(dat, 6U, 2U, 1U);                // SpdUnit, as recorded with 100 km/h
      nav_put(dat, 8U, 8U, NAV_LIMIT);
      nav_put(dat, 16U, 11U, NAV_COUNTRY);
      nav_put(dat, 27U, 3U, 1U);               // MapSource, as our head unit says itself
      nav_put(dat, 32U, 6U, 0x3EU);            // as recorded
      ret = true;
    } else if (addr == 0x4B4U) {
      nav_fill(dat, 0U);
      nav_put(dat, 0U, 13U, nav_place((uint32_t)n->way));
      nav_put(dat, 13U, 5U, NAV_PATH);
      nav_put(dat, 18U, 3U, n->position_count);
      nav_put(dat, 30U, 6U, 1U);               // height, as recorded
      nav_put(dat, 36U, 7U, 40U);
      nav_put(dat, 43U, 3U, 1U);               // CurrFuncRoadClass
      nav_put(dat, 46U, 4U, 1U);               // CurrFormOfWay: freeway, as the segments say
      nav_put(dat, 50U, 4U, NAV_LANES);
      nav_put(dat, 54U, 5U, NAV_LIMIT_CODE);
      nav_put(dat, 59U, 5U, NAV_LIMIT_CODE);
      n->position_count = (n->position_count + 1U) % 8U;
      ret = true;
    } else {
      // nothing of the map
    }
  }
  return ret;
}

static void nav_segment(uint8_t count, uint8_t *dat, uint32_t path, uint32_t place, bool freeway, bool route) {
  nav_fill(dat, 0U);
  nav_put(dat, 0U, 13U, place);
  nav_put(dat, 13U, 9U, path);
  nav_put(dat, 22U, 2U, route ? 1U : 0U);
  nav_put(dat, 24U, 3U, freeway ? 1U : 4U);    // FuncRoadClass
  nav_put(dat, 27U, 5U, freeway ? NAV_LIMIT_CODE : 0U);
  nav_put(dat, 32U, 4U, freeway ? 1U : 3U);    // FormOfWay: freeway, or one roadway
  nav_put(dat, 36U, 4U, freeway ? NAV_LANES : 1U);
  nav_put(dat, 40U, 3U, freeway ? 4U : 0U);    // as recorded
  nav_put(dat, 43U, 2U, freeway ? 2U : 1U);    // DividedRoad
  nav_put(dat, 45U, 3U, count);
}

// What there is to send to the DRV now, once per nav_drive(). Returns the address, 0 for nothing
static uint32_t nav_next(nav_state_t *n, uint8_t *dat) {
  uint32_t ret = 0U;
  if (!n->on) {
    if (n->closing > 0U) {
      // a common road again
      const bool again = n->closing <= 6U;
      if (((n->closing - 1U) % 6U) >= 3U) {
        nav_segment(again ? n->again_count : n->segment_count, dat, 0U, 0U, false, false);
      } else {
        nav_fill(dat, 0xFFU);
      }
      n->closing--;
      if (n->closing == 6U) {
        n->segment_count = (n->segment_count + 1U) % 8U;
      } else if (n->closing == 0U) {
        n->again_count = (n->again_count + 1U) % 8U;
      } else {
        // still the same
      }
      ret = again ? 0x4C1U : 0x4B9U;
    }
  } else {
    // six steps each: the map, where the path begins, the road here and once more, the road ahead and once more, its curves, the road further on and
    // once more, the curves there, then a pause
    const uint8_t part = n->step / 6U;
    const uint8_t time = n->step % 6U;
    const uint32_t here = ((uint32_t)n->way / NAV_PIECE) * NAV_PIECE;
    if (time == 0U) {
      n->piece = (uint8_t)(here / NAV_PIECE);  // the same content three times
    }
    const uint32_t start = (uint32_t)n->piece * NAV_PIECE;
    if (part == 0U) {
      ret = 0x4B8U;
      nav_fill(dat, 0U);
      nav_put(dat, 0U, 3U, 1U);                // MapProvider, as MapSource
      nav_put(dat, 3U, 10U, NAV_COUNTRY);
      nav_put(dat, 30U, 2U, 2U);               // version 2.3
      nav_put(dat, 32U, 4U, 3U);
      nav_put(dat, 36U, 2U, 1U);               // we drive on the right
      nav_put(dat, 38U, 2U, 0U);               // km/h
      nav_put(dat, 40U, 5U, NAV_OPT_ADAS);
      nav_put(dat, 45U, 3U, n->map_count);
    } else if (part == 1U) {
      ret = 0x4BFU;
      nav_fill(dat, 0U);
      nav_put(dat, 0U, 13U, nav_place(start));
      nav_put(dat, 13U, 8U, NAV_PATH);
      nav_put(dat, 21U, 6U, NAV_PATH);
      nav_put(dat, 27U, 5U, 30U);            // RelativeProb: this way for sure
      nav_put(dat, 32U, 3U, 1U);             // FuncRoadClass
      nav_put(dat, 35U, 3U, 0U);             // CalculatedRoute: the driver has set no destination
      nav_put(dat, 48U, 4U, 1U);             // FormOfWay
      nav_put(dat, 52U, 4U, NAV_LANES);
      nav_put(dat, 56U, 3U, n->begin_count);
      nav_put(dat, 59U, 5U, 1U);             // LastStubAtOffset
    } else if ((part == 2U) || (part == 4U) || (part == 7U)) {
      ret = 0x4B9U;
      const uint32_t ahead = (part == 2U) ? 0U : ((part == 4U) ? NAV_PIECE : (2U * NAV_PIECE));
      nav_segment(n->segment_count, dat, NAV_PATH, nav_place(start + ahead), true, false);
    } else if ((part == 3U) || (part == 5U) || (part == 8U)) {
      ret = 0x4C1U;
      const uint32_t ahead = (part == 3U) ? 0U : ((part == 5U) ? NAV_PIECE : (2U * NAV_PIECE));
      nav_segment(n->again_count, dat, NAV_PATH, nav_place(start + ahead), true, false);
    } else if ((part == 6U) || (part == 9U)) {
      ret = 0x4BAU;
      nav_fill(dat, 0U);
      nav_put(dat, 0U, 13U, nav_place(start + ((part == 6U) ? 0U : NAV_PIECE)));
      nav_put(dat, 13U, 10U, NAV_PATH);
      nav_put(dat, 23U, 10U, NAV_PIECE);       // Distance to the second value
      nav_put(dat, 33U, 10U, NAV_STRAIGHT);
      nav_put(dat, 43U, 10U, NAV_STRAIGHT);
      nav_put(dat, 53U, 5U, 1U);               // ProfileType: curvature
      nav_put(dat, 58U, 3U, n->curve_count);
      nav_put(dat, 61U, 3U, 3U);               // as recorded
    } else {
      // pause
    }
    if ((ret != 0U) && (time >= 3U)) {
      nav_fill(dat, 0xFFU);
    }
    if (time == 5U) {
      if (ret == 0x4B8U) {
        n->map_count = (n->map_count + 1U) % 8U;
      } else if (ret == 0x4B9U) {
        n->segment_count = (n->segment_count + 1U) % 8U;
      } else if (ret == 0x4BAU) {
        n->curve_count = (n->curve_count + 1U) % 8U;
      } else if (ret == 0x4C1U) {
        n->again_count = (n->again_count + 1U) % 8U;
      } else if (ret == 0x4BFU) {
        n->begin_count = (n->begin_count + 1U) % 8U;
      } else {
        // pause
      }
    }
    n->step = (n->step + 1U) % NAV_STEPS;
  }
  return ret;
}

static uint32_t nav_get(const uint8_t *dat, uint32_t start, uint32_t size) {
  uint32_t ret = 0U;
  for (uint32_t i = 0U; i < size; i++) {
    ret |= ((uint32_t)((dat[(start + i) / 8U] >> ((start + i) % 8U)) & 1U)) << i;
  }
  return ret;
}

// What the DRV itself says, also while it is held back
static void nav_listen(nav_state_t *n, uint32_t addr, uint8_t len, const uint8_t *dat, uint32_t now_us) {
  if ((addr == 0x1E0U) && (len == 16U)) {
    const uint8_t hda = (uint8_t)nav_get(dat, 30U, 2U);
    if ((hda != 0U) && (n->hda == 0U) && (n->hda_seen < 255U)) {
      n->hda_seen++;
    }
    n->hda = hda;
    n->lfa = (uint8_t)nav_get(dat, NAV_LFA_ICON, 2U);
    n->lfa_option = (uint8_t)nav_get(dat, 27U, 3U);
    n->lfa_seen = n->lfa_seen || (n->lfa != 0U);
    n->hud_seen = true;
    n->hud_us = now_us;
  } else if ((addr == 0x1A0U) && (len == 32U)) {
    n->acc = (uint8_t)nav_get(dat, 68U, 3U);
    n->acc_seen = true;
    n->acc_us = now_us;
  } else if ((addr == 0x1EAU) && (len == 32U)) {
    static const uint8_t SHOWN[4][3] = {{72U, 46U, 11U}, {96U, 75U, 11U}, {160U, 139U, 8U}, {184U, 163U, 8U}};  // and the distance: start, size
    n->cars = 0U;
    for (uint32_t i = 0U; i < 4U; i++) {
      if ((nav_get(dat, SHOWN[i][0], 3U) != 0U) && (nav_get(dat, SHOWN[i][1], SHOWN[i][2]) != 0U)) {
        n->cars |= (uint8_t)(1U << i);
      }
    }
  } else {
    // not for us
  }
}

// For every frame of the DRV: the address under which it goes to the log, 0 for not at all
static uint32_t nav_mirror(nav_state_t *n, uint32_t addr) {
  uint32_t ret = 0U;
  for (int i = 0; i < NAV_MIRRORS; i++) {
    if (addr == NAV_MIRROR[i][0]) {
      n->mirrored[i]++;
      if (n->mirrored[i] >= NAV_MIRROR[i][2]) {
        n->mirrored[i] = 0U;
        ret = NAV_MIRROR[i][1];
      }
    }
  }
  return ret;
}

// For every frame of the A-CAN. True: dat, the camera's 0x50, is now a press of the LFA button to send right behind it, without a checksum yet
static bool nav_press(nav_state_t *n, uint32_t addr, uint8_t len, uint8_t *dat, uint32_t now_us) {
  bool ret = false;
  if ((addr == 0x50U) && (len == 16U)) {
    const bool may = n->on && (n->v > NAV_LFA_SPEED) && (n->lfa == 0U) && n->hud_seen && ((now_us - n->hud_us) < NAV_LFA_FRESH);
    // the camera asks for no steering: torque 0 is 1024
    const bool idle = (nav_get(dat, 52U, 1U) == 0U) && (nav_get(dat, 41U, 11U) == 1024U);
    const bool driver = nav_get(dat, NAV_LFA_BUTTON, 1U) != 0U;
    if (!may || !idle || driver || !n->press_timed) {
      // wait from here on. Also after the driver's own press: the DRV has to answer it first
      n->press_timed = may;
      n->press_us = now_us;
      n->press_left = 0U;
    } else {
      if ((n->press_left == 0U) && ((now_us - n->press_us) >= NAV_LFA_PAUSE)) {
        n->press_left = NAV_LFA_FRAMES;
        n->presses = (n->presses < 15U) ? (uint8_t)(n->presses + 1U) : 15U;
        n->press_us = now_us;
      }
      if (n->press_left > 0U) {
        n->press_left--;
        dat[2] = (uint8_t)(dat[2] + 1U);  // the next counter
        nav_put(dat, NAV_LFA_BUTTON, 1U, 1U);
        ret = true;
      }
    }
  }
  return ret;
}

// openpilot's own SCC_CONTROL, on the car's side
static void nav_openpilot(nav_state_t *n, uint32_t addr, uint8_t len, const uint8_t *dat, uint32_t now_us) {
  if ((addr == 0x1A0U) && (len == 32U)) {
    n->op_acc = (uint8_t)nav_get(dat, 68U, 3U);
    n->op_seen = true;
    n->op_us = now_us;
  }
}

// CRC-8 of 0x1CF, fitted on 75 different frames of the EV6
static uint8_t nav_button_checksum(const uint8_t *dat) {
  uint32_t crc = 0U;
  for (uint32_t i = 1U; i < 8U; i++) {
    crc ^= dat[i];
    for (uint32_t bit = 0U; bit < 8U; bit++) {
      crc = ((crc & 0x80U) != 0U) ? (((crc << 1U) ^ 0x1DU) & 0xFFU) : (crc << 1U);
    }
  }
  return (uint8_t)(crc ^ 0x97U);
}

// A frame of the other bus can come in between, and so be a bit newer than now_us
static bool nav_fresh(uint32_t last_us, uint32_t now_us) {
  return (int32_t)(now_us - last_us) < (int32_t)NAV_CRUISE_FRESH;
}

// For every frame on its way to the DRV. True: the buttons in dat were changed, the checksum in it is right again
static bool nav_cruise(nav_state_t *n, uint32_t addr, uint8_t len, uint8_t *dat, uint32_t now_us) {
  bool ret = false;
  if ((addr == 0x1CFU) && (len == 8U)) {
    const bool drives = n->on && n->op_seen && nav_fresh(n->op_us, now_us) && ((n->op_acc == 1U) || (n->op_acc == 2U));
    const bool off = n->acc_seen && nav_fresh(n->acc_us, now_us) && ((n->acc == 0U) || (n->acc == 4U));
    const bool driver = (dat[2] & NAV_BUTTON_MASK) != 0U;
    if (!drives) {
      n->cruise_tries = 0U;
    }
    if (!drives || driver) {
      // the driver's own press goes to the DRV as it is, and it has to answer that one first
      n->cruise_left = 0U;
      n->cruise_us = now_us + NAV_CRUISE_WAIT;
    } else if (!off || (n->v < NAV_CRUISE_SPEED)) {
      n->cruise_left = 0U;
    } else if (n->cruise_left == 0U) {
      if (((int32_t)(now_us - n->cruise_us) >= 0) && (n->cruise_tries < NAV_CRUISE_TRIES)) {
        n->cruise_tries++;
        n->cruise_presses = (n->cruise_presses < 255U) ? (uint8_t)(n->cruise_presses + 1U) : 255U;
        n->cruise_left = NAV_CRUISE_FRAMES;
        // on standby (4) the main button would switch it off
        n->cruise_button = (n->acc == 0U) ? NAV_BUTTON_MAIN : NAV_BUTTON_SET;
        n->cruise_us = now_us + NAV_CRUISE_PAUSE;
      }
    } else {
      // a press goes on
    }
    if (n->cruise_left > 0U) {
      n->cruise_left--;
      dat[2] |= n->cruise_button;
      dat[0] = nav_button_checksum(dat);
      ret = true;
    }
  }
  return ret;
}

// For the log of the C4, twice a second: 'N', on (bit 0) and of the DRV its LFA (1-2), its LFA option (3-5) and whether its LFA ever was on (6),
// HDA of the DRV, how often it came on, its cruise (0-2) and our presses of the LFA button (4-7, 15: or more), the cars it
// shows itself (0-3), and our presses of its cruise button
static void nav_status(const nav_state_t *n, uint8_t *dat) {
  dat[0] = (uint8_t)'N';
  dat[1] = (uint8_t)((n->on ? 1U : 0U) | (uint32_t)(n->lfa << 1U) | (uint32_t)(n->lfa_option << 3U) | (n->lfa_seen ? 0x40U : 0U));
  dat[2] = n->hda;
  dat[3] = n->hda_seen;
  dat[4] = (uint8_t)(n->acc | (uint32_t)(n->presses << 4U));
  dat[5] = n->cars;
  dat[6] = n->cruise_presses;
  dat[7] = 0U;
}
#endif
