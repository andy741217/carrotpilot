// Test: HDA of the ADAS unit (DRV) on every road. The DRV shows HDA only on a freeway, which it takes from the head unit's map. sunnypilot's
// interceptor therefore calls every road a freeway on the way to the DRV (its options NAV_SEGMENT, NAV_SEGMENT_UPDATE and NAV_PROFILE). Our head unit
// has no map of this country: 0x4A3 and 0x4B4 are all zero and the rest is never sent. So nothing can be changed, all of it has to be made up here.
// No hardware access.
//
// What the DRV gets, all in ADASIS v2.3, and all of it fits together:
//   0x4A3 the road here, 0x4B4 our place on path 8, which moves on as we drive: changed on their way, 5 times a second
//   0x4B8 the map itself, 0x4B9 the road from a place on, 0x4BA a road without curves, so that the DRV has no curve to slow down for
// As recorded from cars with HDA on, the latter go out three times and then three times empty (all bits set).
// Layouts: _hyundai_reversed_ccnc_canfd.dbc in sunnypilot/opendbc f02abfaa, reverse engineered.
//
// Only while openpilot sends steering and speed itself: then those of the DRV never reach the car. Without it the car drives with the DRV's, and must
// not be told of a freeway in town.
#ifndef NAV_HIGHWAY_H
#define NAV_HIGHWAY_H
#include <stdbool.h>
#include <stdint.h>

#define NAV_PATH 8U
#define NAV_COUNTRY 276U      // ISO 3166, one with HDA for a European car
#define NAV_LIMIT 100U        // km/h
#define NAV_LIMIT_CODE 21U    // up to 100 km/h
#define NAV_LANES 3U
#define NAV_OFFSETS 8191U     // m, the place on the path starts again after it
#define NAV_PIECE 1000U       // m
#define NAV_STRAIGHT 511U     // curvature
#define NAV_STATUS 0x18DAF1E6U  // to the log: a 29 bit diagnostic address that no ECU of the car has
#define NAV_STEPS 40U         // of 125 ms: every 5 s all again

typedef struct {
  bool on;
  uint32_t closing;       // frames that still have to take the freeway back
  float way;              // m on the path
  uint32_t last_us;
  bool timed;
  uint8_t step;
  uint8_t position_count, segment_count, curve_count, map_count;
  uint8_t piece;
  uint8_t hda;            // what the DRV says: HDA_CntrlModSta of its 0x1E0
  uint8_t acc;            // ACCMode of its 0x1A0
  uint8_t cars;           // the car slots that it fills itself, a bit each
  uint8_t hda_seen;       // times that HDA came on
} nav_state_t;

static void nav_init(nav_state_t *n) {
  n->on = false;
  n->closing = 0U;
  n->way = 0.0f;
  n->last_us = 0U;
  n->timed = false;
  n->step = 0U;
  n->position_count = 0U;
  n->segment_count = 0U;
  n->curve_count = 0U;
  n->map_count = 0U;
  n->piece = 0U;
  n->hda = 0U;
  n->acc = 0U;
  n->cars = 0U;
  n->hda_seen = 0U;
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
    n->closing = 6U;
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

static void nav_segment(const nav_state_t *n, uint8_t *dat, uint32_t path, uint32_t place, bool freeway) {
  nav_fill(dat, 0U);
  nav_put(dat, 0U, 13U, place);
  nav_put(dat, 13U, 9U, path);
  nav_put(dat, 24U, 3U, freeway ? 1U : 4U);    // FuncRoadClass
  nav_put(dat, 27U, 5U, freeway ? NAV_LIMIT_CODE : 0U);
  nav_put(dat, 32U, 4U, freeway ? 1U : 3U);    // FormOfWay: freeway, or one roadway
  nav_put(dat, 36U, 4U, freeway ? NAV_LANES : 1U);
  nav_put(dat, 40U, 3U, freeway ? 4U : 0U);    // as recorded
  nav_put(dat, 43U, 2U, freeway ? 2U : 1U);    // DividedRoad
  nav_put(dat, 45U, 3U, n->segment_count);
}

// What there is to send to the DRV now, once per nav_drive(). Returns the address, 0 for nothing
static uint32_t nav_next(nav_state_t *n, uint8_t *dat) {
  uint32_t ret = 0U;
  if (!n->on) {
    if (n->closing > 0U) {
      // a common road again
      if (n->closing > 3U) {
        nav_segment(n, dat, 0U, 0U, false);
      } else {
        nav_fill(dat, 0xFFU);
      }
      n->closing--;
      if (n->closing == 3U) {
        n->segment_count = (n->segment_count + 1U) % 8U;
      }
      ret = 0x4B9U;
    }
  } else {
    // 0-5 the map, 6-11 the road here, 12-17 the road ahead, 18-23 its curves, 24-29 the road further on, 30-35 the curves there, then a pause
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
      nav_put(dat, 45U, 3U, n->map_count);
    } else if ((part == 1U) || (part == 2U) || (part == 4U)) {
      ret = 0x4B9U;
      const uint32_t ahead = (part == 1U) ? 0U : ((part == 2U) ? NAV_PIECE : (2U * NAV_PIECE));
      nav_segment(n, dat, NAV_PATH, nav_place(start + ahead), true);
    } else if ((part == 3U) || (part == 5U)) {
      ret = 0x4BAU;
      nav_fill(dat, 0U);
      nav_put(dat, 0U, 13U, nav_place(start + ((part == 3U) ? 0U : NAV_PIECE)));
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
static void nav_listen(nav_state_t *n, uint32_t addr, uint8_t len, const uint8_t *dat) {
  if ((addr == 0x1E0U) && (len == 16U)) {
    const uint8_t hda = (uint8_t)nav_get(dat, 30U, 2U);
    if ((hda != 0U) && (n->hda == 0U) && (n->hda_seen < 255U)) {
      n->hda_seen++;
    }
    n->hda = hda;
  } else if ((addr == 0x1A0U) && (len == 32U)) {
    n->acc = (uint8_t)nav_get(dat, 68U, 3U);
  } else if ((addr == 0x1EAU) && (len == 32U)) {
    static const uint8_t SHOWN[4] = {72U, 96U, 160U, 184U};
    n->cars = 0U;
    for (uint32_t i = 0U; i < 4U; i++) {
      if (nav_get(dat, SHOWN[i], 3U) != 0U) {
        n->cars |= (uint8_t)(1U << i);
      }
    }
  } else {
    // not for us
  }
}

// HDA_MODE2 of the 0x1EA that goes to the car: the lane change icon in green, for as long as the DRV has HDA on. Its own icon is held back
static bool nav_show(const nav_state_t *n, uint8_t *dat) {
  const bool ret = n->on && (n->hda != 0U) && (nav_get(dat, 32U, 3U) < 2U);
  if (ret) {
    nav_put(dat, 32U, 3U, 2U);
  }
  return ret;
}

// For the log of the C4, twice a second: 'N', on, HDA of the DRV, how often it came on, its cruise, the cars it shows itself, m on the path
static void nav_status(const nav_state_t *n, uint8_t *dat) {
  const uint32_t way = (uint32_t)n->way;
  dat[0] = (uint8_t)'N';
  dat[1] = n->on ? 1U : 0U;
  dat[2] = n->hda;
  dat[3] = n->hda_seen;
  dat[4] = n->acc;
  dat[5] = n->cars;
  dat[6] = (uint8_t)(way & 0xFFU);
  dat[7] = (uint8_t)(way >> 8U);
}
#endif
