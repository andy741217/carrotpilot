// Cars in the next lanes for the instrument cluster of the EV6, from the corner radars, the front radar and the camera on the A-CAN. No hardware access.
//
// The ADAS unit leaves the four car slots of 0x1EA empty. We hear the radars ourselves, follow every object, keep those that have been
// seen driving, and write the nearest one of each quarter into the ADAS unit's own message on its way to the car. Its rate, counter and all
// other fields stay. Display only: nothing in here steers, brakes or accelerates.
//
// While openpilot drives we also hear what it tells the car, and add what it used to write into 0x1EA itself: the bend of our lane, the grey
// lane change icon, and no second icon for a car that it already shows as the one ahead.
//
// Axes: x ahead of our front bumper, y to the left, m and m/s, speeds relative to us. Times are us and may wrap.
#ifndef CLUSTER_CARS_H
#define CLUSTER_CARS_H
#include <stdbool.h>
#include <stdint.h>

// 0x279-0x287, 0x241-0x24F: corner radars, all around us, center of a car. 0x210-0x21F, two each: front radar, its rear bumper.
// 0x180-0x184, two each: the car's camera, its rear bumper. In this order: the first one that has a car says where it is
#define CARS_ALL_SLOTS 72
#define CARS_BANK_SIZE 15
#define CARS_FRONT_FIRST 30
#define CARS_AHEAD_FIRST 62
#define CARS_TRACKS 24
#define CARS_FRESH_US 200000U
#define CARS_EGO_FRESH_US 500000U

#define CARS_HALF_LENGTH 2.1f
#define CARS_LATERAL_OFFSET 0.3f
#define CARS_MIN_Y 1.4f
#define CARS_MAX_Y 6.3f
#define CARS_MAX_Y_BESIDE 4.8f  // within CARS_BESIDE there is no second lane, only walls and rails that move along with us
#define CARS_BESIDE 10.0f
#define CARS_MAX_FRONT 60.0f
#define CARS_MAX_REAR 25.5f
#define CARS_MOVING 1.5f       // m/s over ground
#define CARS_WAY 5.0f          // m driven in one go before a target counts as a car, parked ones seem to move by up to about 3 m
#define CARS_DRIVES 3         // reports in a row in which the radar or the camera itself says that it drives our way: no need to wait for CARS_WAY
#define CARS_DRIVES_SPEED 2.0f  // m/s over ground, by our own reckoning
#define CARS_STANDING 2.0f     // s that a car stands while we drive until it counts as parked
#define CARS_DRIVING 3.0f
#define CARS_STEER_TO_CURVE 0.000376155f  // 1/m per degree of steering wheel: steer ratio 16, wheelbase 2.9 m
#define CARS_HOLD 0.3f         // s without a measurement
#define CARS_HOLD_BESIDE 0.8f  // the same next to us, where the radars lose a car for a moment
#define CARS_TAKEOVER 0.2f     // s that another car has to be CARS_NEARER before it gets the slot
#define CARS_NEARER 2.0f
// The front radar loses a car ahead for 0.1 s at a time, the corner radars for 0.9 s and the camera for 1.7 s (6 cars in the next lanes, 2027-01-01). Most
// of what it reports is the roadside, so only what drives our way counts. From 1.5 m/s on, a parked car came on the cluster
#define CARS_FRONT_SPEED 3.0f  // m/s over ground
#define CARS_FRONT_MIN_Y 1.0f
#define CARS_FRONT_MAX_Y 7.0f
#define CARS_FRONT_LATERAL_OFFSET 0.25f  // puts it where the corner radars have the same car
// What is drawn moves calmer than what is measured
// Along the road it goes with the car's speed, which the radars measure well. The place wanders by up to 3 m, above all beside us: the echo slides
// along the car while it passes. So beside us the way back to the measured place is slow
#define CARS_DRAW_SPEED_GAIN 0.3f  // of the way to the measured speed per step
#define CARS_DRAW_GAIN 0.14f  // of the way to the measured distance per step
#define CARS_DRAW_GAIN_BESIDE 0.06f
#define CARS_DRAW_CATCH_UP 2.5f    // m/s that the icon beside us may be faster or slower than the car for it
#define CARS_DRAW_JUMP 4.0f    // m, from there on it is no noise
#define CARS_DRAW_SIDE_FILTER 6.0f  // 1/s, first-order low-pass on the measured side position
#define CARS_DRAW_SIDE_GAIN 2.0f    // 1/s, the icon follows that filtered position continuously, no step
#define CARS_DRAW_SIDE_SPEED 1.2f  // m/s
#define CARS_DRAW_NEAR 10.0f   // m, closer than this small side jitter does not move the icon
#define CARS_DRAW_DEADZONE 0.15f  // m
// Ahead both see a car. In the next lanes at 30 to 60 m the radars are 0.2 m off, the camera 1.4 m and more, up to 5 m. So it only fills the gaps
#define CARS_RADAR_HOLD 0.3f   // s after the last radar report that the camera has nothing to say
#define CARS_CAMERA_OFF 8.0f   // m that the camera can be off
#define CARS_CAMERA_GAIN 0.1f
#define CARS_DRAW_JUMP_FAR 9.0f
// The radars take 2.2 m from the end of a vehicle that they see to its middle, and we 2.1 m from there to its rear bumper. A scooter is about 1.9 m
// long. Ahead they see its rear and that is right. Behind us they see its front, and its rear is 2.5 m nearer. When it goes by it moves by as much
#define CARS_SCOOTER_SHIFT 2.5f
#define CARS_SCOOTER_SURE 8    // reports of the camera, 33 a second
#define CARS_SCOOTER_MOST 16
#define CARS_SHIFT_GAIN 3.0f   // 1/s, the radars need about half a second for it too
#define CARS_SURE 0.25f        // s in the next lane before a car is shown
#define CARS_STAY_IN 0.3f      // m that a car that is shown may come closer to us to the side than a new one
#define CARS_STAY_OUT 0.5f     // m farther to the side
#define CARS_STAY_FAR 3.0f     // m farther away
#define CARS_AGAIN 1.0f        // s after which a car at the same place is no longer the one from before
#define CARS_OP_FRESH_US 250000U
#define CARS_LEAD_SIDE 1.0f    // m that openpilot shows the car ahead to the side: one that changes lanes
#define CARS_LEAD_NEAR 5.0f    // m between it and the icon of the same car
// What is shown in a slot, whoever sees the car: we, or the ADAS unit with HDA on. From one to the other the icon slides
#define CARS_SHOW_SAME 6.0f    // m that both may differ for one car
#define CARS_SHOW_GAIN 2.5f    // 1/s, the way that is left
#define CARS_SHOW_HOLD 0.4f    // s without anybody
#define CARS_SHOW_BESIDE 2.0f  // m, nearer than that it is about to leave the slot
#define CARS_SHOW_OTHER 0.35f  // s until another car takes over the icon, as both see the wrong one for a moment
#define CARS_CUT_IN_HOLD 1.5f  // s that a car that moves over in front of us keeps its icon until openpilot shows it as the one ahead
#define CARS_CUT_IN_NEAR 8.0f  // m between the two then

typedef struct {
  bool valid;
  uint32_t t;
  float x, y, vx, vy;
  int end;          // that is seen: 1 the one further ahead, -1 the one nearer to our back, 0 its side
  int kind;         // the camera's word: 2 car, 3 scooter, 0 nothing
  bool drives;      // it says itself that this one drives our way
} cars_object_t;

typedef struct {
  bool used;
  bool car;         // seen driving
  float x, y, vx, vy;
  float draw_x, draw_vx, draw_y, side, y_filtered;  // the icon, where it is going to the side, and the filtered measurement
  float sure;       // s seen in the next lane
  float missing;    // s without a measurement
  float way;        // m driven in one go
  int drives;       // reports in a row that say so
  float standing;   // s
  bool front;       // quarter, with hysteresis
  float radar;      // s since the radars saw it
  float camera_off; // m that the camera sees it too far away
  int end;          // as above
  int scooter;      // reports in favour of it
  bool is_scooter;
  float shift;      // m from what is measured to where the icon belongs
} cars_track_t;

typedef struct {
  int track;        // -1: empty
  int rival;
  float rival_time;
  float x, y, vx;   // the last icon here
  float gone;       // s since then
  bool is_scooter;
} cars_slot_t;

typedef struct {
  bool on;
  bool theirs;
  float x, y;        // as in the message: m, both positive
  float vx;
  float gone;        // s that nobody sees it
  float other;       // s that another car is seen instead
  int in;            // track that moves over in front of us, -1: none
  float in_time;
} cars_show_t;

typedef struct {
  cars_object_t objects[CARS_ALL_SLOTS];
  cars_track_t tracks[CARS_TRACKS];
  cars_slot_t slots[4];  // left front, right front, left rear, right rear
  cars_show_t show[4];
  float v_ego;           // m/s
  float steer;           // degrees, positive to the left
  bool v_seen, steer_seen, stepped;
  uint32_t v_t, steer_t, step_t;
  bool op_seen, op_steers;  // openpilot's steering message
  bool lead_seen;           // the car ahead in openpilot's speed message
  uint32_t op_t, lead_t;
  float lead_x, lead_y;     // y to the left
} cars_state_t;

static float cars_abs(float v) {
  return (v < 0.0f) ? -v : v;
}

static float cars_clip(float v, float lo, float hi) {
  float ret = v;
  if (v < lo) {
    ret = lo;
  } else if (v > hi) {
    ret = hi;
  } else {
    // inside
  }
  return ret;
}

// little endian bits as in the DBC
static uint32_t cars_bits(const uint8_t *dat, uint32_t start, uint32_t size) {
  uint32_t ret = 0U;
  for (uint32_t i = 0U; i < size; i++) {
    const uint32_t bit = start + i;
    ret |= ((uint32_t)((dat[bit / 8U] >> (bit % 8U)) & 1U)) << i;
  }
  return ret;
}

static void cars_set_bits(uint8_t *dat, uint32_t start, uint32_t size, uint32_t value) {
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

static float cars_signed(const uint8_t *dat, uint32_t start, uint32_t size, float factor) {
  const uint32_t raw = cars_bits(dat, start, size);
  const uint32_t sign = 1UL << (size - 1U);
  const int32_t value = ((raw & sign) != 0U) ? ((int32_t)raw - (int32_t)(1UL << size)) : (int32_t)raw;
  return (float)value * factor;
}

static void cars_init(cars_state_t *s) {
  for (int i = 0; i < CARS_ALL_SLOTS; i++) {
    s->objects[i].valid = false;
  }
  for (int i = 0; i < CARS_TRACKS; i++) {
    s->tracks[i].used = false;
  }
  for (int i = 0; i < 4; i++) {
    s->slots[i].track = -1;
    s->slots[i].rival = -1;
    s->slots[i].rival_time = 0.0f;
    s->slots[i].gone = CARS_AGAIN;
    s->slots[i].is_scooter = false;
    s->show[i].on = false;
    s->show[i].theirs = false;
    s->show[i].in = -1;
    s->show[i].in_time = 0.0f;
    s->show[i].gone = 0.0f;
    s->show[i].other = 0.0f;
  }
  s->v_seen = false;
  s->steer_seen = false;
  s->stepped = false;
  s->op_seen = false;
  s->lead_seen = false;
}

// A-CAN frames
static void cars_radar(cars_state_t *s, uint32_t addr, uint8_t len, const uint8_t *dat, uint32_t now) {
  int slot = -1;
  if ((addr >= 0x279U) && (addr <= 0x287U)) {
    slot = (int)(addr - 0x279U);
  } else if ((addr >= 0x241U) && (addr <= 0x24FU)) {
    slot = CARS_BANK_SIZE + (int)(addr - 0x241U);
  } else {
    // not the objects around us
  }
  if ((slot >= 0) && (len == 24U)) {
    cars_object_t *o = &s->objects[slot];
    const float x = cars_signed(dat, 64U, 12U, 0.1f);
    o->t = now;
    o->x = x - CARS_HALF_LENGTH;
    o->y = cars_signed(dat, 76U, 11U, 0.1f) + CARS_LATERAL_OFFSET;
    o->vx = cars_signed(dat, 87U, 11U, 0.1f);
    o->vy = cars_signed(dat, 98U, 10U, 0.1f);
    const uint32_t side = cars_bits(dat, 49U, 4U);  // from 1, its front left corner, clockwise to 8, its left side
    const bool towards = cars_abs(cars_signed(dat, 138U, 9U, 1.0f)) > 90.0f;
    if ((side >= 1U) && (side <= 3U)) {
      o->end = towards ? -1 : 1;
    } else if ((side >= 5U) && (side <= 7U)) {
      o->end = towards ? 1 : -1;
    } else {
      o->end = 0;
    }
    o->kind = 0;
    // seen moving, really measured, over 2.5 m/s and within 30 degrees of our way
    o->drives = (cars_bits(dat, 58U, 2U) == 2U) && (cars_bits(dat, 61U, 1U) == 0U) && (cars_bits(dat, 128U, 10U) > 25U) &&
                (cars_abs(cars_signed(dat, 138U, 9U, 1.0f)) < 30.0f);
    o->valid = (x < (CARS_MAX_FRONT + 12.0f)) && (x > -40.0f) && ((x < -1.0f) || (cars_abs(o->y) > CARS_MIN_Y));
  }
  if ((addr >= 0x210U) && (addr <= 0x21FU) && (len == 32U)) {
    const float turn = s->v_ego * s->steer * CARS_STEER_TO_CURVE;
    for (uint32_t i = 0U; i < 2U; i++) {
      const uint32_t b = i * 128U;
      cars_object_t *o = &s->objects[CARS_FRONT_FIRST + (int)((addr - 0x210U) * 2U) + (int)i];
      o->t = now;
      o->x = (float)cars_bits(dat, 64U + b, 12U) * 0.05f;
      o->y = cars_signed(dat, 76U + b, 12U, 0.05f) + CARS_FRONT_LATERAL_OFFSET;
      o->vx = cars_signed(dat, 88U + b, 14U, 0.01f);
      o->vy = 0.0f;
      o->end = -1;
      o->kind = 0;
      o->drives = false;
      const float ground = o->vx + s->v_ego - (turn * o->y);
      // 3: measured, 4: guessed
      o->valid = (cars_bits(dat, 52U + b, 3U) == 3U) && (o->x > 1.0f) && (o->x < (CARS_MAX_FRONT + 10.0f)) && (ground > CARS_FRONT_SPEED) &&
                 (cars_abs(o->y) > CARS_FRONT_MIN_Y) && (cars_abs(o->y) < CARS_FRONT_MAX_Y);
    }
  }
  if ((addr >= 0x180U) && (addr <= 0x184U) && (len == 32U)) {
    for (uint32_t i = 0U; i < 2U; i++) {
      const uint32_t b = i * 128U;
      cars_object_t *o = &s->objects[CARS_AHEAD_FIRST + (int)((addr - 0x180U) * 2U) + (int)i];
      o->t = now;
      o->x = (float)cars_bits(dat, 64U + b, 13U) * 0.05f;
      o->y = ((float)cars_bits(dat, 78U + b, 12U) * 0.05f) - 102.4f;
      o->vx = ((float)cars_bits(dat, 91U + b, 12U) * 0.05f) - 100.0f;
      o->vy = ((float)cars_bits(dat, 104U + b, 10U) * 0.05f) - 25.0f;
      o->end = -1;
      o->kind = (int)cars_bits(dat, 60U + b, 3U);
      o->drives = (cars_bits(dat, 40U + b, 4U) == 5U) && (o->kind >= 1) && (o->kind <= 3);
      o->valid = (cars_bits(dat, 24U + b, 7U) > 0U) && (o->x < (CARS_MAX_FRONT + 10.0f)) && (o->vx > -99.0f) &&
                 ((o->x > 0.2f) || (cars_abs(o->y) > CARS_MIN_Y));
    }
  }
}

// E-CAN frames of the car
static void cars_ego(cars_state_t *s, uint32_t addr, uint8_t len, const uint8_t *dat, uint32_t now) {
  if ((addr == 0xA0U) && (len == 24U)) {
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < 4U; i++) {
      sum += cars_bits(dat, 64U + (i * 16U), 14U);
    }
    s->v_ego = (float)sum * (0.03125f / 4.0f / 3.6f);
    s->v_t = now;
    s->v_seen = true;
  } else if ((addr == 0x125U) && (len == 16U)) {
    s->steer = cars_signed(dat, 24U, 16U, 0.1f);
    s->steer_t = now;
    s->steer_seen = true;
  } else {
    // nothing for us
  }
}

// E-CAN frames in place of the ADAS unit's, so from openpilot
static void cars_openpilot(cars_state_t *s, uint32_t addr, uint8_t len, const uint8_t *dat, uint32_t now) {
  if ((addr == 0x12AU) && (len == 16U)) {
    s->op_seen = true;
    s->op_steers = cars_bits(dat, 52U, 1U) != 0U;
    s->op_t = now;
  } else if ((addr == 0x1A0U) && (len == 32U)) {
    const uint32_t info = cars_bits(dat, 108U, 3U);
    s->lead_seen = (info == 1U) || (info == 2U);
    s->lead_x = (float)cars_bits(dat, 24U, 11U) * 0.1f;
    s->lead_y = 20.0f - cars_signed(dat, 47U, 9U, 0.1f);
    s->lead_t = now;
  } else {
    // nothing for us
  }
}

// The icon would be the second one for the car that openpilot shows ahead
static bool cars_is_lead(const cars_state_t *s, int slot, uint32_t now) {
  bool ret = false;
  if ((slot < 2) && s->lead_seen && ((now - s->lead_t) < CARS_OP_FRESH_US)) {
    const float side = (slot == 0) ? s->lead_y : -s->lead_y;
    ret = (side > CARS_LEAD_SIDE) && (cars_abs(s->tracks[s->slots[slot].track].draw_x - s->lead_x) < CARS_LEAD_NEAR);
  }
  return ret;
}

static bool cars_lane(const cars_state_t *s, uint8_t *dat, uint32_t now) {
  const bool op = s->op_seen && ((now - s->op_t) < CARS_OP_FRESH_US);
  if (op) {
    const bool right = s->steer < 0.0f;
    uint32_t bend = 0U;
    if (s->op_steers) {
      bend = (uint32_t)cars_clip((cars_abs(s->steer) / 3.0f) + 0.5f, 0.0f, 15.0f);
      if ((cars_bits(dat, 32U, 3U) == 0U) && (cars_bits(dat, 204U, 4U) == 0U)) {
        cars_set_bits(dat, 32U, 3U, 1U);
      }
    }
    const bool turned = right && (bend > 0U);
    cars_set_bits(dat, 208U, 4U, turned ? (bend - 1U) : bend);
    cars_set_bits(dat, 212U, 1U, turned ? 1U : 0U);
    cars_set_bits(dat, 29U, 2U, 0U);  // turn signal
  }
  return op;
}

// Forget the tracks that are gone, and where the others should be now
static void cars_predict(cars_state_t *s, float dt) {
  for (int i = 0; i < CARS_TRACKS; i++) {
    cars_track_t *k = &s->tracks[i];
    if (k->used) {
      k->x += k->vx * dt;
      k->y += k->vy * dt;
      k->missing += dt;
      k->radar += dt;
      const bool beside = (k->x > -8.0f) && (k->x < 8.0f) && k->car;
      k->used = k->missing <= (beside ? CARS_HOLD_BESIDE : CARS_HOLD);
    }
  }
}

static bool cars_near(float dx, float dy, float dv, float reach) {
  return (cars_abs(dx) < reach) && (cars_abs(dy) < 1.7f) && (cars_abs(dv) < 3.0f);
}

static bool cars_same(float dx, float dy, float dv) {
  return cars_near(dx, dy, dv, 4.0f);
}

static void cars_kind(cars_track_t *k, int kind) {
  if ((kind == 3) && (k->scooter < CARS_SCOOTER_MOST)) {
    k->scooter++;
  } else if ((kind == 2) && (k->scooter > 0)) {
    k->scooter--;
  } else {
    // the camera does not know, or is sure already
  }
  k->is_scooter = k->scooter >= (k->is_scooter ? 1 : CARS_SCOOTER_SURE);
}

static void cars_measure(cars_state_t *s, const cars_object_t *o, float age, bool camera, bool taken[CARS_TRACKS]) {
  const float x = o->x + (o->vx * age);
  const float y = o->y + (o->vy * age);
  int best = -1;
  float best_miss = 0.0f;
  int empty = -1;
  bool again = false;
  int first = -1;
  for (int i = 0; i < CARS_TRACKS; i++) {
    const cars_track_t *k = &s->tracks[i];
    if (!k->used) {
      empty = i;
    } else if (cars_near(x - k->x - (camera ? k->camera_off : 0.0f), y - k->y, o->vx - k->vx,
                         ((x > CARS_BESIDE) && (camera != (k->radar > CARS_RADAR_HOLD))) ? CARS_CAMERA_OFF : 4.0f)) {
      if (taken[i]) {
        again = true;  // the lists overlap, an earlier one has this car already
        first = i;
      } else {
        const float miss = cars_abs(x - k->x - (camera ? k->camera_off : 0.0f)) + (1.5f * cars_abs(y - k->y));
        if ((best < 0) || (miss < best_miss)) {
          best = i;
          best_miss = miss;
        }
      }
    } else {
      // someone else
    }
  }
  if (again) {
    if (camera && (first >= 0)) {
      cars_track_t *k = &s->tracks[first];
      k->camera_off += CARS_CAMERA_GAIN * (x - k->x - k->camera_off);
      cars_kind(k, o->kind);
    }
  } else if ((best >= 0) && camera && (s->tracks[best].radar <= CARS_RADAR_HOLD) && (x > CARS_BESIDE)) {
    s->tracks[best].missing = 0.0f;  // still there, and the radars know better where
    cars_kind(&s->tracks[best], o->kind);
    taken[best] = true;
  } else if (best >= 0) {
    cars_track_t *k = &s->tracks[best];
    if (!camera && (k->radar > CARS_RADAR_HOLD) && (x > CARS_BESIDE)) {
      k->camera_off = cars_clip(k->camera_off + k->x - x, -CARS_CAMERA_OFF, CARS_CAMERA_OFF);  // until now the camera's word
      k->x = x;
    }
    if (!camera) {
      k->radar = 0.0f;
    }
    if (o->end != 0) {
      k->end = o->end;
    }
    cars_kind(k, o->kind);
    k->x += 0.5f * (x - (camera ? k->camera_off : 0.0f) - k->x);
    k->y += 0.3f * (y - k->y);
    k->vx += 0.5f * (o->vx - k->vx);
    k->vy += 0.3f * (o->vy - k->vy);
    k->missing = 0.0f;
    k->drives = o->drives ? (k->drives + 1) : 0;
    taken[best] = true;
  } else if (empty >= 0) {
    cars_track_t *k = &s->tracks[empty];
    k->used = true;
    k->car = false;
    k->x = x;
    k->y = y;
    k->vx = o->vx;
    k->vy = 0.0f;
    k->missing = 0.0f;
    k->way = 0.0f;
    k->drives = o->drives ? 1 : 0;
    k->standing = 0.0f;
    k->front = x > 0.0f;
    k->radar = camera ? 1.0f : 0.0f;
    k->camera_off = 0.0f;
    k->end = o->end;
    k->scooter = 0;
    k->is_scooter = false;
    k->shift = 0.0f;
    k->draw_x = x;
    k->draw_vx = o->vx;
    k->draw_y = y;
    k->side = y;
    k->y_filtered = y;
    k->sure = 0.0f;
    taken[empty] = true;
  } else {
    // full
  }
}

// Cars are what has been seen driving: no parked cars, rails or signs
static void cars_judge(cars_state_t *s, float dt) {
  const float turn = s->v_ego * s->steer * CARS_STEER_TO_CURVE;
  for (int i = 0; i < CARS_TRACKS; i++) {
    cars_track_t *k = &s->tracks[i];
    if (k->used) {
      const float ground = k->vx + s->v_ego - (turn * k->y);
      if (cars_abs(ground) > CARS_MOVING) {
        if ((k->way * ground) < 0.0f) {
          k->way = 0.0f;
        }
        k->way += ground * dt;
        k->standing = 0.0f;
        // Nobody who comes towards us
        if (k->way >= CARS_WAY) {
          k->car = true;
        } else if (k->way <= -CARS_WAY) {
          k->car = false;
        } else if ((k->drives >= CARS_DRIVES) && (ground > CARS_DRIVES_SPEED)) {
          k->car = true;
        } else {
          // too early
        }
      } else {
        k->way = 0.0f;
        if (s->v_ego > CARS_DRIVING) {
          k->standing += dt;
        }
        if (k->standing >= CARS_STANDING) {
          k->car = false;
        }
      }
    }
  }
}

static void cars_draw(cars_state_t *s, float dt) {
  for (int i = 0; i < CARS_TRACKS; i++) {
    cars_track_t *k = &s->tracks[i];
    if (k->used) {
      const float shift = k->is_scooter ? ((float)(k->end + 1) * 0.5f * CARS_SCOOTER_SHIFT) : 0.0f;
      k->shift += cars_clip(CARS_SHIFT_GAIN * dt, 0.0f, 0.3f) * (shift - k->shift);
      const float x = k->x + k->shift;
      const float off = x - k->draw_x;
      const bool beside = cars_abs(k->draw_x) < CARS_BESIDE;
      k->draw_vx += CARS_DRAW_SPEED_GAIN * (k->vx - k->draw_vx);
      k->draw_x += k->draw_vx * dt;
      k->draw_x += beside ? cars_clip(CARS_DRAW_GAIN_BESIDE * off, -CARS_DRAW_CATCH_UP * dt, CARS_DRAW_CATCH_UP * dt) : (CARS_DRAW_GAIN * off);
      if (cars_abs(x - k->draw_x) > ((k->draw_x > CARS_BESIDE) ? CARS_DRAW_JUMP_FAR : CARS_DRAW_JUMP)) {
        k->draw_x = x;
      }
      if (!k->car) {
        k->shift = shift;
        k->draw_x = k->x + shift;  // not shown yet
        k->draw_vx = k->vx;
        k->side = k->y;
        k->draw_y = k->y;
        k->y_filtered = k->y;
      }
      // Low-pass the side measurement, then let the icon follow it continuously with a small gain:
      // a stepped target sat still and then jumped, which read as flicker next to us.
      k->y_filtered += cars_clip(CARS_DRAW_SIDE_FILTER * dt, 0.0f, 0.3f) * (k->y - k->y_filtered);
      const bool jitter = (cars_abs(k->draw_x) < CARS_DRAW_NEAR) && (cars_abs(k->y_filtered - k->draw_y) < CARS_DRAW_DEADZONE);
      if (!jitter) {
        k->side += cars_clip(CARS_DRAW_SIDE_GAIN * dt, 0.0f, 0.1f) * (k->y_filtered - k->side);
        k->draw_y += cars_clip(k->side - k->draw_y, -CARS_DRAW_SIDE_SPEED * dt, CARS_DRAW_SIDE_SPEED * dt);
      }
      if (k->draw_x > 0.5f) {
        k->front = true;
      } else if (k->draw_x < -0.5f) {
        k->front = false;
      } else {
        // right beside us it stays where it was
      }
    }
  }
}

// shown: the car has this slot already. With some room, or one on the line would come and go
static bool cars_fits(const cars_track_t *k, int slot, bool shown) {
  const bool left = (slot == 0) || (slot == 2);
  const bool front = slot < 2;
  const float side = left ? k->y : -k->y;
  const float farthest = (((k->x < CARS_BESIDE) && (k->x > -CARS_BESIDE)) ? CARS_MAX_Y_BESIDE : CARS_MAX_Y) + (shown ? CARS_STAY_OUT : 0.0f);
  const float nearest = CARS_MIN_Y - (shown ? CARS_STAY_IN : 0.0f);
  const float range = (front ? CARS_MAX_FRONT : CARS_MAX_REAR) + (shown ? CARS_STAY_FAR : 0.0f);
  return k->used && k->car && (k->front == front) && (side >= nearest) && (side <= farthest) && (cars_abs(k->x) <= range);
}

// The radars sometimes lose a car and find it again as another one: its icon goes on from where it was
static void cars_go_on(cars_state_t *s, const cars_slot_t *q) {
  cars_track_t *k = &s->tracks[q->track];
  const float x = q->x + (q->vx * q->gone);
  if ((q->gone < CARS_AGAIN) && cars_same(k->x - x, k->y - q->y, k->vx - q->vx)) {
    if (q->is_scooter && !k->is_scooter) {  // behind us the camera cannot say it again
      k->is_scooter = true;
      k->scooter = CARS_SCOOTER_SURE;
      k->shift = (float)(k->end + 1) * 0.5f * CARS_SCOOTER_SHIFT;
    }
    k->draw_x = x;
    k->draw_y = q->y;
    k->side = q->y;
    k->y_filtered = q->y;
  }
}

static void cars_choose(cars_state_t *s, float dt) {
  const int before[4] = {s->slots[0].track, s->slots[1].track, s->slots[2].track, s->slots[3].track};
  for (int i = 0; i < CARS_TRACKS; i++) {
    cars_track_t *k = &s->tracks[i];
    bool fits = false;
    for (int slot = 0; slot < 4; slot++) {
      // from front to rear and back it stays the same car
      fits = fits || cars_fits(k, slot, (before[slot] == i) || (before[(slot + 2) % 4] == i));
    }
    if (!fits) {
      k->sure = 0.0f;
    } else if (k->missing <= 0.0f) {
      k->sure += dt;  // only what the radars really see
    } else {
      // between two reports
    }
  }
  for (int slot = 0; slot < 4; slot++) {
    cars_slot_t *q = &s->slots[slot];
    int nearest = -1;
    for (int i = 0; i < CARS_TRACKS; i++) {
      const cars_track_t *k = &s->tracks[i];
      const bool shown = (before[slot] == i) || (before[(slot + 2) % 4] == i);
      if ((k->sure >= CARS_SURE) && cars_fits(k, slot, shown) && ((nearest < 0) || (cars_abs(k->x) < cars_abs(s->tracks[nearest].x)))) {
        nearest = i;
      }
    }
    // A car that passes us, or that we pass, gets its new slot at once: its old one is empty from this message on
    const int other = before[(slot + 2) % 4];
    const bool crossed = (other >= 0) && (other == nearest) && (q->track != other);
    const bool held = !crossed && (q->track >= 0) && (nearest >= 0) && cars_fits(&s->tracks[q->track], slot, true);
    if (!held) {
      q->track = nearest;
      q->rival = -1;
    } else if (cars_abs(s->tracks[nearest].x) < (cars_abs(s->tracks[q->track].x) - CARS_NEARER)) {
      q->rival_time = (q->rival == nearest) ? (q->rival_time + dt) : 0.0f;
      q->rival = nearest;
      if (q->rival_time >= CARS_TAKEOVER) {
        q->track = nearest;
        q->rival = -1;
      }
    } else {
      q->rival = -1;
    }
    q->gone += dt;
    if (q->track >= 0) {
      if (!crossed && (q->track != before[slot])) {
        cars_go_on(s, q);
      }
      const cars_track_t *k = &s->tracks[q->track];
      q->x = k->draw_x;
      q->y = k->draw_y;
      q->vx = k->vx;
      q->is_scooter = k->is_scooter;
      q->gone = 0.0f;
    }
  }
}

static void cars_step(cars_state_t *s, uint32_t now) {
  float dt = (float)(now - s->step_t) * 1e-6f;
  if (!s->stepped || (dt > 0.5f)) {
    for (int i = 0; i < CARS_TRACKS; i++) {
      s->tracks[i].used = false;
    }
    dt = 0.0f;
  }
  s->stepped = true;
  s->step_t = now;

  cars_predict(s, dt);
  bool taken[CARS_TRACKS] = {false};
  for (int i = 0; i < CARS_ALL_SLOTS; i++) {
    cars_object_t *o = &s->objects[i];
    if (o->valid) {
      const uint32_t age = now - o->t;
      if (age < CARS_FRESH_US) {
        cars_measure(s, o, (float)age * 1e-6f, i >= CARS_AHEAD_FIRST, taken);
      }
      o->valid = false;  // every report counts once
    }
  }
  cars_judge(s, dt);
  cars_draw(s, dt);
  cars_choose(s, dt);
}

// The track of a slot. A car that has left the slot towards our lane stays in it until openpilot shows it ahead, or it would be nowhere for a moment
static int cars_cut_in(cars_state_t *s, int slot, int before, float dt, uint32_t now) {
  cars_show_t *w = &s->show[slot];
  int ret = s->slots[slot].track;
  if ((slot >= 2) || !s->op_steers || !s->op_seen || ((now - s->op_t) >= CARS_OP_FRESH_US)) {
    w->in = -1;
  } else {
    if ((ret < 0) && (before >= 0) && (w->in < 0) && w->on) {
      const cars_track_t *k = &s->tracks[before];
      const float side = (slot == 0) ? k->y : -k->y;
      if (k->used && k->car && k->front && (side < CARS_MIN_Y) && (k->x > 0.0f)) {
        w->in = before;
        w->in_time = 0.0f;
      }
    }
    if (w->in >= 0) {
      const cars_track_t *k = &s->tracks[w->in];
      w->in_time += dt;
      const bool ahead = s->lead_seen && ((now - s->lead_t) < CARS_OP_FRESH_US) && (cars_abs(k->draw_x - s->lead_x) < CARS_CUT_IN_NEAR);
      const float side = (slot == 0) ? k->y : -k->y;
      if ((ret >= 0) || ahead || !k->used || (side < -CARS_MIN_Y) || (w->in_time > CARS_CUT_IN_HOLD)) {
        w->in = -1;
      } else {
        ret = w->in;
      }
    }
  }
  return ret;
}

// theirs: it is the ADAS unit's, which loses cars for a moment. Our own tracks have waited already
static void cars_show(cars_show_t *w, bool seen, bool lead, bool theirs, bool moved, float x, float y, float vx, float dt) {
  const bool same = w->on && (cars_abs(x - w->x) < CARS_SHOW_SAME);
  const bool wait = seen && w->on && !same && !moved && (w->x > CARS_SHOW_BESIDE) && (w->other < CARS_SHOW_OTHER);
  if (wait) {
    w->other += dt;
    w->x += w->vx * dt;
  } else if (seen) {
    w->other = 0.0f;
    const float keep = 1.0f - cars_clip(CARS_SHOW_GAIN * dt, 0.0f, 1.0f);
    // the way from the last icon, moved on, to where it is seen now: small while one and the same source goes on
    const float next_x = w->x + (vx * dt);
    w->x = x + (same ? ((next_x - x) * keep) : 0.0f);
    w->y = y + (same ? ((w->y - y) * keep) : 0.0f);
    w->vx = vx;
    w->gone = 0.0f;
    w->on = true;
    w->theirs = theirs;
  } else if (w->on) {
    w->gone += dt;
    w->x += w->vx * dt;
    if (lead || !w->theirs || (w->gone > CARS_SHOW_HOLD) || (w->x < 0.0f)) {
      w->on = false;
    }
  } else {
    // still nobody
  }
}

// The ADAS unit's 0x1EA on its way to the car. True: data was changed and needs a new checksum.
static bool cars_fill(cars_state_t *s, uint8_t *dat, uint8_t len, uint32_t now) {
  // {distance: start, size}, {lateral: start, size}, {shown: start, 3 bits}
  static const uint8_t FIELDS[4][5] = {
    {46U, 11U, 64U, 7U, 72U},     // left front
    {75U, 11U, 88U, 7U, 96U},     // right front
    {139U, 8U, 152U, 6U, 160U},   // left rear
    {163U, 8U, 172U, 6U, 184U},   // right rear
  };
  bool changed = false;
  if (len == 32U) {
    const bool ego = s->v_seen && s->steer_seen && ((now - s->v_t) < CARS_EGO_FRESH_US) && ((now - s->steer_t) < CARS_EGO_FRESH_US);
    if (!ego) {
      cars_init(s);
    } else {
      const float dt = s->stepped ? cars_clip((float)(now - s->step_t) * 1e-6f, 0.0f, 0.5f) : 0.0f;
      int before[4];
      for (int slot = 0; slot < 4; slot++) {
        before[slot] = s->slots[slot].track;
      }
      cars_step(s, now);
      changed = cars_lane(s, dat, now);
      for (int slot = 0; slot < 4; slot++) {
        const uint8_t *f = FIELDS[slot];
        cars_show_t *w = &s->show[slot];
        float x = 0.0f;
        float y = 0.0f;
        float vx = 0.0f;
        bool seen = false;
        bool own_only = true;
        // a car that went on to the other one of the two on its side, or came from there
        const int beside = (slot + 2) % 4;
        const bool moved = ((before[slot] >= 0) && (s->slots[beside].track == before[slot])) ||
                           ((before[beside] >= 0) && (s->slots[slot].track == before[beside]));
        const int track = cars_cut_in(s, slot, before[slot], dt, now);
        const bool lead = (s->slots[slot].track >= 0) && cars_is_lead(s, slot, now);
        // The ADAS unit's own car. 4 is "hide", which it says of all four whenever we hardly move
        const uint32_t own = cars_bits(dat, f[4], 3U);
        const bool theirs = (own != 0U) && (own != 4U) && (cars_bits(dat, f[0], f[1]) != 0U);
        const float their_x = (float)cars_bits(dat, f[0], f[1]) * 0.1f;
        if (lead) {
          // openpilot shows it as the one ahead
        } else if (track >= 0) {
          const cars_track_t *k = &s->tracks[track];
          x = cars_clip(cars_abs(k->draw_x), 0.4f, (slot < 2) ? CARS_MAX_FRONT : 25.5f);
          y = cars_clip(cars_abs(k->draw_y) - 0.5f, 2.7f, 6.3f);
          vx = (slot < 2) ? k->draw_vx : -k->draw_vx;
          seen = true;
        } else {
          // nobody
        }
        // One that only the ADAS unit sees, or that is nearer than ours
        if (!lead && theirs && (!seen || (their_x < (x - CARS_SHOW_SAME)))) {
          x = their_x;
          y = (float)cars_bits(dat, f[2], f[3]) * 0.1f;
          vx = 0.0f;
          seen = true;
        } else {
          own_only = false;
        }
        cars_show(w, seen, lead, own_only, moved, x, y, vx, dt);
        if (w->on) {
          cars_set_bits(dat, f[0], f[1], (uint32_t)((cars_clip(w->x, 0.1f, (slot < 2) ? CARS_MAX_FRONT : 25.5f) * 10.0f) + 0.5f));
          cars_set_bits(dat, f[2], f[3], (uint32_t)((cars_clip(w->y, 0.0f, 6.3f) * 10.0f) + 0.5f));
          cars_set_bits(dat, f[4], 3U, (theirs && own_only) ? own : 1U);
          changed = true;
        } else if (lead && theirs) {
          cars_set_bits(dat, f[0], f[1], 0U);
          cars_set_bits(dat, f[2], f[3], 0U);
          cars_set_bits(dat, f[4], 3U, 0U);
          changed = true;
        } else {
          // stays as it is
        }
      }
    }
  }
  return changed;
}
#endif
