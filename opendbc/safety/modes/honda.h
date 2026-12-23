#ifndef SAFETY_MODES_HONDA_H
#define SAFETY_MODES_HONDA_H

#include "opendbc/safety/declarations.h"

// All common address checks except SCM_BUTTONS which isn't on one Nidec safety configuration
#define HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                      \
  {.msg = {{0x1A6, (pt_bus), 8, 25U, .max_counter = 3U, .ignore_quality_flag = true},                  /* SCM_BUTTONS */       \
           {0x296, (pt_bus), 4, 25U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }}},                                 \
  {.msg = {{0x158, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ENGINE_DATA */      \
  {.msg = {{0x17C, (pt_bus), 8, 100U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* POWERTRAIN_DATA */  \

#define HONDA_COMMON_RX_CHECKS(pt_bus)                                                                                                  \
  HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(pt_bus)                                                                                        \
  {.msg = {{0x326, (pt_bus), 8, 10U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* SCM_FEEDBACK */  \

// Alternate brake message is used on some Honda Bosch, and Honda Bosch radarless (where PT bus is 0)
#define HONDA_ALT_BRAKE_ADDR_CHECK(pt_bus)                                                                                              \
  {.msg = {{0x1BE, (pt_bus), 3, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* BRAKE_MODULE */  \

#define HONDA_GAS_INTERCEPTOR_ADDR_CHECK \
  {.msg = {{0x201, 0, 6, 50U, .max_counter = 15U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define HONDA_N_COMMON_TX_MSGS \
  {0xE4,  0, 5, .check_relay = true},   \
  {0x194, 0, 4, .check_relay = true},   \
  {0x1FA, 0, 8, .check_relay = false},  \
  {0x30C, 0, 8, .check_relay = true},   \
  {0x33D, 0, 5, .check_relay = true},   \

// HONDA_ACCORD_9G_AU (Elesys radar) stock-ACC stand-down: the entries every stand-down TX list in honda_nidec_init()
// shares - HONDA_N_ELESYS_STANDDOWN_TX_MSGS there says what they are
#define HONDA_N_ELESYS_STANDDOWN_COMMON_TX_MSGS \
  {0xE4,  0, 5, .check_relay = true},   \
  {0x194, 0, 4, .check_relay = true},   \
  {0x1FA, 0, 8, .check_relay = false},  \
  {0x30C, 0, 8, .check_relay = true},   \
  {0x1A6, 2, 8, .check_relay = false},  \
  {0x500, 0, 8, .check_relay = false},  \

// FORK(HONDA_ACCORD_9G_AU): stock ACC mode's relay check. The radar (bus 2) sends only 0x1FA (50 Hz) and 0x30C (10 Hz);
// either one arriving on bus 0 means the harness relay did not open, and every forward would land back on the same
// wire. Relay checks only: honda_tx_hook refuses both in this mode, and disable_static_blocking keeps them forwarded.
#define HONDA_N_ELESYS_STOCK_ACC_RELAY_CHECK                               \
  {0x1FA, 0, 8, .check_relay = true, .disable_static_blocking = true},  \
  {0x30C, 0, 8, .check_relay = true, .disable_static_blocking = true},  \

#define HONDA_BTN_MAIN 1U
#define HONDA_BTN_CANCEL 2U
#define HONDA_BTN_SET 3U
#define HONDA_BTN_RESUME 4U

// FORK(HONDA_ACCORD_9G_AU): the stand-down, stock ACC and brake320 config is in SafetySetup (declarations.h)
static bool honda_elesys_brake_switch_mirror = false;  // FORK(BRAKE-SWITCH-MIRROR): HONDA_PARAM_ELESYS_BRAKE_SWITCH_MIRROR

static unsigned int honda_get_pt_bus(void) {
  return ((safety_setup.honda_hw == HONDA_BOSCH) && !safety_setup.honda_bosch_radarless && !safety_setup.honda_bosch_canfd) ? 1U : 0U;
}

static uint32_t honda_get_checksum(const CANPacket_t *msg) {
  uint32_t checksum_byte = GET_LEN(msg) - 1U;
  return (uint32_t)msg->data[checksum_byte] & 0xFU;
}

static uint32_t honda_compute_checksum(const CANPacket_t *msg) {
  int len = (int)GET_LEN(msg);
  uint8_t checksum = 0U;
  unsigned int addr = msg->addr;
  while (addr > 0U) {
    checksum += (uint8_t)(addr & 0xFU); addr >>= 4;
  }
  for (int j = 0; j < len; j++) {
    uint8_t byte = msg->data[j];
    checksum += (uint8_t)(byte & 0xFU) + (byte >> 4U);
    if (j == (len - 1)) {
      checksum -= (byte & 0xFU);  // remove checksum in message
    }
  }
  return (uint8_t)((8U - checksum) & 0xFU);
}

static uint8_t honda_get_counter(const CANPacket_t *msg) {
  uint32_t counter_byte = GET_LEN(msg) - 1U;
  return (msg->data[counter_byte] >> 4U) & 0x3U;
}

static int HONDA_GET_INTERCEPTOR(const CANPacket_t *msg) {
  uint16_t val1 = (uint16_t)((uint16_t)msg->data[0] << 8U) | (uint16_t)msg->data[1];
  uint16_t val2 = (uint16_t)((uint16_t)msg->data[2] << 8U) | (uint16_t)msg->data[3];
  uint16_t avg  = (uint16_t)((val1 + val2) / 2U);

  return (int)avg;
}

static void honda_rx_hook(const CANPacket_t *msg) {
  const bool pcm_cruise = ((safety_setup.honda_hw == HONDA_BOSCH) && !safety_setup.honda_bosch_long) || ((safety_setup.honda_hw == HONDA_NIDEC) && !safety_setup.enable_gas_interceptor);
  unsigned int pt_bus = honda_get_pt_bus();

  // sample speed
  if (msg->addr == 0x158U) {
    safety.vehicle_moving = (msg->data[0] | msg->data[1]) != 0U;
  }

  // check ACC main state
  // 0x326 for all Bosch and some Nidec, 0x1A6 for some Nidec
  if ((msg->addr == 0x326U) || (msg->addr == 0x1A6U)) {
    safety.acc_main_on = GET_BIT(msg, ((msg->addr == 0x326U) ? 28U : 47U));
    if (!safety.acc_main_on) {
      exit_controls();
    }
  }

  // enter controls when PCM enters cruise state
  if (pcm_cruise && (msg->addr == 0x17CU)) {
    const bool cruise_engaged = GET_BIT(msg, 38U);
    // engage on rising edge
    if (cruise_engaged && !safety.cruise_engaged_prev) {
      enter_controls();
    }

    // Since some Nidec cars can brake down to 0 after the PCM disengages,
    // we don't disengage when the PCM does.
    if (!cruise_engaged && (safety_setup.honda_hw != HONDA_NIDEC)) {
      exit_controls();
    }
    safety.cruise_engaged_prev = cruise_engaged;
  }

  // state machine to enter and exit controls for button enabling
  // 0x1A6 for the ILX, 0x296 for the Civic Touring
  if (msg_matches(msg, 0x1A6U, pt_bus) || msg_matches(msg, 0x296U, pt_bus)) {
    uint8_t button = (msg->data[0] & 0xE0U) >> 5;

    int cruise_setting = (msg->data[(msg->addr == 0x296U) ? 0U : 5U] & 0x0CU) >> 2U;
    if (cruise_setting == 1) {
      safety.mads_button_press = MADS_BUTTON_PRESSED;
    } else if (cruise_setting == 0) {
      safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
    } else {
    }

    // enter controls on the falling edge of set or resume
    bool set = (button != HONDA_BTN_SET) && (safety.cruise_button_prev == HONDA_BTN_SET);
    bool res = (button != HONDA_BTN_RESUME) && (safety.cruise_button_prev == HONDA_BTN_RESUME);
    if (safety.acc_main_on && !pcm_cruise && (set || res)) {
      enter_controls();
    }

    // exit controls once main or cancel are pressed
    if ((button == HONDA_BTN_MAIN) || (button == HONDA_BTN_CANCEL)) {
      exit_controls();
    }
    safety.cruise_button_prev = button;
  }

  // user brake signal on 0x17C reports applied brake from computer brake on accord
  // and crv, which prevents the usual brake safety from working correctly. these
  // cars have a signal on 0x1BE which only detects user's brake being applied so
  // in these cases, this is used instead.
  // most hondas: 0x17C
  // accord, crv: 0x1BE
  if (safety_setup.honda_alt_brake_msg) {
    if (msg->addr == 0x1BEU) {
      safety.brake_pressed = GET_BIT(msg, 4U);
    }
  } else {
    if (msg->addr == 0x17CU) {
      // also if brake switch is 1 for two CAN frames, as brake pressed is delayed
      const bool brake_switch = GET_BIT(msg, 32U);
      safety.brake_pressed = (GET_BIT(msg, 53U)) || (brake_switch && safety.honda_brake_switch_prev);
      safety.honda_brake_switch_prev = brake_switch;
    }
  }

  // length check because bosch hardware also uses this id (0x201 w/ len = 8)
  if (msg->addr == 0x201U) {
    // panda interceptor threshold needs to be equivalent to openpilot threshold to avoid controls mismatches
    // If thresholds are mismatched then it is possible for panda to see the gas fall and rise while openpilot is in the pre-enabled state
    // Threshold calculated from DBC gains: round(((83.3 / 0.253984064) + (83.3 / 0.126992032)) / 2) = 492
    const int honda_gas_interceptor_thrsld = 492;
    int gas_interceptor = HONDA_GET_INTERCEPTOR(msg);
    safety.gas_pressed = gas_interceptor > honda_gas_interceptor_thrsld;
    safety.gas_interceptor_prev = gas_interceptor;
  }

  if (!safety_setup.enable_gas_interceptor) {
    if (msg->addr == 0x17CU) {
      safety.gas_pressed = msg->data[0] != 0U;
    }
  }

  if (msg_matches(msg, 0x1FAU, 2U)) {
    // HONDA_ACCORD_9G_AU (SCM stand-down): stock-AEB flag lives at bit 43 on this platform
    // FORK(HONDA_ACCORD_9G_AU): the same bit in stock ACC mode, where the latch only reports (the fwd hook forwards 0x1FA regardless)
    bool honda_stock_aeb = (safety_setup.honda_elesys_scm_standdown || safety_setup.honda_elesys_stock_acc) ? GET_BIT(msg, 43U) : GET_BIT(msg, 29U);
    uint32_t honda_stock_brake = GET_BYTES_BE(msg, 0, 2) >> 6;

    if (safety_setup.honda_nidec_hybrid) {
      honda_stock_brake = (msg->data[6] << 2) | (msg->data[7] >> 6);
    }

    // Forward AEB when stock braking is higher than openpilot braking
    // only stop forwarding when AEB event is over
    // FORK(HONDA_ACCORD_9G_AU): brake320 raises openpilot's ceiling on this car to 320, the radar's own request ceiling,
    // so a CMBS brake at its ceiling is still >= anything openpilot can send, and is forwarded. A CMBS brake below
    // openpilot's (256-319 against up to 320) waits, with the radar's FCW/CHIME bits, while openpilot brakes harder;
    // openpilot's own 0x1FA carries the radar's FCW and CHIME then (brake_ceiling.py fcw_on_the_wire())
    safety.honda_fwd_brake = honda_stock_aeb && (safety.honda_fwd_brake || (honda_stock_brake >= safety.honda_brake));
  }
}

static bool honda_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits HONDA_BOSCH_LONG_LIMITS = {
    .max_accel = 200,   // accel is used for brakes
    .min_accel = -350,

    .max_gas = 2000,
    .inactive_gas = -30000,
  };

  const LongitudinalLimits HONDA_NIDEC_LONG_LIMITS = {
    .max_gas = 198,  // 0xc6
    .max_brake = safety_setup.honda_nidec_max_brake,  // FORK(HONDA_ACCORD_9G_AU): 255, or 320 on this car (brake320)

    .inactive_speed = 0,
  };

  bool tx = true;

  unsigned int bus_pt = honda_get_pt_bus();
  unsigned int bus_buttons = (safety_setup.honda_bosch_radarless) ? 2U : bus_pt;  // the camera controls ACC on radarless Bosch cars

  // FORK(HONDA_ACCORD_9G_AU): stock ACC mode lists the radar's 0x1FA and 0x30C for the relay check only
  // (HONDA_N_ELESYS_STOCK_ACC_RELAY_CHECK): OP never sends either, and the refused frame leaves honda_brake alone
  const bool elesys_stock_acc_relay_check_only = safety_setup.honda_elesys_stock_acc && ((msg->addr == 0x1FAU) || (msg->addr == 0x30CU));
  if (elesys_stock_acc_relay_check_only) {
    tx = false;
  }

  // ACC_HUD: safety check (nidec w/o pedal)
  if (msg_matches(msg, 0x30CU, bus_pt)) {
    uint32_t pcm_speed = GET_BYTES_BE(msg, 0, 2);
    int pcm_gas = (int)msg->data[2];

    const bool speed_violation = longitudinal_speed_checks((int)pcm_speed, HONDA_NIDEC_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks(pcm_gas, HONDA_NIDEC_LONG_LIMITS);
    // HONDA_ACCORD_9G_AU (SCM stand-down): allow pcm_gas=198 while braking (pcm_speed=0), matching the factory camera
    const bool elesys_braking_gas = safety_setup.honda_elesys_scm_standdown && (pcm_speed == 0U) && (pcm_gas == 198);
    bool violation = speed_violation || (gas_violation && !elesys_braking_gas);
    if (violation) {
      tx = false;
    }
  }

  // BRAKE: safety check (nidec)
  if (msg_matches(msg, 0x1FAU, bus_pt) && !elesys_stock_acc_relay_check_only) {  // FORK(HONDA_ACCORD_9G_AU)
    safety.honda_brake = GET_BYTES_BE(msg, 0, 2) >> 6;
    if (safety_setup.honda_nidec_hybrid) {
      safety.honda_brake = (msg->data[6] << 2) | (msg->data[7] >> 6);
    }
    if (longitudinal_brake_checks((int)safety.honda_brake, HONDA_NIDEC_LONG_LIMITS)) {
      tx = false;
    }
    if (safety.honda_fwd_brake) {
      tx = false;
    }

    // AEB: block all actuation. stock AEB messages are forwarded from the camera instead
    bool aeb_req = GET_BIT(msg, 29U);  // AEB_REQ_1
    bool aeb_req_2 = (msg->data[3] & 0x7U) != 0U;  // AEB_REQ_2
    bool aeb_status = (msg->data[5] & 0x3U) != 0U;  // AEB_STATUS
    if (aeb_req || aeb_req_2 || aeb_status) {
      tx = false;
    }
  }

  // BRAKE/GAS: safety check (bosch)
  if (msg_matches(msg, 0x1DFU, bus_pt)) {
    int accel = to_signed(GET_BYTES_BE(msg, 3, 2) >> 5, 11);

    int gas = to_signed(GET_BYTES_BE(msg, 0, 2), 16);

    const bool accel_violation = longitudinal_accel_checks(accel, HONDA_BOSCH_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks(gas, HONDA_BOSCH_LONG_LIMITS);

    // AEB: block all actuation
    const bool aeb_status = GET_BIT(msg, 33U);
    const bool aeb_prepare = GET_BIT(msg, 43U);
    const bool aeb_braking = GET_BIT(msg, 47U);
    bool violation = accel_violation || gas_violation || aeb_status || aeb_prepare || aeb_braking;
    if (violation) {
      tx = false;
    }
  }

  // ACCEL: safety check (radarless)
  if (msg_matches(msg, 0x1C8U, bus_pt)) {
    int accel = to_signed(GET_BYTES_BE(msg, 0, 2) >> 4, 12);

    const bool accel_violation = longitudinal_accel_checks(accel, HONDA_BOSCH_LONG_LIMITS);

    // AEB: block all actuation
    const bool aeb_status = GET_BIT(msg, 33U);
    const bool aeb_prepare = GET_BIT(msg, 43U);
    const bool aeb_braking = GET_BIT(msg, 47U);
    bool violation = accel_violation || aeb_status || aeb_prepare || aeb_braking;
    if (violation) {
      tx = false;
    }
  }

  // STEER: safety check
  if ((msg->addr == 0xE4U) || (msg->addr == 0x194U)) {
    if (!(safety.controls_allowed || safety.controls_allowed_lateral)) {
      bool steer_applied = (msg->data[0] | msg->data[1]) != 0U;
      if (steer_applied) {
        tx = false;
      }
    }
  }

  // Bosch supplemental control check
  if (msg->addr == 0xE5U) {
    if ((GET_BYTES_64_LE(msg, 0, 8) & 0x00FFFFFFFFFFFFFFULL) != 0x0000000010800004ULL) {
      tx = false;
    }
  }

  // FORCE CANCEL: safety check only relevant when spamming the cancel button in Bosch HW
  // ensuring that only the cancel button press is sent (VAL 2) when controls are off.
  // This avoids unintended engagements while still allowing resume spam
  if (msg_matches(msg, 0x296U, bus_buttons) && !safety.controls_allowed) {
    if (((msg->data[0] >> 5) & 0x7U) != 2U) {
      tx = false;
    }
  }

  // Only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == 0x18DAB0F1U) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // GAS: safety check (interceptor)
  if (msg->addr == 0x200U) {
    if (longitudinal_interceptor_checks(msg)) {
      tx = false;
    }
  }

  return tx;
}

static safety_config honda_nidec_init(uint16_t param) {
  // 0x1FA is dynamically forwarded based on stock AEB
  // 0xE4 is steering on all cars except CRV and RDX, 0x194 for CRV and RDX,
  // 0x1FA is brake control, 0x30C is acc hud, 0x33D is lkas hud
  static const CanMsg HONDA_N_TX_MSGS[] = {HONDA_N_COMMON_TX_MSGS};

  // HONDA_ACCORD_9G_AU (Elesys radar) stock-ACC stand-down. NOTE 0x33D (LKAS_HUD) is deliberately NOT here:
  // the stock camera keeps it and the panda forwards it, so openpilot never transmits it on this car.
  // SCM_BUTTONS on bus 2 is re-sent with MAIN_ON=0 to stand the stock ACC down. 0x500 is SP_HUD_STATUS,
  // a sunnypilot-only frame for an aftermarket module at the camera; no stock ECU sends or reads it, so
  // there is no relay to check. It goes on bus 0: on this car bus 2 is the radar branch, and the module
  // sits on the camera's bus with everything else.
  static const CanMsg HONDA_N_ELESYS_STANDDOWN_TX_MSGS[] = {
    HONDA_N_ELESYS_STANDDOWN_COMMON_TX_MSGS
  };

  // stand-down + comma pedal: same list plus GAS_COMMAND
  static const CanMsg HONDA_N_ELESYS_STANDDOWN_INTERCEPTOR_TX_MSGS[] = {
    HONDA_N_ELESYS_STANDDOWN_COMMON_TX_MSGS
    {0x200, 0, 6, .check_relay = false},
  };

  // FORK(BRAKE-SWITCH-MIRROR): the two above plus POWERTRAIN_DATA on bus 2, so only the mirror's own bit lets
  // openpilot send it. Not relay checked, like 0x1A6 on bus 2
  static CanMsg HONDA_N_ELESYS_STANDDOWN_MIRROR_TX_MSGS[] = {
    HONDA_N_ELESYS_STANDDOWN_COMMON_TX_MSGS
    {0x17C, 2, 8, .check_relay = false},
  };

  static CanMsg HONDA_N_ELESYS_STANDDOWN_MIRROR_INTERCEPTOR_TX_MSGS[] = {
    HONDA_N_ELESYS_STANDDOWN_COMMON_TX_MSGS
    {0x200, 0, 6, .check_relay = false},
    {0x17C, 2, 8, .check_relay = false},
  };

  static const CanMsg HONDA_N_INTERCEPTOR_TX_MSGS[] = {
    HONDA_N_COMMON_TX_MSGS
    {0x200, 0, 6, .check_relay = false},
  };

  // FORK(HONDA_ACCORD_9G_AU): stock ACC mode (ELESYS_STOCK_ACC). The car's own ACC (the Elesys radar on bus 2) does
  // gas and brake, so OP sends steering and SP_HUD_STATUS only: no 0x1FA, 0x30C, 0x200 or 0x1A6 on either bus, and
  // no 0x33D (the stock camera's, forwarded). Nothing on the car's side sends 0xE4 or 0x194, so the relay is checked
  // on the radar's own frames too (HONDA_N_ELESYS_STOCK_ACC_RELAY_CHECK).
  static const CanMsg HONDA_N_ELESYS_STOCK_ACC_TX_MSGS[] = {
    {0xE4,  0, 5, .check_relay = true},
    {0x194, 0, 4, .check_relay = true},
    {0x500, 0, 8, .check_relay = false},
    HONDA_N_ELESYS_STOCK_ACC_RELAY_CHECK
  };

  // FORK(HONDA_ACCORD_9G_AU): stand-down and stock ACC bits together: nothing OP may send, the relay check kept
  static const CanMsg HONDA_N_ELESYS_STOCK_ACC_CONFLICT_TX_MSGS[] = {
    HONDA_N_ELESYS_STOCK_ACC_RELAY_CHECK
  };

  const uint16_t HONDA_PARAM_NIDEC_ALT = 4;
  const uint16_t HONDA_PARAM_ELESYS_SCM_STANDDOWN = 32;
  const uint16_t HONDA_PARAM_ELESYS_STOCK_ACC = 64;  // FORK(HONDA_ACCORD_9G_AU)
  const uint16_t HONDA_PARAM_ELESYS_BRAKE_320 = 128;  // FORK(HONDA_ACCORD_9G_AU): brake320
  const uint16_t HONDA_PARAM_ELESYS_BRAKE_SWITCH_MIRROR = 256;  // FORK(BRAKE-SWITCH-MIRROR)

  const uint16_t HONDA_PARAM_SP_NIDEC_HYBRID = 1;
  const uint16_t HONDA_PARAM_GAS_INTERCEPTOR = 2;

  safety_setup.honda_hw = HONDA_NIDEC;
  safety_setup.honda_alt_brake_msg = false;
  safety_setup.honda_bosch_long = false;
  safety_setup.honda_bosch_radarless = false;
  safety_setup.honda_bosch_canfd = false;

  safety_config ret;

  bool enable_nidec_alt = GET_FLAG(param, HONDA_PARAM_NIDEC_ALT);
  // FORK(HONDA_ACCORD_9G_AU): stand-down and stock ACC together is not a valid input. Neither wins: no stand-down,
  // nothing transmitted, everything forwarded (the TX list at the end of this function), i.e. a stock car with CMBS.
  const bool elesys_scm_standdown_param = GET_FLAG(param, HONDA_PARAM_ELESYS_SCM_STANDDOWN);
  safety_setup.honda_elesys_stock_acc = GET_FLAG(param, HONDA_PARAM_ELESYS_STOCK_ACC);
  safety_setup.honda_elesys_scm_standdown = elesys_scm_standdown_param && !safety_setup.honda_elesys_stock_acc;
  // FORK(HONDA_ACCORD_9G_AU): brake320 (owner decision 2026-10-24). openpilot may brake to 320 counts, the Elesys radar's
  // own request ceiling, only on this car: the brake320 bit AND the stand-down, i.e. openpilot longitudinal on
  // HONDA_ACCORD_9G_AU (opendbc honda/interface.py sets both; stock ACC mode clears both, and so does the 32|64
  // conflict above). Any other param, every other Nidec and every Bosch init keep upstream's 255. The CarController's
  // ceiling is the same function of the same param (opendbc/sunnypilot/car/honda/brake_ceiling.py panda_max_brake()),
  // so openpilot never sends a 0x1FA this would refuse; a refused 0x1FA leaves a gap the VSA answers with BRAKE_ERROR.
  safety_setup.honda_nidec_max_brake = (GET_FLAG(param, HONDA_PARAM_ELESYS_BRAKE_320) && safety_setup.honda_elesys_scm_standdown) ? 320 : 255;
  // FORK(BRAKE-SWITCH-MIRROR): the bit AND the stand-down, like brake320. openpilot may send 0x17C on bus 2 (the TX
  // lists below) and the car's own is blocked to it (honda_nidec_fwd_hook), so the radar hears one 0x17C stream
  safety_setup.honda_elesys_brake_switch_mirror = GET_FLAG(param, HONDA_PARAM_ELESYS_BRAKE_SWITCH_MIRROR) && honda_elesys_scm_standdown;

  safety_setup.honda_nidec_hybrid = GET_FLAG(safety_setup.current_safety_param_sp, HONDA_PARAM_SP_NIDEC_HYBRID);
  safety_setup.enable_gas_interceptor = GET_FLAG(safety_setup.current_safety_param_sp, HONDA_PARAM_GAS_INTERCEPTOR);

  // FORK(HONDA_ACCORD_9G_AU): the gas interceptor is not used when OP is not controlling longitudinal (as Toyota's
  // stock longitudinal): no 0x201 RX check, gas from 0x17C, PCM-cruise engagement, 0x200 not allowed
  if (safety_setup.honda_elesys_stock_acc) {
    safety_setup.enable_gas_interceptor = false;
  }

  if (enable_nidec_alt) {
    // For Nidecs with main on signal on an alternate msg (missing 0x326)
    static const RxCheck honda_nidec_alt_rx_checks[] = {
      HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
    };

    SET_RX_CHECKS(honda_nidec_alt_rx_checks, ret);
  } else {
    // Nidec includes BRAKE_COMMAND
    static const RxCheck honda_nidec_common_rx_checks[] = {
      HONDA_COMMON_RX_CHECKS(0)
      {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
    };

    SET_RX_CHECKS(honda_nidec_common_rx_checks, ret);
  }

  if (honda_elesys_brake_switch_mirror) {
    SET_TX_MSGS(HONDA_N_ELESYS_STANDDOWN_MIRROR_TX_MSGS, ret);
  } else if (safety_setup.honda_elesys_scm_standdown) {
    SET_TX_MSGS(HONDA_N_ELESYS_STANDDOWN_TX_MSGS, ret);
  } else {
    SET_TX_MSGS(HONDA_N_TX_MSGS, ret);
  }

  if (safety_setup.enable_gas_interceptor) {
    if (enable_nidec_alt) {
      static const RxCheck honda_nidec_alt_interceptor_rx_checks[] = {
        HONDA_COMMON_NO_SCM_FEEDBACK_RX_CHECKS(0)
        {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
        HONDA_GAS_INTERCEPTOR_ADDR_CHECK
      };

      SET_RX_CHECKS(honda_nidec_alt_interceptor_rx_checks, ret);
    } else {
      static const RxCheck honda_nidec_common_interceptor_rx_checks[] = {
        HONDA_COMMON_RX_CHECKS(0)
        {.msg = {{0x1FA, 2, 8, 50U, .max_counter = 3U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // BRAKE_COMMAND
        HONDA_GAS_INTERCEPTOR_ADDR_CHECK
      };

      SET_RX_CHECKS(honda_nidec_common_interceptor_rx_checks, ret);
    }

    // HONDA_ACCORD_9G_AU: don't clobber the stand-down TX list when the pedal is also present
    if (honda_elesys_brake_switch_mirror) {
      SET_TX_MSGS(HONDA_N_ELESYS_STANDDOWN_MIRROR_INTERCEPTOR_TX_MSGS, ret);
    } else if (safety_setup.honda_elesys_scm_standdown) {
      SET_TX_MSGS(HONDA_N_ELESYS_STANDDOWN_INTERCEPTOR_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_N_INTERCEPTOR_TX_MSGS, ret);
    }
  }

  // FORK(HONDA_ACCORD_9G_AU): stock ACC mode, see HONDA_N_ELESYS_STOCK_ACC_TX_MSGS. With the stand-down bit also
  // set, transmit nothing at all, and keep the relay check. The 32|64 mapping rests on this list and on the override
  // at the end of honda_nidec_fwd_hook; clearing honda_elesys_scm_standdown above is defense in depth that no test
  // can observe through them. Review both together.
  if (safety_setup.honda_elesys_stock_acc) {
    if (elesys_scm_standdown_param) {
      SET_TX_MSGS(HONDA_N_ELESYS_STOCK_ACC_CONFLICT_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_N_ELESYS_STOCK_ACC_TX_MSGS, ret);
    }
  }

  return ret;
}

static safety_config honda_bosch_init(uint16_t param) {
  // Bosch
  static const CanMsg HONDA_BOSCH_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0xE5, 0, 8, .check_relay = true},
    {0x296, 1, 4, .check_relay = false},
    {0x33D, 0, 5, .check_relay = true},
    {0x33D, 0, 8, .check_relay = true},
    {0x33DA, 0, 5, .check_relay = true},
    {0x33DB, 0, 8, .check_relay = true},
  };

  // Bosch w/ gas and brakes
  static const CanMsg HONDA_BOSCH_LONG_TX_MSGS[] = {
    {0xE4, 1, 5, .check_relay = true},
    {0x1DF, 1, 8, .check_relay = true},
    {0x1EF, 1, 8, .check_relay = false},
    {0x1FA, 1, 8, .check_relay = false},
    {0x30C, 1, 8, .check_relay = false},
    {0x33D, 1, 5, .check_relay = true},
    {0x33D, 1, 8, .check_relay = true},
    {0x33DA, 1, 5, .check_relay = true},
    {0x33DB, 1, 8, .check_relay = true},
    {0x39F, 1, 8, .check_relay = false},
    {0x18DAB0F1, 1, 8, .check_relay = false},
  };

  // Bosch radarless
  static const CanMsg HONDA_RADARLESS_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x296, 2, 4, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
  };

  // Bosch radarless w/ gas and brakes
  static const CanMsg HONDA_RADARLESS_LONG_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x33D, 0, 8, .check_relay = true},
    {0x1C8, 0, 8, .check_relay = true},
    {0x30C, 0, 8, .check_relay = true},
  };

  static const CanMsg HONDA_CANFD_TX_MSGS[] = {
    {0xE4, 0, 5, .check_relay = true},
    {0x296, 0, 4, .check_relay = false},
    {0x33D, 0, 8, .check_relay = true},
  };

  const uint16_t HONDA_PARAM_ALT_BRAKE = 1;
  const uint16_t HONDA_PARAM_RADARLESS = 8;
  const uint16_t HONDA_PARAM_BOSCH_CANFD = 16;

  // Bosch radarless has the powertrain bus on bus 0
  static const RxCheck honda_bosch_pt0_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(0)
  };

  static const RxCheck honda_bosch_pt0_alt_brake_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(0)
    HONDA_ALT_BRAKE_ADDR_CHECK(0)
  };

  // Bosch has powertrain on bus 1, verified 0x1A6 does not exist
  static const RxCheck honda_bosch_pt1_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
  };

  static const RxCheck honda_bosch_pt1_alt_brake_rx_checks[] = {
    HONDA_COMMON_RX_CHECKS(1)
    HONDA_ALT_BRAKE_ADDR_CHECK(1)
  };

  safety_setup.honda_hw = HONDA_BOSCH;
  // FORK(HONDA_ACCORD_9G_AU): SafetySetup is not reset between modes; the tx and rx hooks are shared with Nidec
  safety_setup.honda_elesys_scm_standdown = false;
  safety_setup.honda_elesys_stock_acc = false;
  safety_setup.honda_nidec_max_brake = 255;  // FORK(HONDA_ACCORD_9G_AU): brake320 is Nidec-only; Bosch long's 0x1FA keeps 255
  honda_elesys_brake_switch_mirror = false;  // FORK(BRAKE-SWITCH-MIRROR)
  safety_setup.honda_bosch_radarless = GET_FLAG(param, HONDA_PARAM_RADARLESS);
  safety_setup.honda_bosch_canfd = GET_FLAG(param, HONDA_PARAM_BOSCH_CANFD);
  // Checking for alternate brake override from safety parameter
  safety_setup.honda_alt_brake_msg = GET_FLAG(param, HONDA_PARAM_ALT_BRAKE);

  // radar disabled so allow gas/brakes
#ifdef ALLOW_DEBUG
  const uint16_t HONDA_PARAM_BOSCH_LONG = 2;
  safety_setup.honda_bosch_long = GET_FLAG(param, HONDA_PARAM_BOSCH_LONG);
#endif

  safety_config ret;
  if (safety_setup.honda_bosch_radarless || safety_setup.honda_bosch_canfd) {
    if (safety_setup.honda_alt_brake_msg) {
      SET_RX_CHECKS(honda_bosch_pt0_alt_brake_rx_checks, ret);
    } else {
      SET_RX_CHECKS(honda_bosch_pt0_rx_checks, ret);
    }
  } else {
   if (safety_setup.honda_alt_brake_msg) {
     SET_RX_CHECKS(honda_bosch_pt1_alt_brake_rx_checks, ret);
   } else {
     SET_RX_CHECKS(honda_bosch_pt1_rx_checks, ret);
   }
  }

  if (safety_setup.honda_bosch_radarless) {
    if (safety_setup.honda_bosch_long) {
      SET_TX_MSGS(HONDA_RADARLESS_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_RADARLESS_TX_MSGS, ret);
    }
  } else if (safety_setup.honda_bosch_canfd) {
    SET_TX_MSGS(HONDA_CANFD_TX_MSGS, ret);
  } else {
    if (safety_setup.honda_bosch_long) {
      SET_TX_MSGS(HONDA_BOSCH_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HONDA_BOSCH_TX_MSGS, ret);
    }
  }
  return ret;
}

static bool honda_nidec_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    // forwarded if stock AEB is active
    bool is_brake_msg = addr == 0x1FA;
    block_msg = is_brake_msg && !safety.honda_fwd_brake;
  }

  // HONDA_ACCORD_9G_AU: block stock SCM_BUTTONS to the ACC radar; OP re-sends it on bus 2 with MAIN_ON=0
  // (master ACC switch off) so the radar stands the stock ACC down (stops the blocked ACC brake that trips
  // TSA). CMBS is independent of MAIN, so collision braking / FCW still work.
  if (safety_setup.honda_elesys_scm_standdown && (bus_num == 0) && (addr == 0x1A6)) {
    block_msg = true;
  }

  // FORK(BRAKE-SWITCH-MIRROR): block the car's POWERTRAIN_DATA to the radar; OP re-sends it on bus 2 with BRAKE_SWITCH
  // forced on while the brake lamps are lit. For the whole drive, not only while they are lit: the radar checks 0x17C's
  // COUNTER, which two interleaved streams would break
  if (honda_elesys_brake_switch_mirror && (bus_num == 0) && (addr == 0x17C)) {
    block_msg = true;
  }

  // FORK(HONDA_ACCORD_9G_AU): stock ACC mode blocks nothing. The radar's 0x1FA is the stock ACC's brake as well as
  // CMBS and its 0x30C is the stock ACC's gas (relay-checked on bus 0 with disable_static_blocking, so not statically
  // blocked either); the real 0x1A6 reaches the radar with the driver's MAIN_ON. Nothing may block 0x1FA here:
  // it would take the ACC's brake away too.
  if (safety_setup.honda_elesys_stock_acc) {
    block_msg = false;
  }

  return block_msg;
}

static const safety_hooks honda_nidec_hooks = {
  .init = honda_nidec_init,
  .rx = honda_rx_hook,
  .tx = honda_tx_hook,
  .fwd = honda_nidec_fwd_hook,
  .get_counter = honda_get_counter,
  .get_checksum = honda_get_checksum,
  .compute_checksum = honda_compute_checksum,
};

static const safety_hooks honda_bosch_hooks = {
  .init = honda_bosch_init,
  .rx = honda_rx_hook,
  .tx = honda_tx_hook,
  .get_counter = honda_get_counter,
  .get_checksum = honda_get_checksum,
  .compute_checksum = honda_compute_checksum,
};

#endif  // SAFETY_MODES_HONDA_H
