/*!
 * @file src/components/pwm/controller.cpp
 *
 * Controller for the pwm API
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025-2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "controller.h"
#include "../expander/controller.h"

#ifdef ARDUINO_ARCH_ESP32
static constexpr int32_t PWM_MAX_RESOLUTION_BITS =
    20; ///< Deepest ESP32 LEDC timer, in bits (S2/S3/Cx stop at 14, and their
        ///< ledcAttach() rejects more)
#endif

/*!
    @brief  Ctor for PWMController.
*/
PWMController::PWMController() { _pwm_model = new PWMModel(); }

/*!
    @brief  Dtor for PWMController.
*/
PWMController::~PWMController() {
  RemoveAll();
  delete _pwm_model;
}

/*!
    @brief  Removes every PWM pin, as a checkin that applies its
            response in full re-adds them.
*/
void PWMController::RemoveAll() {
  for (size_t i = 0; i < _pins.size(); i++) {
    _pins[i]->detach();
    delete _pins[i];
  }
  _pins.clear();
}

/*!
    @brief  Routes messages using the pwm.proto API to the
            appropriate controller functions.
    @param  stream
            The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool PWMController::Router(pb_istream_t *stream) {
  // Attempt to decode the PWM B2D envelope
  ws_pwm_B2D b2d = ws_pwm_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_pwm_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[pwm] ERROR: Unable to decode PWM B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_pwm_B2D_add_tag ||
      b2d.which_payload == ws_pwm_B2D_remove_tag ||
      b2d.which_payload == ws_pwm_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_pwm_tag);

  // Route based on payload type
  bool res = false;
  switch (b2d.which_payload) {
  case ws_pwm_B2D_add_tag:
    res = Handle_PWM_Add(&b2d.payload.add);
    break;
  case ws_pwm_B2D_remove_tag:
    res = Handle_PWM_Remove(&b2d.payload.remove);
    break;
  case ws_pwm_B2D_modify_tag: {
    // Modify = Remove the old component, then Add the new one. Bail before
    // removing anything if there is no Add to replace it with.
    auto &m = b2d.payload.modify;
    if (!m.has_add) {
      Ws->error_handler->publishComponentError(
          m.has_remove ? m.remove.pin : "",
          "Modify requires an Add, nothing was removed");
      res = false;
      break;
    }
    if (m.has_remove) {
      (void)Handle_PWM_Remove(&m.remove);
    }
    res = Handle_PWM_Add(&m.add);
    break;
  }
  case ws_pwm_B2D_write_tag:
    res = Handle_PWM_Write(&b2d.payload.write);
    break;
  default:
    WS_DEBUG_PRINTLN("[pwm] WARNING: Unsupported PWM payload");
    res = false;
    break;
  }

  return res;
}

/*!
    @brief  Handles the PWM_Add message.
    @param  msg The PWMAdd message.
    @return True if the message was handled successfully, false otherwise.
*/
bool PWMController::Handle_PWM_Add(ws_pwm_Add *msg) {
  if (msg->frequency <= 0) {
    Ws->error_handler->publishComponentError(msg->pin, "Invalid PWM frequency");
    return false;
  }
#ifdef ARDUINO_ARCH_ESP32
  // Only ESP32 LEDC uses Add.resolution (the timer's bit depth); other cores
  // run at their own analogWrite() resolution and ignore it, so a zero there
  // mustn't fail the Add
  if (msg->resolution <= 0 || msg->resolution > PWM_MAX_RESOLUTION_BITS) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Invalid PWM resolution");
    return false;
  }
#endif

  uint8_t pin = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin, &expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Unable to resolve pin name");
    return false;
  }

  // If pin already exists, remove it before re-adding (for updates)
  if (GetPin(pin, expander_drv) != nullptr) {
    RemovePin(pin, expander_drv);
  }

  PWMHardware *new_pin = new PWMHardware();
  bool did_attach =
      new_pin->attach(pin, (uint32_t)msg->frequency, (uint32_t)msg->resolution,
                      msg->is_inverted, expander_drv);
  if (!did_attach) {
    Ws->error_handler->publishComponentError(msg->pin, "Failed to attach pin");
    delete new_pin;
    return false;
  }
  _pins.push_back(new_pin);

  WS_DEBUG_PRINT("[pwm] Attached pin: ");
  WS_DEBUG_PRINTVAR(msg->pin);

  // Handle optional initial write
  if (msg->has_write) {
    WS_DEBUG_PRINTLN("[pwm] Processing initial write...");
    if (!new_pin->write(&msg->write)) {
      Ws->error_handler->publishComponentError(msg->pin,
                                               "Failed to write to pin");
      return false;
    }
  }
  return true;
}

/*!
    @brief  Handles the PWM_Remove message.
    @param  msg The PWMRemove message.
    @return True if the message was handled successfully, false otherwise.
*/
bool PWMController::Handle_PWM_Remove(ws_pwm_Remove *msg) {
  uint8_t pin = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin, &expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Unable to resolve pin name");
    return false;
  }

  if (!RemovePin(pin, expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin, "Failed to find pin");
    return false;
  }

  WS_DEBUG_PRINT("[pwm] Removed pin: ");
  WS_DEBUG_PRINTVAR(msg->pin);
  return true;
}

/*!
    @brief  Removes every PWM pin on an expander, before the expander is
            removed, as the pins hold its driver.
    @param  expander
            The expander being removed.
*/
void PWMController::RemovePinsOn(ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins.size();) {
    if (_pins[i]->GetExpanderDriver() == expander) {
      _pins[i]->detach();
      delete _pins[i];
      _pins.erase(_pins.begin() + i);
    } else {
      i++;
    }
  }
}

/*!
    @brief  Removes a pin from the vector by pin number.
            Detaches and deletes the pin object, freeing the hardware resource.
    @param  pin The pin number to remove.
    @return True if the pin was found and removed, False otherwise.
*/
bool PWMController::RemovePin(uint8_t pin, ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins.size(); i++) {
    if (_pins[i]->GetPin() == pin &&
        _pins[i]->GetExpanderDriver() == expander) {
      _pins[i]->detach();
      delete _pins[i];
      _pins.erase(_pins.begin() + i);
      return true;
    }
  }
  return false;
}

/*!
    @brief  Get a pointer to a PWM pin by pin number.
    @param  pin The pin number to search for.
    @return Pointer to the PWM hardware object, or nullptr if not found.
*/
PWMHardware *PWMController::GetPin(uint8_t pin, ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins.size(); i++) {
    if (_pins[i]->GetPin() == pin && _pins[i]->GetExpanderDriver() == expander)
      return _pins[i];
  }
  return nullptr;
}

/*!
    @brief  Handles the PWM_Write message.
    @param  msg The PWMWrite message.
    @return True if the message was handled successfully, false otherwise.
*/
bool PWMController::Handle_PWM_Write(ws_pwm_Write *msg) {
  uint8_t pin = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin, &expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Unable to resolve pin name");
    return false;
  }

  PWMHardware *hw = GetPin(pin, expander_drv);
  if (hw == nullptr) {
    Ws->error_handler->publishComponentError(msg->pin, "Failed to find pin");
    return false;
  }

  if (!hw->write(msg)) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Failed to write to pin");
    return false;
  }

  WS_DEBUG_PRINT("[pwm] Wrote to pin: ");
  WS_DEBUG_PRINTVAR(msg->pin);
  WS_DEBUG_PRINT("[pwm] Message type: ");
  WS_DEBUG_PRINTVAR(msg->which_payload);
  WS_DEBUG_PRINT("[pwm] Payload value: ");
  if (msg->which_payload == ws_pwm_Write_duty_cycle_tag) {
    WS_DEBUG_PRINTVAR(msg->payload.duty_cycle);
  } else if (msg->which_payload == ws_pwm_Write_frequency_tag) {
    WS_DEBUG_PRINTVAR(msg->payload.frequency);
  }
  WS_DEBUG_PRINTLN("");

  return true;
}