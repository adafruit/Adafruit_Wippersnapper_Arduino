/*!
 * @file src/components/digital/controller.cpp
 *
 * Controller for the digital.proto API
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "controller.h"
#include "../expander/controller.h"
#include "hardware.h"

/*!
    @brief  DigitalController constructor
*/
DigitalController::DigitalController() { _digital_model = new DigitalModel(); }

/*!
    @brief  DigitalController destructor
*/
DigitalController::~DigitalController() {
  RemoveAll();
  delete _digital_model;
}

/*!
    @brief  Removes every digital pin, as a checkin that applies its
            response in full re-adds them.
*/
void DigitalController::RemoveAll() {
  for (size_t i = 0; i < _pins_input.size(); i++)
    delete _pins_input[i];
  _pins_input.clear();
  for (size_t i = 0; i < _pins_output.size(); i++)
    delete _pins_output[i];
  _pins_output.clear();
}

/*!
    @brief  Set the maximum number of digital pins
    @param  max_digital_pins
            The maximum number of digital pins
*/
void DigitalController::SetMaxDigitalPins(uint8_t max_digital_pins) {
  _pins_input.reserve(max_digital_pins);
  _pins_output.reserve(max_digital_pins);
}

/*!
    @brief  Routes messages using the digital.proto API to the
            appropriate controller functions.
    @param  stream
            The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool DigitalController::Router(pb_istream_t *stream) {
  // Attempt to decode the Digital B2D envelope
  ws_digital_B2D b2d = ws_digital_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_digital_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[digital] ERROR: Unable to decode Digital B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_digital_B2D_add_tag ||
      b2d.which_payload == ws_digital_B2D_remove_tag ||
      b2d.which_payload == ws_digital_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_digital_tag);

  // Route based on payload type
  bool res = false;
  switch (b2d.which_payload) {
  case ws_digital_B2D_add_tag:
    res = Handle_Digital_Add(&b2d.payload.add);
    break;
  case ws_digital_B2D_write_tag:
    res = Handle_Digital_Write(&b2d.payload.write);
    break;
  case ws_digital_B2D_remove_tag:
    res = Handle_Digital_Remove(&b2d.payload.remove);
    break;
  case ws_digital_B2D_modify_tag: {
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
      (void)Handle_Digital_Remove(&m.remove);
    }
    res = Handle_Digital_Add(&m.add);
    break;
  }
  default:
    WS_DEBUG_PRINTLN("[digital] WARNING: Unsupported Digital payload");
    res = false;
    break;
  }

  return res;
}

/*!
    @brief  Removes every digital pin on an expander, before the expander
            is removed, as the pins hold its driver.
    @param  expander
            The expander being removed.
*/
void DigitalController::RemovePinsOn(ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins_output.size();) {
    if (_pins_output[i]->GetExpanderDriver() == expander) {
      delete _pins_output[i];
      _pins_output.erase(_pins_output.begin() + i);
    } else {
      i++;
    }
  }
  for (size_t i = 0; i < _pins_input.size();) {
    if (_pins_input[i]->GetExpanderDriver() == expander) {
      delete _pins_input[i];
      _pins_input.erase(_pins_input.begin() + i);
    } else {
      i++;
    }
  }
}

/*!
    @brief  Removes a pin from both vectors by pin number.
            Deletes the pin object (destructor deinits hardware).
    @param  pin_num
            The pin number to remove.
    @param  expander
            Pointer to the expander driver, or nullptr for native pins.
    @return True if the pin was found and removed.
*/
bool DigitalController::RemovePin(uint8_t pin_num, ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins_output.size(); i++) {
    if (_pins_output[i]->GetPinNum() == pin_num &&
        _pins_output[i]->GetExpanderDriver() == expander) {
      delete _pins_output[i];
      _pins_output.erase(_pins_output.begin() + i);
      return true;
    }
  }
  for (size_t i = 0; i < _pins_input.size(); i++) {
    if (_pins_input[i]->GetPinNum() == pin_num &&
        _pins_input[i]->GetExpanderDriver() == expander) {
      delete _pins_input[i];
      _pins_input.erase(_pins_input.begin() + i);
      return true;
    }
  }
  return false;
}

/*!
    @brief  Adds a digital pin to the controller
    @param  msg
            The DigitalAdd message.
    @return True if the digital pin was successfully added, False otherwise.
*/
bool DigitalController::Handle_Digital_Add(ws_digital_Add *msg) {
  WS_DEBUG_PRINTLN("[digital] Handle_Digital_Add MESSAGE...");
  uint8_t pin_num = 0;

  // Validate all fields of the digital pin add message before adding the pin
  if (msg->gpio_direction == ws_digital_Direction_D_UNSPECIFIED) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Invalid GPIO direction");
    return false;
  }
  // Output pins never hold a sample mode, only validate it for input pins
  if (msg->gpio_direction != ws_digital_Direction_D_OUTPUT) {
    if (msg->sample_mode == ws_digital_SampleMode_SM_UNSPECIFIED) {
      Ws->error_handler->publishComponentError(msg->pin, "Invalid sample mode");
      return false;
    }
    if (msg->sample_mode == ws_digital_SampleMode_SM_TIMER &&
        msg->period <= 0) {
      Ws->error_handler->publishComponentError(msg->pin,
                                               "Invalid period for timer mode");
      return false;
    }
  }

  // Resolve the pin number and owning expander driver (if any)
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin_num,
                                                &expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Unable to resolve pin name");
    return false;
  }

  // Reject a pull this platform's core can't set (e.g. a pull-down on
  // ESP8266), rather than leaving the pin silently floating
  bool is_output = (msg->gpio_direction == ws_digital_Direction_D_OUTPUT);
  if (!is_output &&
      !DigitalHardware::IsInputModeSupported(msg->gpio_direction)) {
    Ws->error_handler->publishComponentError(
        msg->pin, "Pull resistor not supported on this platform");
    return false;
  }

  // Remove existing pin if re-adding (destructor deinits hardware)
  RemovePin(pin_num, expander_drv);

  // Get the initial value from the write message (if present)
  bool initial_value = false;
  if (msg->has_write && msg->write.has_value) {
    initial_value = msg->write.value.value.bool_value;
  }

  // Initialize a new digital pin instance
  DigitalHardware *new_pin = new DigitalHardware(
      pin_num, msg->gpio_direction, msg->sample_mode, initial_value,
      (ulong)(msg->period * 1000.0f), expander_drv, msg->is_inverted);

  // Add the pin to the controller's list of pins
  if (msg->gpio_direction == ws_digital_Direction_D_INPUT ||
      msg->gpio_direction == ws_digital_Direction_D_INPUT_PULL_UP ||
      msg->gpio_direction == ws_digital_Direction_D_INPUT_PULL_DOWN) {
    _pins_input.push_back(new_pin);
  } else if (msg->gpio_direction == ws_digital_Direction_D_OUTPUT) {
    _pins_output.push_back(new_pin);
  }

  WS_DEBUG_PRINTLN("[digital] Added new pin:");
  WS_DEBUG_PRINT("Pin Name: ");
  WS_DEBUG_PRINTLNVAR(new_pin->GetPinNum());
  WS_DEBUG_PRINT("Direction: ");
  WS_DEBUG_PRINTLNVAR(new_pin->GetDirection());

  return true;
}

/*!
    @brief  Removes a digital pin from the controller, if it exists
    @param  msg
            The DigitalRemove message.
    @return True if the digital pin was successfully removed, False otherwise.
*/
bool DigitalController::Handle_Digital_Remove(ws_digital_Remove *msg) {
  uint8_t pin_num = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin_num,
                                                &expander_drv)) {
    WS_DEBUG_PRINTLN("[digital] ERROR: Unable to resolve pin name!");
    return false;
  }

  if (!RemovePin(pin_num, expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin, "Failed to find pin");
    return false;
  }

  WS_DEBUG_PRINT("[digital] Pin removed: ");
  WS_DEBUG_PRINTLNVAR(pin_num);
  return true;
}

/*!
    @brief  Get a pointer to a digital pin by pin number
    @param  pin_num
            The pin's number.
    @return Pointer to the digital pin, or nullptr if not found.
*/
DigitalHardware *DigitalController::GetPin(uint8_t pin_num,
                                           ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins_output.size(); i++) {
    if (_pins_output[i]->GetPinNum() == pin_num &&
        _pins_output[i]->GetExpanderDriver() == expander)
      return _pins_output[i];
  }
  for (size_t i = 0; i < _pins_input.size(); i++) {
    if (_pins_input[i]->GetPinNum() == pin_num &&
        _pins_input[i]->GetExpanderDriver() == expander)
      return _pins_input[i];
  }
  return nullptr;
}

/*!
    @brief  Reports whether a host-MCU pin is registered with this controller
            and, if so, its configured direction and current value. Lets other
            components (e.g. a display with a power-enable rail) detect
            pin-in-use conflicts without taking ownership of the pin.
    @param  pin_num    The pin's number.
    @param  direction  Out (optional): the pin's configured direction.
    @param  value      Out (optional): the pin's current value.
    @return True if the pin is registered with this controller, else False.
*/
bool DigitalController::QueryPinState(uint8_t pin_num,
                                      ws_digital_Direction *direction,
                                      bool *value) {
  DigitalHardware *pin = GetPin(pin_num, nullptr);
  if (!pin)
    return false;
  if (direction)
    *direction = pin->GetDirection();
  if (value)
    *value = pin->GetPinValue();
  return true;
}

/*!
    @brief  Reports whether a host-MCU pin is registered with this controller
            and, if so, its internal pull resistor direction. Used by the
            sleep controller to configure an ext0 wakeup pin's pull.
    @param  pin_num         The pin's number.
    @param  pull_direction  Out: D_INPUT_PULL_UP, D_INPUT_PULL_DOWN, or
                            D_INPUT (no pull).
    @return True if the pin is registered with this controller, else False.
*/
bool DigitalController::getPinPullDirection(
    uint8_t pin_num, ws_digital_Direction *pull_direction) {
  DigitalHardware *pin = GetPin(pin_num, nullptr);
  if (!pin)
    return false;
  if (pull_direction)
    *pull_direction = pin->getPullDirection();
  return true;
}

/*!
    @brief  Write a digital pin
    @param  msg
            Pointer to the Digital write message.
    @return True if the digital pin was successfully written.
*/
bool DigitalController::Handle_Digital_Write(ws_digital_Write *msg) {
  uint8_t pin_num = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin_num,
                                                &expander_drv)) {
    Ws->error_handler->publishComponentError(msg->pin,
                                             "Unable to resolve pin name");
    return false;
  }

  DigitalHardware *pin = GetPin(pin_num, expander_drv);
  if (!pin) {
    Ws->error_handler->publishComponentError(msg->pin, "Failed to find pin");
    return false;
  }

  if (pin->GetDirection() != ws_digital_Direction_D_OUTPUT) {
    Ws->error_handler->publishComponentError(
        msg->pin, "Requested pin is not a digital output pin");
    return false;
  }

  // Ensure the value type to write is boolean
  if (msg->value.which_value != ws_sensor_Event_bool_value_tag) {
    Ws->error_handler->publishComponentError(
        msg->pin, "Invalid value type for digital write, expected boolean");
    return false;
  }

  WS_DEBUG_PRINT("[digital] Writing: ");
  WS_DEBUG_PRINTVAR(msg->value.value.bool_value);
  WS_DEBUG_PRINT(" to Pin ");
  WS_DEBUG_PRINTLNVAR(pin->GetPinNum());

  pin->Write(msg->value.value.bool_value);
  return true;
}

/*!
    @brief  Encode and publish a pin event
    @param  pin
            Pointer to the digital pin hardware object.
    @param  pin_value
            The logical value to publish.
    @return True if the pin event was successfully encoded and published.
*/
bool DigitalController::EncodePublishPinEvent(DigitalHardware *pin,
                                              bool pin_value) {
  uint8_t pin_num = pin->GetPinNum();

  // Format pin name: expander pins use "EXP_0xNN_P", native pins use "DN"
  char c_pin_name[20];
  ExpanderHardware *expander = pin->GetExpanderDriver();
  if (expander != nullptr) {
    ExpanderHardware::FormatPinName(c_pin_name, sizeof(c_pin_name),
                                    expander->getAddress(), pin_num);
  } else {
    snprintf(c_pin_name, sizeof(c_pin_name), "D%d", pin_num);
  }

#ifndef ARDUINO_ARCH_ESP8266
  if (Ws->_sdCardV2->isModeOffline()) {
    if (!Ws->_sdCardV2->LogGPIOSensorEventToSD(pin_num, pin_value,
                                               ws_sensor_Type_T_BOOLEAN))
      return false;
  } else
#endif
  {
    WS_DEBUG_PRINT("[digital] Publish Event: ");
    WS_DEBUG_PRINTVAR(c_pin_name);
    WS_DEBUG_PRINT(" | value: ");
    WS_DEBUG_PRINTLNVAR(pin_value);

    if (!_digital_model->EncodeDigitalEvent(c_pin_name, pin_value)) {
      WS_DEBUG_PRINTLN("ERROR: Unable to encode DigitalEvent message!");
      return false;
    }

    if (!Ws->PublishD2b(ws_signal_DeviceToBroker_digital_tag,
                        _digital_model->GetDigitalD2B())) {
      WS_DEBUG_PRINTLN("[digital] ERROR: Unable to publish event message, "
                       "moving onto the next pin!");
      return false;
    }
    WS_DEBUG_PRINTLN("[digital] Published!")
  }

  return true;
}

/*!
    @brief  Notes the pin that woke the device from sleep, and the level that
            did. update() publishes that level before the pin's live value,
            as a short press is over by the time the device is online again.
            Kept until published: by pin number, as the checkin after a wake
            may re-add the pin.
    @param  pin_num
            The host-MCU pin that woke the device.
    @param  level
            The electrical level that woke it, True for HIGH.
*/
void DigitalController::SetWakeLevel(uint8_t pin_num, bool level) {
  _has_wake_level = true;
  _wake_pin = pin_num;
  _wake_level = level;
}

/*!
    @brief  Checks whether a pin woke the device and the level that did is
            not published yet.
    @param  pin
            Pointer to the digital pin hardware object.
    @return True if the level is still to be published for this pin.
*/
bool DigitalController::IsWakePin(DigitalHardware *pin) {
  return _has_wake_level && pin->GetExpanderDriver() == nullptr &&
         pin->GetPinNum() == _wake_pin;
}

/*!
    @brief  Iterates through the digital pins and updates their values
      (if necessary) and publishes the event to the broker.
    @param  force
            If true, forces a read on all pins regardless of timers/events.
*/
void DigitalController::update(bool force) {
  if (_has_wake_level) {
    // Nothing to publish if the wake pin isn't a digital input, e.g. it
    // belongs to an analog component or the last checkin removed it
    bool is_input = false;
    for (size_t i = 0; i < _pins_input.size(); i++)
      is_input = is_input || IsWakePin(_pins_input[i]);
    if (!is_input) {
      WS_DEBUG_PRINTLN("[digital] Wake pin is not a digital input, skipping");
      _has_wake_level = false;
    }
  }

  if (_pins_input.empty())
    return;

  for (size_t i = 0; i < _pins_input.size(); i++) {
    DigitalHardware *pin = _pins_input[i];

    if (IsWakePin(pin)) {
      // Publish the level that woke the device, then the live value below if
      // it has changed since
      bool wake_value = pin->GetLogicalValue(_wake_level);
      WS_DEBUG_PRINTLN("[digital] Publishing the level that woke the device");
      if (!EncodePublishPinEvent(pin, wake_value)) {
        WS_DEBUG_PRINTLN("[digital] ERROR: Unable to record wake level!");
        pin->ResetSendFlag(); // retried by the next update()
        continue;
      }
      _has_wake_level = false;
      pin->MarkSent(wake_value);
      if (pin->ReadValue() == wake_value)
        continue;
    } else if (force) {
      if (pin->DidReadSend())
        continue;
      pin->ReadValue();
    } else {
      bool changed;
      if (pin->GetSampleMode() == ws_digital_SampleMode_SM_EVENT)
        changed = pin->CheckEvent();
      else
        changed = pin->CheckTimer();
      if (!changed)
        continue;
    }

    // The value read above, so the value marked sent is the one published
    bool value = pin->GetPinValue();
    if (!EncodePublishPinEvent(pin, value)) {
      WS_DEBUG_PRINTLN("[digital] ERROR: Unable to record pin value!");
      pin->ResetSendFlag();
      continue;
    }
    pin->MarkSent(value);
  }
}

/*!
    @brief  SLEEP MODE: Checks if all digital input pins have been read and
   their values sent, and the level that woke the device too.
    @return True if all pins have been read and sent, False otherwise.
*/
bool DigitalController::UpdateComplete() {
  // update() publishes it, or drops it if the pin isn't a digital input
  if (_has_wake_level)
    return false;
  for (size_t i = 0; i < _pins_input.size(); i++) {
    if (!_pins_input[i]->DidReadSend())
      return false;
  }
  return true;
}

/*!
    @brief  SLEEP MODE: Resets all digital input pins' did_read_send flags to
   false.
*/
void DigitalController::ResetFlags() {
  for (size_t i = 0; i < _pins_input.size(); i++) {
    _pins_input[i]->ResetSendFlag();
  }
}
