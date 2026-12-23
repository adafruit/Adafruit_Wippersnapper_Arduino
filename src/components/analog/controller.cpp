/*!
 * @file src/components/analog/controller.cpp
 *
 * Controller for the analog.proto API
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2024-2026 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "controller.h"
#include "../expander/controller.h"
#include "hardware.h"

namespace {
/*!
    @brief  Reports an analog pin error. In offline (SD card) mode there is
            no broker, so the error is only printed to the debug serial.
            Otherwise, it is published to the broker via the error handler
            (which also prints it).
    @param  pin_name
            The name of the pin that the error occurred on.
    @param  error_msg
            The error message.
    @return Always false, so callers can `return reportPinError(...)` from
            a failing handler.
*/
bool reportPinError(const char *pin_name, const char *error_msg) {
#ifndef ARDUINO_ARCH_ESP8266
  if (Ws->_sdCardV2->isModeOffline()) {
    WS_DEBUG_PRINT("[analog] ERROR on ");
    WS_DEBUG_PRINTVAR(pin_name);
    WS_DEBUG_PRINT(": ");
    WS_DEBUG_PRINTLNVAR(error_msg);
    return false;
  }
#endif

  Ws->error_handler->publishComponentError(pin_name, error_msg);
  return false;
}
} // namespace

/*!
    @brief  Analog controller constructor
*/
AnalogController::AnalogController() {
  _analog_model = new AnalogModel();
  _mcu_ref_voltage = DEFAULT_MCU_VREF;
}

/*!
    @brief  Analog controller destructor
*/
AnalogController::~AnalogController() {
  RemoveAll();
  delete _analog_model;
}

/*!
    @brief  Removes every analog pin, as a checkin that applies its
            response in full re-adds them.
*/
void AnalogController::RemoveAll() {
  for (size_t i = 0; i < _pins.size(); i++)
    delete _pins[i];
  _pins.clear();
}

/*!
    @brief  Set the reference voltage for the analog pins
    @param  voltage
            The reference voltage.
*/
void AnalogController::SetRefVoltage(float voltage) {
  _mcu_ref_voltage = voltage;
}

/*!
    @brief  Allocate memory for the total number of analog pins.
    @param  max_analog_pins
            The hardware's maximum number of analog pins.
*/
void AnalogController::SetMaxAnalogPins(uint8_t max_analog_pins) {
  _pins.reserve(max_analog_pins);
}

/*!
    @brief  Routes messages using the analog.proto API to the
            appropriate controller functions.
    @param  stream
            The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool AnalogController::Router(pb_istream_t *stream) {
  // Attempt to decode the Analog B2D envelope
  ws_analog_B2D b2d = ws_analog_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_analog_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[analog] ERROR: Unable to decode Analog B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_analog_B2D_add_tag ||
      b2d.which_payload == ws_analog_B2D_remove_tag ||
      b2d.which_payload == ws_analog_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_analog_tag);

  // Route based on payload type
  bool res = false;
  switch (b2d.which_payload) {
  case ws_analog_B2D_add_tag:
    res = Handle_Analog_Add(&b2d.payload.add);
    break;
  case ws_analog_B2D_remove_tag:
    res = Handle_Analog_Remove(&b2d.payload.remove);
    break;
  case ws_analog_B2D_modify_tag: {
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
      (void)Handle_Analog_Remove(&m.remove);
    }
    res = Handle_Analog_Add(&m.add);
    break;
  }
  default:
    WS_DEBUG_PRINTLN("[analog] WARNING: Unsupported Analog payload");
    res = false;
    break;
  }

  return res;
}

/*!
    @brief  Removes every analog pin on an expander, before the expander is
            removed, as the pins hold its driver.
    @param  expander
            The expander being removed.
*/
void AnalogController::RemovePinsOn(ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins.size();) {
    if (_pins[i]->getExpander() == expander) {
      delete _pins[i];
      _pins.erase(_pins.begin() + i);
    } else {
      i++;
    }
  }
}

/*!
    @brief  Removes a pin from the vector by pin number.
            Deletes the pin object (destructor deinits hardware).
    @param  pin_num
            The pin number to remove.
    @return True if the pin was found and removed.
*/
bool AnalogController::RemovePin(uint8_t pin_num, ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins.size(); i++) {
    if (_pins[i]->getPinNum() == pin_num &&
        _pins[i]->getExpander() == expander) {
      delete _pins[i];
      _pins.erase(_pins.begin() + i);
      return true;
    }
  }
  return false;
}

/*!
    @brief  Get a pointer to an analog pin by pin number.
    @param  pin_num
            The pin's number.
    @return Pointer to the analog pin, or nullptr if not found.
*/
AnalogHardware *AnalogController::GetPin(uint8_t pin_num,
                                         ExpanderHardware *expander) {
  for (size_t i = 0; i < _pins.size(); i++) {
    if (_pins[i]->getPinNum() == pin_num && _pins[i]->getExpander() == expander)
      return _pins[i];
  }
  return nullptr;
}

/*!
    @brief  Reports whether a host-MCU pin is registered with this controller
            and, if so, its internal pull resistor direction. Used by the
            sleep controller to configure an ext0 wakeup pin's pull.
    @param  pin_num         The pin's number.
    @param  pull_direction  Out: always D_INPUT (analog pins have no pull).
    @return True if the pin is registered with this controller, else False.
*/
bool AnalogController::getPinPullDirection(
    uint8_t pin_num, ws_digital_Direction *pull_direction) {
  AnalogHardware *pin = GetPin(pin_num, nullptr);
  if (!pin)
    return false;
  if (pull_direction)
    *pull_direction = pin->getPullDirection();
  return true;
}

/*!
    @brief  Handles an AnalogAdd message from the broker and adds a
            new analog pin to the controller.
    @param  msg
            The AnalogAdd message.
    @return True if the pin was successfully added, False otherwise.
*/
bool AnalogController::Handle_Analog_Add(ws_analog_Add *msg) {
  WS_DEBUG_PRINTLN("[analog] Handle_Analog_Add MESSAGE...");
  uint8_t pin_num = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin_num,
                                                &expander_drv)) {
    return reportPinError(msg->pin, "Unable to resolve pin name");
  }

  // Validate the read mode
  if (msg->read_mode != ws_sensor_Type_T_RAW &&
      msg->read_mode != ws_sensor_Type_T_VOLTAGE) {
    return reportPinError(msg->pin, "Invalid read mode");
  }
  // Validate the sample mode
  if (msg->sample_mode != ws_analog_SampleMode_SM_TIMER &&
      msg->sample_mode != ws_analog_SampleMode_SM_EVENT) {
    return reportPinError(msg->pin, "Invalid sample mode");
  }

  // If pin is being updated, remove the existing pin first
  RemovePin(pin_num, expander_drv);

  // Native MCU pins use the MCU's reference voltage; expander ADC pins carry
  // their own reference voltage in the message.
  float ref_voltage = _mcu_ref_voltage;
  if (expander_drv != nullptr) {
    ref_voltage = msg->ref_voltage;
  }

  // Create a new analog input pin
  AnalogHardware *new_pin = new AnalogHardware(
      msg->pin, pin_num, msg->read_mode, msg->sample_mode,
      (ulong)(msg->period * 1000.0f), ref_voltage, expander_drv);

  // Add the pin to the controller's list
  _pins.push_back(new_pin);

  // Print out the pin's details
  WS_DEBUG_PRINTLN("[analog] Added new pin:");
  WS_DEBUG_PRINT("Pin Name: ");
  WS_DEBUG_PRINTLNVAR(new_pin->getPinName());
  WS_DEBUG_PRINT("Period: ");
  WS_DEBUG_PRINTLNVAR(msg->period * 1000.0f);
  WS_DEBUG_PRINT("Read Mode: ");
  ws_sensor_Type pin_read_mode = new_pin->getReadMode();
  WS_DEBUG_PRINTLNVAR(pin_read_mode);

  return true;
}

/*!
    @brief  Handles an AnalogRemove message from the broker and removes
            the requested analog pin from the controller.
    @param  msg
            The AnalogRemove message.
    @return True if the pin was successfully removed, False otherwise.
*/
bool AnalogController::Handle_Analog_Remove(ws_analog_Remove *msg) {
  uint8_t pin_num = 0;
  ExpanderHardware *expander_drv = nullptr;
  if (!Ws->_expander_controller->ResolvePinName(msg->pin, pin_num,
                                                &expander_drv)) {
    return reportPinError(msg->pin, "Unable to resolve pin name");
  }

  if (!RemovePin(pin_num, expander_drv)) {
    return reportPinError(msg->pin, "Failed to find pin");
  }

  WS_DEBUG_PRINT("[analog] Removed pin: ");
  WS_DEBUG_PRINTLNVAR(msg->pin);
  return true;
}

/*!
    @brief  Encodes and publishes an AnalogEvent message to the broker
            or logs to SD card if offline.
    @param  pin
            Pointer to the analog pin hardware object.
    @return True if the message was successfully recorded.
*/
bool AnalogController::EncodePublishPinEvent(AnalogHardware *pin) {
  float value = pin->getValue();
  ws_sensor_Type read_type = pin->getReadMode();
  uint8_t pin_num = pin->getPinNum();
  char c_pin_name[20];
  ExpanderHardware *expander = pin->getExpander();
  if (expander != nullptr) {
    ExpanderHardware::FormatPinName(c_pin_name, sizeof(c_pin_name),
                                    expander->getAddress(), pin_num);
  } else {
    snprintf(c_pin_name, sizeof(c_pin_name), "A%d", pin_num);
  }

#ifndef ARDUINO_ARCH_ESP8266
  if (Ws->_sdCardV2->isModeOffline()) {
    return Ws->_sdCardV2->LogGPIOSensorEventToSD(c_pin_name, value, read_type);
  }
#endif

  if (read_type == ws_sensor_Type_T_RAW) {
    if (!_analog_model->EncodeAnalogEventRaw(c_pin_name, value)) {
      WS_DEBUG_PRINTLN("ERROR: Unable to encode Analog raw adc message!");
      return false;
    }
  } else if (read_type == ws_sensor_Type_T_VOLTAGE) {
    if (!_analog_model->EncodeAnalogEventVoltage(c_pin_name, value)) {
      WS_DEBUG_PRINTLN("ERROR: Unable to encode Analog voltage message!");
      return false;
    }
  } else {
    return reportPinError(c_pin_name, "Invalid read type specified!");
  }

  // Publish the Analog message to the broker
  WS_DEBUG_PRINT("Publishing AnalogEvent...");
  if (!Ws->PublishD2b(ws_signal_DeviceToBroker_analog_tag,
                      _analog_model->GetAnalogD2b())) {
    WS_DEBUG_PRINTLN("ERROR: Unable to publish analog voltage event message, "
                     "moving onto the next pin!");
    return false;
  }
  WS_DEBUG_PRINTLN("Published!");

  return true;
}

/*!
    @brief  Update/polling loop for the Analog controller.
    @param  force
            If true, forces a read on all pins regardless of period.
*/
void AnalogController::update(bool force) {
  // Bail-out if the vector is empty
  if (_pins.empty())
    return;

  for (size_t i = 0; i < _pins.size(); i++) {
    AnalogHardware *pin = _pins[i];
    ws_sensor_Type read_mode = pin->getReadMode();
    bool invalid_read_type = read_mode != ws_sensor_Type_T_RAW &&
                             read_mode != ws_sensor_Type_T_VOLTAGE;

    // Is the pin ready for a new reading?
    if (!force) {
      bool ready;
      if (pin->getSampleMode() == ws_analog_SampleMode_SM_EVENT) {
        ready = pin->checkEvent();
      } else {
        ready = pin->checkTimer();
      }
      if (!ready)
        continue;
    } else {
      // Sleep wake - force a new reading
      if (pin->didReadSend())
        continue;
      pin->readValue();
    }

    if (!EncodePublishPinEvent(pin)) {
      if (!invalid_read_type) {
        reportPinError(pin->getPinName(), "Unable to record pin value!");
      }
      pin->resetSendFlag();
      continue;
    }
    pin->markSent();
  }
}

/*!
    @brief  Checks if all analog pins have been read and their values sent.
    @return True if all pins have been read and sent, False otherwise.
*/
bool AnalogController::UpdateComplete() {
  for (size_t i = 0; i < _pins.size(); i++) {
    if (!_pins[i]->didReadSend()) {
      return false;
    }
  }
  return true;
}

/*!
    @brief  Resets all analog pins' did_read_send flags to false.
*/
void AnalogController::ResetFlags() {
  for (size_t i = 0; i < _pins.size(); i++) {
    _pins[i]->resetSendFlag();
  }
}
