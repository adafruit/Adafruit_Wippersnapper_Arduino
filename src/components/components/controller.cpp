/*!
 * @file src/components/components/controller.cpp
 *
 * Controller for the components.proto API, applies bulk component messages
 * during checkin and/or at runtime.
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
#include <new>

/*!
    @brief  ComponentsController constructor
*/
ComponentsController::ComponentsController() {}

/*!
    @brief  ComponentsController destructor
*/
ComponentsController::~ComponentsController() { delete _display_add; }

/*!
    @brief  Routes a runtime components.B2D message. Only stores a
            components.Add, update() applies it outside the MQTT callback.
    @param  stream
            Incoming data stream positioned at the components.B2D message.
    @returns True if the message was stored, False otherwise.
*/
bool ComponentsController::router(pb_istream_t *stream) {
  // Publishing here can consume another packet's reply (#1066): failures are
  // recorded in _router_error and published by update()
  // Copy before decoding, decoding the envelope consumes the stream
  pb_istream_t raw = *stream;
  // No callbacks set: nanopb skips the Add's repeated fields, only
  // which_payload is read here
  ws_components_B2D b2d = ws_components_B2D_init_zero;
  if (!pb_decode(stream, ws_components_B2D_fields, &b2d)) {
    WS_DEBUG_PRINT("[components] ERROR: Unable to decode components B2D: ");
    WS_DEBUG_PRINTLNVAR(PB_GET_ERROR(stream));
    _router_error = "[components] ERROR: Unable to decode components B2D";
    return false;
  }
  if (b2d.which_payload != ws_components_B2D_add_tag) {
    _router_error = "[components] ERROR: Unsupported components B2D payload";
    WS_DEBUG_PRINTLNVAR(_router_error);
    return false;
  }
  if (_pending_adds.size() >= WS_COMPONENTS_MAX_PENDING_ADDS) {
    _router_error = "[components] ERROR: Too many pending component adds, "
                    "dropped a components Add";
    WS_DEBUG_PRINTLNVAR(_router_error);
    return false;
  }
  // Store the raw message, update() applies it outside the MQTT callback
  _pending_adds.emplace_back(raw.bytes_left);
  std::vector<uint8_t> &msg = _pending_adds.back();
  if (!pb_read(&raw, msg.data(), msg.size())) {
    _pending_adds.pop_back();
    _router_error = "[components] ERROR: Unable to store a components Add";
    WS_DEBUG_PRINTLNVAR(_router_error);
    return false;
  }
  return true;
}

/*!
    @brief  Applies the components.Add messages stored by router(). Returns
            at once if there are none.
*/
void ComponentsController::update() {
  if (_pending_adds.empty() && _router_error == nullptr)
    return;

  // Publish a message router() rejected. Cleared first: publishing may
  // process packets, and router() may record a new failure meanwhile.
  if (_router_error != nullptr) {
    const char *router_error = _router_error;
    _router_error = nullptr;
    Ws->error_handler->publishDeviceError(router_error);
  }
  if (_pending_adds.empty())
    return;

  // Take the queue: a handler may publish and process packets, and router()
  // must not grow the vector being iterated. Adds received meanwhile wait for
  // the next update(). The local vector frees the buffers on return.
  std::vector<std::vector<uint8_t>> adds;
  adds.swap(_pending_adds);

  for (size_t i = 0; i < adds.size(); i++) {
    WS_DEBUG_PRINTLN("[components] Adding components");
    beginAdds(nullptr);
    // Expanders first, the pins on them decode before them on the wire
    pb_istream_t expanders_stream =
        pb_istream_from_buffer(adds[i].data(), adds[i].size());
    pb_istream_t others_stream =
        pb_istream_from_buffer(adds[i].data(), adds[i].size());
    if (!(decodeAdds(&expanders_stream, ADDS_PASS_EXPANDERS) &&
          decodeAdds(&others_stream, ADDS_PASS_OTHERS))) {
      const char *decode_error = "[components] ERROR: Unable to decode "
                                 "component adds, some were not applied";
      WS_DEBUG_PRINTLNVAR(decode_error);
      Ws->error_handler->publishDeviceError(decode_error);
    }
    // A failed handler also publishes its own component error, this reports
    // the batch, including adds that failed to decode
    if (_failed_adds > 0) {
      char failed_error[64];
      snprintf(failed_error, sizeof(failed_error),
               "[components] ERROR: %u of %u component adds failed",
               (unsigned)_failed_adds, (unsigned)_total_adds);
      WS_DEBUG_PRINTLNVAR(failed_error);
      Ws->error_handler->publishDeviceError(failed_error);
    }
    endAdds();
  }
  _pass = ADDS_PASS_ALL;
}

/*!
    @brief  Returns whether router() has stored a components.Add that
            update() has not applied yet.
    @returns True if a components.Add is pending, False otherwise.
*/
bool ComponentsController::hasPendingAdds() { return !_pending_adds.empty(); }

/*!
    @brief  Starts applying a components.Add, resetting the add counters.
    @param  checkin
            Checkin reconciling the adds against earlier responses, or
            nullptr for a runtime components.Add.
*/
void ComponentsController::beginAdds(CheckinModel *checkin) {
  _checkin = checkin;
  _total_adds = 0;
  _failed_adds = 0;
}

/*!
    @brief  Sets the decode callbacks of a components.Add for the current
            pass. Call from a pre-decode (MSG_W_CB) callback, before nanopb
            decodes the Add.
    @param  add
            The components.Add nanopb is about to decode into.
    @param  pass
            Which component adds to apply.
*/
void ComponentsController::wireAddCallbacks(ws_components_Add *add,
                                            AddsPass pass) {
  // Expanders first: the pins on them need them to exist
  if (pass != ADDS_PASS_OTHERS) {
    add->expander_adds.funcs.decode = &cbExpanderAdds;
    add->expander_adds.arg = this;
  }
  if (pass == ADDS_PASS_EXPANDERS)
    return;

  // Set up callbacks for the other component types
  add->digital_adds.funcs.decode = &cbDigitalAdds;
  add->digital_adds.arg = this;

  add->analog_adds.funcs.decode = &cbAnalogAdds;
  add->analog_adds.arg = this;

  add->servo_adds.funcs.decode = &cbServoAdds;
  add->servo_adds.arg = this;

  add->pwm_adds.funcs.decode = &cbPWMAdds;
  add->pwm_adds.arg = this;

  add->pixels_adds.funcs.decode = &cbPixelsAdds;
  add->pixels_adds.arg = this;

  add->ds18x20_adds.funcs.decode = &cbDs18x20Adds;
  add->ds18x20_adds.arg = this;

  add->uart_adds.funcs.decode = &cbUartAdds;
  add->uart_adds.arg = this;

  add->i2c_adds.funcs.decode = &cbI2cAdds;
  add->i2c_adds.arg = this;

  add->telemetry_adds.funcs.decode = &cbTelemetryAdds;
  add->telemetry_adds.arg = this;

  add->display_adds.funcs.decode = &cbDisplayAdds;
  add->display_adds.arg = this;
}

/*!
    @brief  Finishes applying a components.Add, forgetting the checkin
            passed to beginAdds() so no pointer to it outlives the decode,
            and frees the display add decode buffer. The add counters are
            kept for getTotalAdds()/getFailedAdds().
*/
void ComponentsController::endAdds() {
  _checkin = nullptr;
  delete _display_add;
  _display_add = nullptr;
}

/*!
    @brief  Returns the number of component adds seen since beginAdds().
    @returns Total component adds.
*/
uint16_t ComponentsController::getTotalAdds() { return _total_adds; }

/*!
    @brief  Returns the number of component adds that failed since
            beginAdds().
    @returns Failed component adds.
*/
uint16_t ComponentsController::getFailedAdds() { return _failed_adds; }

/*!
    @brief  Decodes a stored runtime components.B2D message once, applying
            the component adds selected by pass.
    @param  stream
            Copy of the stored message's stream. Consumed.
    @param  pass
            Which component adds to apply.
    @returns True if the message was decoded, False otherwise.
*/
bool ComponentsController::decodeAdds(pb_istream_t *stream, AddsPass pass) {
  _pass = pass;
  ws_components_B2D b2d = ws_components_B2D_init_zero;
  // Called BEFORE the Add submessage is decoded, wires the per-type add
  // callbacks for this pass
  b2d.cb_payload.funcs.decode = &cbWireAddCallbacks;
  b2d.cb_payload.arg = this;
  if (!pb_decode(stream, ws_components_B2D_fields, &b2d)) {
    WS_DEBUG_PRINT("[components] ERROR: Unable to decode component adds: ");
    WS_DEBUG_PRINTLNVAR(PB_GET_ERROR(stream));
    return false;
  }
  return true;
}

/*!
    @brief  Pre-decode callback of a runtime components.B2D, sets up the
            components.Add callbacks before nanopb decodes it.
    @param  stream
            Incoming data stream (Add submessage bytes).
    @param  field
            Field descriptor for the Add field.
    @param  arg
            Pointer to the ComponentsController instance.
    @returns True to continue decoding (doesn't consume stream).
*/
bool ComponentsController::cbWireAddCallbacks(pb_istream_t *stream,
                                              const pb_field_t *field,
                                              void **arg) {
  (void)stream;
  ComponentsController *controller = (ComponentsController *)*arg;
  // The Add that nanopb will decode into, payload.add
  ws_components_Add *add = (ws_components_Add *)field->pData;
  controller->wireAddCallbacks(add, controller->_pass);
  // Return true WITHOUT consuming the stream - nanopb continues to decode
  // the Add submessage with the callbacks now set up
  return true;
}

/*!
    @brief    Callback for decoding Digital Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbDigitalAdds(pb_istream_t *stream,
                                         const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_digital_Add add_msg = ws_digital_Add_init_zero;
  if (!pb_decode(stream, ws_digital_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "digital");
  }
  ws_digital_Remove remove_msg = ws_digital_Remove_init_zero;
  strncpy(remove_msg.pin, add_msg.pin, sizeof(remove_msg.pin) - 1);
  // Digital Add replaces an existing pin itself
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_digital_tag,
                                  ws_digital_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (!controller->recordAdd(
          ws_signal_BrokerToDevice_digital_tag,
          Ws->digital_controller->Handle_Digital_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding Analog Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbAnalogAdds(pb_istream_t *stream,
                                        const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_analog_Add add_msg = ws_analog_Add_init_zero;
  if (!pb_decode(stream, ws_analog_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "analog");
  }
  ws_analog_Remove remove_msg = ws_analog_Remove_init_zero;
  strncpy(remove_msg.pin, add_msg.pin, sizeof(remove_msg.pin) - 1);
  // Analog Add replaces an existing pin itself
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_analog_tag,
                                  ws_analog_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (!controller->recordAdd(
          ws_signal_BrokerToDevice_analog_tag,
          Ws->analog_controller->Handle_Analog_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding Servo Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbServoAdds(pb_istream_t *stream,
                                       const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_servo_Add add_msg = ws_servo_Add_init_zero;
  if (!pb_decode(stream, ws_servo_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "servo");
  }
  ws_servo_Remove remove_msg = ws_servo_Remove_init_zero;
  strncpy(remove_msg.servo_pin, add_msg.servo_pin,
          sizeof(remove_msg.servo_pin) - 1);
  // Servo Add does not replace an existing servo, remove it first
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_servo_tag,
                                  ws_servo_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (action == ADD_ACTION_REPLACE &&
      !Ws->_servo_controller->Handle_Servo_Remove(&remove_msg))
    WS_DEBUG_PRINTLN(
        "[components] ERROR: Failed to remove component to replace");
  if (!controller->recordAdd(ws_signal_BrokerToDevice_servo_tag,
                             Ws->_servo_controller->Handle_Servo_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding PWM Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbPWMAdds(pb_istream_t *stream,
                                     const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_pwm_Add add_msg = ws_pwm_Add_init_zero;
  if (!pb_decode(stream, ws_pwm_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "pwm");
  }
  ws_pwm_Remove remove_msg = ws_pwm_Remove_init_zero;
  strncpy(remove_msg.pin, add_msg.pin, sizeof(remove_msg.pin) - 1);
  // PWM Add replaces an existing pin itself
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_pwm_tag,
                                  ws_pwm_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (!controller->recordAdd(ws_signal_BrokerToDevice_pwm_tag,
                             Ws->_pwm_controller->Handle_PWM_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding Pixels Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbPixelsAdds(pb_istream_t *stream,
                                        const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_pixels_Add add_msg = ws_pixels_Add_init_zero;
  if (!pb_decode(stream, ws_pixels_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "pixels");
  }
  ws_pixels_Remove remove_msg = ws_pixels_Remove_init_zero;
  strncpy(remove_msg.pin_data, add_msg.pin_data,
          sizeof(remove_msg.pin_data) - 1);
  // Pixels Add does not replace an existing strand, remove it first
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_pixels_tag,
                                  ws_pixels_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (action == ADD_ACTION_REPLACE &&
      !Ws->_pixels_controller->Handle_Pixels_Remove(&remove_msg))
    WS_DEBUG_PRINTLN(
        "[components] ERROR: Failed to remove component to replace");
  if (!controller->recordAdd(
          ws_signal_BrokerToDevice_pixels_tag,
          Ws->_pixels_controller->Handle_Pixels_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding DS18x20 Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbDs18x20Adds(pb_istream_t *stream,
                                         const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_ds18x20_Add add_msg = ws_ds18x20_Add_init_zero;
  if (!pb_decode(stream, ws_ds18x20_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "ds18x20");
  }
  ws_ds18x20_Remove remove_msg = ws_ds18x20_Remove_init_zero;
  strncpy(remove_msg.onewire_pin, add_msg.onewire_pin,
          sizeof(remove_msg.onewire_pin) - 1);
  // DS18x20 Add does not replace an existing sensor, remove it first
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_ds18x20_tag,
                                  ws_ds18x20_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (action == ADD_ACTION_REPLACE &&
      !Ws->_ds18x20_controller->Handle_Ds18x20Remove(&remove_msg))
    WS_DEBUG_PRINTLN(
        "[components] ERROR: Failed to remove component to replace");
  if (!controller->recordAdd(
          ws_signal_BrokerToDevice_ds18x20_tag,
          Ws->_ds18x20_controller->Handle_Ds18x20Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding UART Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbUartAdds(pb_istream_t *stream,
                                      const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_uart_Add add_msg = ws_uart_Add_init_zero;
  if (!pb_decode(stream, ws_uart_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "uart");
  }
  ws_uart_Remove remove_msg = ws_uart_Remove_init_zero;
  remove_msg.has_descriptor = add_msg.has_descriptor;
  remove_msg.descriptor = add_msg.descriptor;
  // UART Add rejects a port already in use, remove it first
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_uart_tag,
                                  ws_uart_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (action == ADD_ACTION_REPLACE &&
      !Ws->_uart_controller->Handle_UartRemove(&remove_msg))
    WS_DEBUG_PRINTLN(
        "[components] ERROR: Failed to remove component to replace");
  if (!controller->recordAdd(ws_signal_BrokerToDevice_uart_tag,
                             Ws->_uart_controller->Handle_UartAdd(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding I2C DeviceAddOrReplace messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbI2cAdds(pb_istream_t *stream,
                                     const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_i2c_Add add_msg = ws_i2c_Add_init_zero;
  Ws->_i2c_controller->SetupAddDecodeCallbacks(&add_msg);
  if (!pb_decode(stream, ws_i2c_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "i2c");
  }
  ws_i2c_Remove remove_msg = ws_i2c_Remove_init_zero;
  remove_msg.has_descriptor = add_msg.has_descriptor;
  remove_msg.descriptor = add_msg.descriptor;
  // I2C Add replaces an existing driver itself. An explicit Remove would also
  // tear down every device behind a MUX when the MUX itself changes.
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_i2c_tag,
                                  ws_i2c_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (!controller->recordAdd(ws_signal_BrokerToDevice_i2c_tag,
                             Ws->_i2c_controller->Handle_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding Telemetry Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbTelemetryAdds(pb_istream_t *stream,
                                           const pb_field_t *field,
                                           void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_telemetry_Add add_msg = ws_telemetry_Add_init_zero;
  if (!pb_decode(stream, ws_telemetry_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "telemetry");
  }
  ws_telemetry_Remove remove_msg = ws_telemetry_Remove_init_zero;
  remove_msg.type = add_msg.type;
  // Telemetry Add updates an existing metric itself
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_telemetry_tag,
                                  ws_telemetry_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (!controller->recordAdd(
          ws_signal_BrokerToDevice_telemetry_tag,
          Ws->_telemetry_controller->Handle_TelemetryAdd(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding Display Add messages. Decodes into the
              _display_add buffer rather than the stack, the struct is large.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbDisplayAdds(pb_istream_t *stream,
                                         const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  // Too large for the stack and only needed while decoding: allocated on the
  // first display add, reused by later ones, freed by endAdds()
  if (controller->_display_add == nullptr)
    controller->_display_add = new (std::nothrow) ws_display_Add;
  if (controller->_display_add == nullptr) {
    WS_DEBUG_PRINTLN("[components] ERROR: Out of memory for display add");
    return controller->skipFailedAdd(stream, &raw, "display");
  }
  memset(controller->_display_add, 0, sizeof(*controller->_display_add));
  if (!pb_decode(stream, ws_display_Add_fields, controller->_display_add)) {
    return controller->skipFailedAdd(stream, &raw, "display");
  }
  ws_display_Remove remove_msg = ws_display_Remove_init_zero;
  strncpy(remove_msg.name, controller->_display_add->name,
          sizeof(remove_msg.name) - 1);
  // Display Add replaces an existing display of the same name itself
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_display_tag,
                                  ws_display_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  if (!controller->recordAdd(ws_signal_BrokerToDevice_display_tag,
                             Ws->_display_controller->Handle_Display_Add(
                                 controller->_display_add)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief    Callback for decoding Expander Add messages.
    @param    stream  Incoming data stream from buffer.
    @param    field   Protobuf message's tag type.
    @param    arg     Optional arguments from decoder calling function.
    @returns  True, a failed add is counted and skipped.
*/
bool ComponentsController::cbExpanderAdds(pb_istream_t *stream,
                                          const pb_field_t *field, void **arg) {
  ComponentsController *controller = (ComponentsController *)*arg;
  controller->_total_adds++;
  pb_istream_t raw = *stream;
  ws_expander_Add add_msg = ws_expander_Add_init_zero;
  // Set up the nested i2c cfg's settings callback before decoding, same as
  // ExpanderController::Router
  Ws->_i2c_controller->SetupAddDecodeCallbacks(&add_msg.cfg_i2c);
  if (!pb_decode(stream, ws_expander_Add_fields, &add_msg)) {
    return controller->skipFailedAdd(stream, &raw, "expander");
  }
  ws_expander_Remove remove_msg = ws_expander_Remove_init_zero;
  remove_msg.has_cfg_i2c = true;
  remove_msg.cfg_i2c.has_descriptor = add_msg.cfg_i2c.has_descriptor;
  remove_msg.cfg_i2c.descriptor = add_msg.cfg_i2c.descriptor;
  AddAction action =
      controller->decideAddAction(&raw, ws_signal_BrokerToDevice_expander_tag,
                                  ws_expander_Remove_fields, &remove_msg);
  if (action == ADD_ACTION_SKIP)
    return true;
  // Expander Add rejects an address already in use, remove it first
  if (action == ADD_ACTION_REPLACE) {
    if (!Ws->_expander_controller->Handle_Remove(&remove_msg))
      WS_DEBUG_PRINTLN(
          "[components] ERROR: Failed to remove component to replace");
    // Handle_Remove also deleted its pins: forget pin entries so the pin
    // adds, applied after expander adds, re-add them. Only a checkin
    // replaces, so _checkin is set.
    if (controller->_checkin != nullptr)
      controller->_checkin->ForgetPinComponents();
  }
  if (!controller->recordAdd(ws_signal_BrokerToDevice_expander_tag,
                             Ws->_expander_controller->Handle_Add(&add_msg)))
    controller->_failed_adds++;
  // Handlers can be slow (display init, sensor probing), feed the WDT
  // per add so a batch cannot starve it
  Ws->_wdt->feed();
  return true;
}

/*!
    @brief  Skips a component add whose submessage failed to decode, so the
            remaining adds can still be decoded. Logs only, the failure is
            not published to IO.
    @param  stream
            The add's substream, partially consumed by the failed decode.
    @param  raw
            Copy of stream taken before the add was decoded. Must be a
            buffer stream (pb_istream_from_buffer) so restoring it rewinds.
    @param  add_type
            Name of the add type, for the log message.
    @returns True, so nanopb continues decoding the next add.
*/
bool ComponentsController::skipFailedAdd(pb_istream_t *stream,
                                         const pb_istream_t *raw,
                                         const char *add_type) {
  WS_DEBUG_PRINT("[components] ERROR: Failed to decode ");
  WS_DEBUG_PRINTVAR(add_type);
  WS_DEBUG_PRINT(" add: ");
  WS_DEBUG_PRINTLNVAR(PB_GET_ERROR(stream));
  // A failed nested decode (packed array overflow, failed callback field)
  // can return without closing its own substream. stream's bytes_left then
  // already excludes that nested field while its read position hasn't moved
  // past it, so draining bytes_left would stop short of the end of this add
  // and the rest of the response would be misparsed. Rewind to the start of
  // the add and drain all of it instead.
  *stream = *raw;
  // Drain what's left of this add, otherwise nanopb calls the callback
  // again on the leftover bytes
  if (stream->bytes_left > 0) {
    pb_read(stream, NULL, stream->bytes_left);
  }
  _failed_adds++;
  return true;
}

/*!
    @brief  Decides how to apply a component Add. During a checkin, defers
            to CheckinModel::ReconcileAdd(). At runtime there is no earlier
            response to reconcile against, so the Add is always applied.
            Follow with recordAdd() unless ADD_ACTION_SKIP.
    @param  raw
            Copy of the Add's buffer stream, taken before it was decoded.
    @param  type
            BrokerToDevice payload tag of the component.
    @param  remove_fields
            nanopb fields of the component's Remove message.
    @param  remove_msg
            Remove message identifying the component, built from the Add.
    @returns ADD_ACTION_ADD at runtime, else CheckinModel::ReconcileAdd()'s
             result.
*/
AddAction
ComponentsController::decideAddAction(const pb_istream_t *raw, pb_size_t type,
                                      const pb_msgdesc_t *remove_fields,
                                      const void *remove_msg) {
  if (_checkin != nullptr)
    return _checkin->ReconcileAdd(raw, type, remove_fields, remove_msg);
  return ADD_ACTION_ADD;
}

/*!
    @brief  Records the outcome of applying the component Add passed to the
            last decideAddAction(). During a checkin, defers to
            CheckinModel::CommitAdd(). At runtime, notes the type as changed
            outside a checkin, so the next light sleep wake checkin rebuilds
            it, see CheckinModel::NoteStandaloneChange().
    @param  type
            BrokerToDevice payload tag of the component.
    @param  added
            Result of the controller's Add handler.
    @returns added, so callbacks can return it directly.
*/
bool ComponentsController::recordAdd(pb_size_t type, bool added) {
  if (_checkin != nullptr)
    return _checkin->CommitAdd(added);
  CheckinModel::NoteStandaloneChange(type);
  return added;
}
