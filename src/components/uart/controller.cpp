/*!
 * @file src/components/uart/controller.cpp
 *
 * Controller for WipperSnapper's UART component, bridges between the UART.proto
 * API, the model, and the hardware layer.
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

/*!
    @brief  Constructs a new UARTController.
*/
UARTController::UARTController() { _uart_model = new UARTModel(); }

/*!
    @brief  Destructs the UARTController.
*/
UARTController::~UARTController() {
  RemoveAll();
  if (_uart_model != nullptr) {
    delete _uart_model;
    _uart_model = nullptr;
  }
}

/*!
    @brief  Removes every UART device and port, as a checkin that applies
            its response in full re-adds them.
*/
void UARTController::RemoveAll() {
  // Delete drivers before ports — drivers hold a pointer to the
  // hardware's serial, so hardware must outlive the driver teardown.
  for (drvUartBase *drv : _uart_drivers) {
    delete drv;
  }
  _uart_drivers.clear();
  for (UARTHardware *hw : _ports) {
    delete hw;
  }
  _ports.clear();
}

/*!
    @brief  Routes messages using the uart.proto API to the
            appropriate controller functions.
    @param  stream
            The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool UARTController::Router(pb_istream_t *stream) {
  // Attempt to decode the UART B2D envelope
  ws_uart_B2D b2d = ws_uart_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_uart_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[uart] ERROR: Unable to decode UART B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_uart_B2D_add_tag ||
      b2d.which_payload == ws_uart_B2D_remove_tag ||
      b2d.which_payload == ws_uart_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_uart_tag);

  // Route based on payload type
  bool res = false;
  switch (b2d.which_payload) {
  case ws_uart_B2D_add_tag:
    res = Handle_UartAdd(&b2d.payload.add);
    break;
  case ws_uart_B2D_remove_tag:
    res = Handle_UartRemove(&b2d.payload.remove);
    break;
  case ws_uart_B2D_modify_tag: {
    // Modify = Remove the old component, then Add the new one. Bail before
    // removing anything if there is no Add to replace it with.
    auto &m = b2d.payload.modify;
    if (!m.has_add) {
      Ws->error_handler->publishComponentError(
          m.has_remove ? m.remove.descriptor : ws_uart_Descriptor{},
          "Modify requires an Add, nothing was removed");
      res = false;
      break;
    }
    if (m.has_remove) {
      (void)Handle_UartRemove(&m.remove);
    }
    res = Handle_UartAdd(&m.add);
    break;
  }
  case ws_uart_B2D_write_tag:
    res = Handle_UartWrite(&b2d.payload.write);
    break;
  default:
    WS_DEBUG_PRINTLN("[uart] WARNING: Unsupported UART payload");
    res = false;
    break;
  }

  return res;
}

/*!
    @brief  Handles a UartAdd message.
    @param  msg
            The UartAdd message.
    @return True if the message was handled successfully, False otherwise.
*/
bool UARTController::Handle_UartAdd(ws_uart_Add *msg) {
  if (!msg->has_cfg_serial && !msg->has_cfg_device) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Missing serial/device configuration");
    return false;
  }

  // Have we already added this UART port?
  int32_t port = WsPinNameToNum(msg->descriptor.pin_rx);
  if (port == WS_PIN_INVALID) {
    Ws->error_handler->publishComponentError(msg->descriptor,
                                             "Invalid RX pin name");
    return false;
  }
  // An Add on a port already in use replaces the device on it
  for (UARTHardware *hw : _ports) {
    if (hw->getPortNum() == port) {
      ws_uart_Remove remove_msg = ws_uart_Remove_init_zero;
      remove_msg.has_descriptor = msg->has_descriptor;
      remove_msg.descriptor = msg->descriptor;
      if (!Handle_UartRemove(&remove_msg))
        return false;
      break;
    }
  }

  // Configure a new UART port using the provided serial configuration
  ws_uart_SerialConfig cfg_serial = msg->cfg_serial;
  UARTHardware *uart_hardware = new UARTHardware(
      cfg_serial, msg->descriptor.pin_rx, msg->descriptor.pin_tx);
  if (!uart_hardware->ConfigureSerial()) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Failed to configure UART hardware");
    delete uart_hardware;
    return false;
  }

  // Create a new UartDevice "driver" on the hardware layer (UARTHardware)
  drvUartBase *uart_driver = nullptr;
  // Sensor types arrive as map<uint32, ws.sensor.Type>. The UART Event is a
  // plain repeated SensorEvent with no key, so only each entry's value is kept.
  static_assert(pb_arraysize(ws_uart_GenericInputConfig, types) ==
                    pb_arraysize(ws_uart_PM25AQIConfig, types),
                "UART sensor type maps must have the same max_count");
  ws_sensor_Type sensor_types[pb_arraysize(ws_uart_PM25AQIConfig, types)];
  size_t sensor_types_count = 0;
  uint32_t sensor_period = 0; // seconds

  switch (msg->cfg_device.which_config) {
  case ws_uart_DeviceConfig_generic_input_tag: {
    if (strcmp(msg->name, "us100") != 0) {
      Ws->error_handler->publishComponentError(
          msg->descriptor, "Unsupported generic input device");
      delete uart_hardware;
      return false;
    }
#if HAS_SW_SERIAL
    if (uart_hardware->isSoftwareSerial())
      uart_driver = new drvUartUs100(uart_hardware->GetSoftwareSerial(),
                                     msg->name, msg->descriptor.pin_rx);
    else
#endif // HAS_SW_SERIAL
      uart_driver = new drvUartUs100(uart_hardware->GetHardwareSerial(),
                                     msg->name, msg->descriptor.pin_rx);
    const ws_uart_GenericInputConfig &cfg =
        msg->cfg_device.config.generic_input;
    for (pb_size_t i = 0; i < cfg.types_count; i++) {
      sensor_types[i] = cfg.types[i].value;
    }
    sensor_types_count = cfg.types_count;
    sensor_period = cfg.period;
    WS_DEBUG_PRINTLN("[uart] Added US-100 Ultrasonic Distance Sensor!");
    break;
  }
  case ws_uart_DeviceConfig_pm25aqi_tag: {
#if HAS_SW_SERIAL
    if (uart_hardware->isSoftwareSerial())
      uart_driver = new drvUartPm25(uart_hardware->GetSoftwareSerial(),
                                    msg->name, msg->descriptor.pin_rx);
    else
#endif // HAS_SW_SERIAL
      uart_driver = new drvUartPm25(uart_hardware->GetHardwareSerial(),
                                    msg->name, msg->descriptor.pin_rx);
    const ws_uart_PM25AQIConfig &cfg = msg->cfg_device.config.pm25aqi;
    for (pb_size_t i = 0; i < cfg.types_count; i++) {
      sensor_types[i] = cfg.types[i].value;
    }
    sensor_types_count = cfg.types_count;
    sensor_period = cfg.period;
    WS_DEBUG_PRINTLN("[uart] Added PM2.5 AQI device!");
    break;
  }
  default:
    Ws->error_handler->publishComponentError(msg->descriptor,
                                             "Unsupported UART device config");
    delete uart_hardware;
    return false;
  }

  // Common driver configuration
  uart_driver->EnableSensorEvents(sensor_types, sensor_types_count);
  uart_driver->SetSensorPeriod(sensor_period);

  // Attempt to initialize the UART driver
  if (!uart_driver->begin()) {
    Ws->error_handler->publishComponentError(
        msg->descriptor, "Failed to initialize UART driver");
    delete uart_driver;
    delete uart_hardware;
    return false;
  }
  // Track the port only once its device is up, so a failed Add never leaves
  // a port without a driver
  _ports.push_back(uart_hardware);
  _uart_drivers.push_back(uart_driver);

  // Print what we added on uart
  WS_DEBUG_PRINT("[uart] Added UART device: ");
  WS_DEBUG_PRINTLNVAR(msg->name);
  return true;
}

/*!
    @brief  Handles a UartRemove message.
    @param  msg
            The UartRemove message.
    @return True if the message was handled successfully, False otherwise.
*/
bool UARTController::Handle_UartRemove(ws_uart_Remove *msg) {

  // Find the corresponding hardware instance for the UART port
  int32_t port_num = WsPinNameToNum(msg->descriptor.pin_rx);
  if (port_num == WS_PIN_INVALID) {
    Ws->error_handler->publishComponentError(msg->descriptor,
                                             "Invalid RX pin name");
    return false;
  }
  for (std::vector<UARTHardware *>::iterator it = _ports.begin();
       it != _ports.end(); ++it) {
    if ((*it)->getPortNum() == port_num) {
      // Find the corresponding driver for the uart port
      for (std::vector<drvUartBase *>::iterator driver_it =
               _uart_drivers.begin();
           driver_it != _uart_drivers.end(); ++driver_it) {
        if ((*driver_it)->GetPortNum() == (uint32_t)port_num) {
          // Driver found, remove it
          delete *driver_it;
          _uart_drivers.erase(driver_it);
          // Also remove and free the hardware port
          delete *it;
          _ports.erase(it);
          WS_DEBUG_PRINT("[uart] Removed UART device on port ");
          WS_DEBUG_PRINTLNVAR(port_num);
          return true;
        }
      }
      // Port found but no matching driver on it
      Ws->error_handler->publishComponentError(
          msg->descriptor, "No matching driver found on port");
      return false;
    }
  }

  Ws->error_handler->publishComponentError(msg->descriptor,
                                           "Port not found for removal");
  return false;
}

/*!
    @brief  Handles a UartWrite message.
    @param  msg
            The UartWrite message.
    @return True if the message was handled successfully, False otherwise.
*/
bool UARTController::Handle_UartWrite(ws_uart_Write *msg) {
  Ws->error_handler->publishComponentError(msg->descriptor,
                                           "UartWrite not implemented.");
  return false;
}

/*!
    @brief  Polls the UARTController for updates, processes any pending events
   from the UART drivers and sends data to Adafruit IO.
    @param  force
            If true, forces a read on all drivers regardless of period.
*/
void UARTController::update(bool force) {
  if (_uart_drivers.empty())
    return; // bail-out

  for (drvUartBase *drv : _uart_drivers) {
    // (force only) - Was driver previously read and sent?
    if (drv->GetDidReadSend() && force)
      continue;

    size_t num_sensors = drv->GetNumSensors();
    if (num_sensors == 0) {
      WS_DEBUG_PRINT("[uart] No sensors available for driver: ");
      WS_DEBUG_PRINTLNVAR(drv->GetName());
      continue; // No sensors to poll, skip this driver
    }

    // Did driver's read period elapse yet?
    ulong cur_time = millis();
    if (!force &&
        (cur_time - drv->GetSensorPeriodPrv() < drv->GetSensorPeriod()))
      continue;

    // Read the events from the drivers
    _uart_model->ClearUartInputEventMsg();
    _uart_model->ConfigureUartInputEventMsg(drv->GetPortName());
    for (size_t i = 0; i < num_sensors; i++) {
      // Attempt to read from the driver
      sensors_event_t event = {0};
      if (!drv->GetSensorEvent(drv->_sensors[i], &event)) {
        WS_DEBUG_PRINTLN("[uart] ERROR: Failed to read sensor!");
        drv->SetDidReadSend(false);
        continue; // skip this sensor if reading failed
      }
      // Fill the event with the sensor data
      _uart_model->AddUartInputEvent(event, drv->_sensors[i]);
    }

    // Encode the UART input event message
    if (_uart_model->EncodeUartInputEvent()) {
      // Handle the UartInputEvent message
      if (Ws->_sdCardV2->isModeOffline()) {
        // TODO: This is UNIMPLEMENTED!
        // In offline mode, log to SD card
        /* if
        (!Ws->_sdCardV2->LogUartInputEvent(_uart_model->GetUartInputEventMsg()))
        { WS_DEBUG_PRINTLN("[uart] ERROR: Unable to log the UartInputEvent to
        SD!"); statusLEDSolid(WS_LED_STATUS_FS_WRITE);
        drv->SetDidReadSend(false);
        } else {
        drv->SetDidReadSend(true);
        } */
        drv->SetDidReadSend(true); // For now, assume success in offline mode
      } else {
        // In online mode, publish to Adafruit IO
        if (!Ws->PublishD2b(ws_signal_DeviceToBroker_uart_tag,
                            _uart_model->GetUartD2B())) {
          WS_DEBUG_PRINTLN(
              "[uart] ERROR: Unable to publish UartInputEvent to IO!");
          drv->SetDidReadSend(false);
        } else {
          drv->SetDidReadSend(true);
        }
      }
    } else {
      WS_DEBUG_PRINTLN(
          "[uart] ERROR: Failed to encode UartInputEvent message!");
      drv->SetDidReadSend(false);
    }
    // Update the driver's previous period timestamp
    cur_time = millis();
    drv->SetSensorPeriodPrv(cur_time);
  }
}

/*!
    @brief  Checks if all UART drivers have been read and their values sent.
    @return True if all drivers have been read and sent, False otherwise.
*/
bool UARTController::UpdateComplete() {
  for (drvUartBase *drv : _uart_drivers) {
    if (!drv->GetDidReadSend()) {
      return false;
    }
  }
  return true;
}

/*!
    @brief  Resets all UART drivers' did_read_send flags to false.
*/
void UARTController::ResetFlags() {
  for (drvUartBase *drv : _uart_drivers) {
    drv->SetDidReadSend(false);
  }
}