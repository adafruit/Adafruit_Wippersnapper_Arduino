/*!
 * @file wippersnapper.cpp
 *
 * @mainpage Adafruit Wippersnapper Wrapper
 *
 * @section intro_sec Introduction
 *
 * This is the documentation for Adafruit's Wippersnapper wrapper for the
 * Arduino platform.  It is designed specifically to work with the
 * Adafruit IO+ Wippersnapper IoT platform.
 *
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * @section dependencies Dependencies
 *
 * This library depends on <a
 * href="https://github.com/adafruit/Adafruit_Sensor"> Adafruit_Sensor</a> being
 * present on your system. Please make sure you have installed the latest
 * version before using this library.
 *
 * @section author Author
 *
 * Copyright (c) Brent Rubell 2020-2026 for Adafruit Industries.
 *
 * @section license License
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */

#include "wippersnapper.h"

// Build metadata from generate_ws_version.py (CI / PlatformIO); kept out of
// wippersnapper.h so a new commit only rebuilds the files that print it
#if defined(__has_include)
#if __has_include("ws_version.h")
#include "ws_version.h"
#endif
#endif
#ifndef WS_BUILD
#define WS_BUILD "" ///< No generated build metadata (e.g. Arduino IDE builds)
#endif

wippersnapper *Ws;

/*!
    @brief    wippersnapper constructor
*/
wippersnapper::wippersnapper()
    : _mqttV2(nullptr), sensor_model(nullptr), error_handler(nullptr),
      digital_controller(nullptr), analog_controller(nullptr),
      _display_controller(nullptr), _ds18x20_controller(nullptr),
      _expander_controller(nullptr), _gps_controller(nullptr),
      _i2c_controller(nullptr), _uart_controller(nullptr),
      _pixels_controller(nullptr), _pwm_controller(nullptr),
      _servo_controller(nullptr), _telemetry_controller(nullptr), _wdt(nullptr),
      _device_uidV2(nullptr), _mqtt_client_id(nullptr) {}

/*!
    @brief    Registers this instance as the global Ws pointer and
              creates the model and controller classes. Called from
              provision() so the object is fully constructed (platform
              vtable in place) before Ws is published or any controller
              exists.
*/
void wippersnapper::_init() {
  if (Ws == this)
    return; // already initialized
  Ws = this;

  // Initialize WDT wrapper
  _wdt = new ws_wdt();

  // Initialize model classes
  sensor_model = new SensorModel();

  // Initialize controller classes
  digital_controller = new DigitalController();
  analog_controller = new AnalogController();
  _display_controller = new DisplayController();
  _ds18x20_controller = new DS18X20Controller();
  _expander_controller = new ExpanderController();
  _gps_controller = new GPSController();
  _i2c_controller = new I2cController();
  _uart_controller = new UARTController();
  _pixels_controller = new PixelsController();
  _pwm_controller = new PWMController();
  _servo_controller = new ServoController();
  _telemetry_controller = new TelemetryController();
  _components_controller = new ComponentsController();
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  _sleep_controller = new SleepController();
#endif
}

/*!
    @brief    wippersnapper destructor
*/
wippersnapper::~wippersnapper() {
  // calling disconnect here is after the superclass dtor!!
  delete this->_wdt;
  delete this->sensor_model;
  delete this->error_handler;
  delete this->digital_controller;
  delete this->_display_controller;
  delete this->analog_controller;
  delete this->_ds18x20_controller;
  delete this->_expander_controller;
  delete this->_gps_controller;
  delete this->_i2c_controller;
  delete this->_uart_controller;
  delete this->_pixels_controller;
  delete this->_pwm_controller;
  delete this->_servo_controller;
  delete this->_telemetry_controller;
  delete this->_components_controller;
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  delete this->_sleep_controller;
#endif
}

/*!
    @brief    Disconnects from Adafruit IO+ wippersnapper.
    @param    wifi_off  If true, turns off WiFi radio. If false, keeps WiFi
                        driver initialized for quick reconnection.
    @return   True if disconnected from the network, False otherwise.
*/
bool wippersnapper::disconnect(bool wifi_off) { return _disconnect(wifi_off); }

// Concrete class definition for abstract classes

/*!
    @brief    Connects to wireless network.
*/
void wippersnapper::_connect() {
  WS_DEBUG_PRINTLN("wippersnapper::_connect()");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
}

/*!
    @brief    Disconnect Wippersnapper MQTT session and network.
    @param    wifi_off
              If true, turns off WiFi radio. If false, keeps WiFi
              driver initialized for quick reconnection.
    @return   True if disconnected from the network, False otherwise.
*/
bool wippersnapper::_disconnect(bool wifi_off) {
  (void)wifi_off; // Avoid unused parameter warning for some network interfaces
  WS_DEBUG_PRINTLN("wippersnapper::_disconnect()");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
  return false;
}

/*!
    @brief    Sets the network interface's unique identifer, typically the
              MAC address.
*/
void wippersnapper::getMacAddr() {
  WS_DEBUG_PRINTLN("wippersnapper::getMacAddr");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
}

/*!
    @brief    Gets the network's RSSI.
    @return   int32_t RSSI value, 0 to 255, in dB
*/
int32_t wippersnapper::getRSSI() {
  WS_DEBUG_PRINTLN("Wippersnapper_V2::getRSSI");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
  return 0;
}

/*!
    @brief    Sets up the MQTT client session.
    @param    clientID
              A unique client identifier string.
*/
void wippersnapper::setupMQTTClient(const char * /*clientID*/) {
  WS_DEBUG_PRINTLN("wippersnapper::setupMQTTClient");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
}

/*!
    @brief    Returns the network's connection status
    @returns  Network status as ws_status_t.
*/
ws_status_t wippersnapper::networkStatus() {
  WS_DEBUG_PRINTLN("wippersnapper::networkStatus");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
  return WS_IDLE;
}

/*!
    @brief    Determines whether the current WipperSnapper instance is backed
              by a WiFi-capable adapter implementation. Call before connect()
    @returns  True if this instance supports networking, False otherwise.
*/
bool wippersnapper::isWiFiAdapterInstance() {
  // assert not "BASE" class
  if (strcmp(connectionType(), "BASE") == 0) {
    WS_DEBUG_PRINTLN("Base class connectionType() should be overridden by "
                     "adapter implementation!");
  } else {
    WS_DEBUG_PRINT("Connection type: ");
    WS_DEBUG_PRINTLNVAR(connectionType());
  }
  return strcmp(connectionType(), "WS-OFFLINE-PICO") != 0;
}

/*!
    @brief    Sets the device's wireless network credentials.
    @param    ssid
              Your wireless network's SSID
    @param    ssidPassword
              Your wireless network's password.
*/
void wippersnapper::set_ssid_pass(const char * /*ssid*/,
                                  const char * /*ssidPassword*/) {
  WS_DEBUG_PRINTLN("wippersnapper::set_ssid_pass");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
}

/*!
    @brief    Sets the device's wireless network credentials from the
              secrets.json configuration file.
*/
void wippersnapper::set_ssid_pass() {
  WS_DEBUG_PRINTLN("wippersnapper::set_ssid_pass");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
}

/*!
@brief   Performs a scan of local WiFi networks.
@returns ws_ssid_scan_t result of the SSID scan.
*/
ws_ssid_scan_t wippersnapper::check_valid_ssid() {
  WS_DEBUG_PRINTLN("wippersnapper::check_valid_ssid");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
  return WS_SSID_SCAN_NO_IFACE;
}

/*!
    @brief    Configures the device's Adafruit IO credentials. This method
              should be used only if filesystem-backed provisioning is
              not avaliable.
*/
void wippersnapper::set_user_key() {
  WS_DEBUG_PRINTLN("wippersnapper::set_user_key");
  WS_DEBUG_PRINTLN("ERROR: Please define a network interface!");
}

/*!
    @brief    Provisions a WipperSnapper device with its network
              configuration and Adafruit IO credentials.
*/
void wippersnapper::provision() {
  // Tagged build line, early so a board that halts while provisioning still
  // reports it (may be missed on native USB; connect() prints it again)
  WS_DEBUG_PRINTLN("[ws:boot] build=" WS_VERSION WS_BUILD);
#ifdef WS_PB_BUNDLE_VERSION
  WS_DEBUG_PRINTLN("[ws:boot] protobuf bundle=" WS_PB_BUNDLE_VERSION);
#else
  WS_DEBUG_PRINTLN("[ws:boot] ERROR: protobuf bundle version missing "
                   "(src/protos/VERSION not found at build time)");
#endif
  // Publish the global Ws pointer and create the controllers
  _init();

  // Obtain device's MAC address
  getMacAddr();

  // Initialize the status LED for signaling FS errors
  initStatusLED();

// Initialize the filesystem
#ifdef USE_TINYUSB
  _fileSystemV2 = new Wippersnapper_FS();
#elif defined(USE_LITTLEFS)
  _littleFSV2 = new WipperSnapper_LittleFS();
#endif

// Determine if app is in SDLogger mode
#ifdef USE_TINYUSB
  _fileSystemV2->GetSDCSPin();
#elif defined(USE_LITTLEFS)
  _littleFSV2->GetSDCSPin();
#elif defined(OFFLINE_MODE_WOKWI)
  WS_DEBUG_PRINTLN("Wokwi offline mode detected, setting SD CS pin to 15");
  Ws->pin_sd_cs = 15;
#endif
  Ws->_sdCardV2 = new ws_sdcard();
  if (Ws->_sdCardV2->isSDCardInitialized()) {
    return; // SD card initialized, cede control back to loop()
  } else {
#ifdef BUILD_OFFLINE_ONLY
    haltErrorV2("SD initialization failed.\nDo not reformat the card!\nIs the "
                "card correctly inserted?\nIs there a wiring/soldering "
                "problem\nIs the config.json file malformed?");
#endif
    // SD card not initialized, so just continue with online-mode provisioning
  }

#ifdef USE_TINYUSB
  _fileSystemV2->parseSecrets();
#elif defined(USE_LITTLEFS)
  _littleFSV2->parseSecrets();
#else
  check_valid_ssid(); // non-fs-backed, sets global credentials within network
                      // iface
#endif
  // Set the status pixel's brightness
  setStatusLEDBrightness(Ws->_configV2.status_pixel_brightness);
  // Set device's wireless credentials
  set_ssid_pass();
}

/*!
    @brief    Applies a Checkin Response message and initializes the
              device's GPIO classes. Call outside the MQTT callback.
    @param    stream
              Buffer stream over the stored checkin response.
    @returns  True if Checkin Response decoded and parsed successfully,
              False otherwise.
*/
bool applyCheckinResponse(pb_istream_t *stream) {
  // Hash the raw response before decoding, the second decode pass applies
  // component adds. On a light sleep wake an unchanged response is already
  // applied, unless a standalone message has changed what is applied since,
  // any other checkin applies it in full.
  uint64_t standalone_changes = CheckinModel::TakeStandaloneChanges();
  bool changed = Ws->CheckInModel->ResponseChanged(stream);
  if (Ws->CheckInModel->IsWakeCheckin() && !changed &&
      standalone_changes == 0) {
    WS_DEBUG_PRINTLN("[checkin] Response unchanged since last checkin");
    return Ws->CheckInModel->SkipResponse(stream);
  }
  if (changed) {
    WS_DEBUG_PRINTLN("[checkin] Response is new or changed");
  } else {
    WS_DEBUG_PRINTLN("[checkin] Response unchanged, applying in full");
  }

  if (Ws->CheckInModel->IsWakeCheckin()) {
    // Rebuild the component types a standalone message changed, their
    // applied state is unknown
    Ws->CheckInModel->RebuildChangedTypes(standalone_changes);
    // Remove components applied from an earlier response but not in this
    // one, before adding new ones that may reuse their pins
    Ws->CheckInModel->RemoveStaleComponents(stream);
  } else {
    // Not a light sleep wake: apply every component as before, recording
    // them afresh so a later wake can reconcile against this response
    Ws->CheckInModel->ForgetComponents();
  }

  // Save a copy of the stream, the component adds are decoded in a second
  // pass after the controllers are configured
  pb_istream_t adds_stream = *stream;

  // Decode the Checkin Response message, without executing component adds
  WS_DEBUG_PRINTLN("[app] Decoding Checkin Response message");
  if (!Ws->CheckInModel->ProcessResponse(stream)) {
    Ws->haltErrorV2("Checkin response was malformed, rebooting soon...");
  }

  // Validate the broker's response code, halt and reboot if invalid
  if (!Ws->CheckInModel->ValidateResponse()) {
    Ws->haltErrorV2("Invalid checkin response, rebooting soon...");
  }

  // Configure controller settings using Response
  WS_DEBUG_PRINTLN("[checkin] Configuring controllers");
  WS_DEBUG_PRINT("[checkin] Total GPIO pins: ");
  WS_DEBUG_PRINTLNVAR(Ws->CheckInModel->GetTotalGPIOPins());
  WS_DEBUG_PRINT("[checkin] Total analog pins: ");
  WS_DEBUG_PRINTLNVAR(Ws->CheckInModel->GetTotalAnalogPins());
  WS_DEBUG_PRINT("[checkin] Reference voltage: ");
  WS_DEBUG_PRINTLNVAR(Ws->CheckInModel->GetReferenceVoltage());
  Ws->CheckInModel->ConfigureControllers();
  WS_DEBUG_PRINTLN("[checkin] Controllers configured");

  // Execute the component adds now that the controllers are configured. A
  // failed add is reported by its handler and skipped.
  WS_DEBUG_PRINTLN("[checkin] Adding components");
  if (!Ws->CheckInModel->ProcessComponentAdds(&adds_stream)) {
    WS_DEBUG_PRINTLN("[checkin] ERROR: Unable to decode component adds, "
                     "continuing");
  }
  if (Ws->_components_controller->getFailedAdds() > 0) {
    WS_DEBUG_PRINT("[checkin] ");
    WS_DEBUG_PRINTVAR(Ws->_components_controller->getFailedAdds());
    WS_DEBUG_PRINT(" of ");
    WS_DEBUG_PRINTVAR(Ws->_components_controller->getTotalAdds());
    WS_DEBUG_PRINTLN(" component adds failed, continuing");
  }

  // Configure sleep settings if enabled, after the component adds: an ext0
  // wake pin takes its pull from its Digital/Analog component, which only
  // exists once the adds have run
  Ws->CheckInModel->configureSleep();
  Ws->NetworkFSM();

  return true;
}

/*!
    @brief    Handles a Checkin Response message from inside the MQTT
              callback. Only stores it: the checkin caller applies it with
              applyCheckinResponse() once the callback has returned, as
              applying it publishes (component and device errors, Complete)
              and publishing here can consume another packet's reply, e.g.
              an in-flight PINGRESP (#1066).
    @param    stream
              Incoming data stream from buffer.
    @returns  True if the response was stored, False otherwise.
*/
bool handleCheckinResponse(pb_istream_t *stream) {
  // A response outside of a checkin has no model to store into
  if (Ws->CheckInModel == nullptr) {
    WS_DEBUG_PRINTLN("[app] WARNING: Unexpected Checkin Response, ignoring");
    return false;
  }
  return Ws->CheckInModel->StoreResponse(stream);
}

// Decoders //

/*!
    @brief    Passes a BrokerToDevice message to the component it is for.
    @param    stream
              Incoming data stream from buffer.
    @param    field
              Protobuf message's tag type.
    @returns  True if decoded and executed successfully, False otherwise.
*/
static bool dispatchBrokerPayload(pb_istream_t *stream, pb_size_t tag) {
  // Pass to class' router based on tag type
  switch (tag) {
  case ws_signal_BrokerToDevice_error_tag:
    return Ws->error_handler->Router(stream);
  case ws_signal_BrokerToDevice_checkin_tag:
    return handleCheckinResponse(stream);
  case ws_signal_BrokerToDevice_components_tag:
    return Ws->_components_controller->router(stream);
  case ws_signal_BrokerToDevice_digital_tag:
    return Ws->digital_controller->Router(stream);
  case ws_signal_BrokerToDevice_analog_tag:
    return Ws->analog_controller->Router(stream);
  case ws_signal_BrokerToDevice_pixels_tag:
    return Ws->_pixels_controller->Router(stream);
  case ws_signal_BrokerToDevice_pwm_tag:
    return Ws->_pwm_controller->Router(stream);
  case ws_signal_BrokerToDevice_servo_tag:
    return Ws->_servo_controller->Router(stream);
  case ws_signal_BrokerToDevice_ds18x20_tag:
    return Ws->_ds18x20_controller->Router(stream);
  case ws_signal_BrokerToDevice_i2c_tag:
    return Ws->_i2c_controller->Router(stream);
  case ws_signal_BrokerToDevice_uart_tag:
    return Ws->_uart_controller->Router(stream);
  case ws_signal_BrokerToDevice_display_tag:
    return Ws->_display_controller->Router(stream);
  case ws_signal_BrokerToDevice_expander_tag:
    return Ws->_expander_controller->Router(stream);
  case ws_signal_BrokerToDevice_gps_tag:
    return Ws->_gps_controller->Router(stream);
  case ws_signal_BrokerToDevice_telemetry_tag:
    return Ws->_telemetry_controller->Router(stream);
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  case ws_signal_BrokerToDevice_sleep_tag:
    return Ws->_sleep_controller->Router(stream);
#endif
  default:
    WS_DEBUG_PRINTLN("WARNING: Unhandled BrokerToDevice message tag!");
    return false;
  }
}

/*!
    @brief    nanopb callback for a BrokerToDevice payload. A request its
              component turned down (e.g. a Write to an unknown display) was
              still decoded fine, so only a stream error is reported to nanopb
              as a failure. A rejection goes back through arg instead.
    @param    stream
              Incoming data stream from buffer.
    @param    field
              Protobuf message's tag type.
    @param    arg
              Points to an optional pb_size_t, set to the payload's tag if its
              component rejected it.
    @returns  False if the payload could not be decoded, True otherwise.
*/
bool routeBrokerToDevice(pb_istream_t *stream, const pb_field_t *field,
                         void **arg) {
  if (stream == nullptr || field == nullptr) {
    WS_DEBUG_PRINTLN("ERROR: Null stream or field in routeBrokerToDevice");
    return false;
  }

  if (dispatchBrokerPayload(stream, field->tag))
    return true;
  // nanopb sets errmsg for every decoding error
  if (stream->errmsg != nullptr)
    return false;
  if (arg != nullptr && *arg != nullptr)
    *(pb_size_t *)*arg = field->tag;
  // Skip what the component didn't read, or nanopb would decode it again
  return pb_read(stream, nullptr, stream->bytes_left);
}

/*!
    @brief Saves a stream over the inner payload without handling it yet.
    @details Copies stream metadata, not payload bytes. Deferring handling lets
             decodeBrokerPayload return and release the outer envelope's stack
             storage before the component runs. The saved stream borrows MQTT
             bytes until handleBrokerPayload copies or stores them.
    @param stream Input stream containing the encoded component payload.
    @param field Protobuf field descriptor, unused by this callback.
    @param arg Pointer to the caller's pb_istream_t output pointer.
    @return True if the submessage was consumed, false on a stream read error.
*/
static bool saveBrokerPayload(pb_istream_t *stream, const pb_field_t *field,
                              void **arg) {
  (void)field;
  pb_istream_t *payload_stream = (pb_istream_t *)*arg;
  *payload_stream = *stream;
  // Consume this submessage without executing its component. For repeated
  // oneof fields, retain the last payload, matching protobuf oneof semantics.
  return pb_read(stream, nullptr, stream->bytes_left);
}

// Decode the outer envelope separately before component dispatch.
static bool decodeBrokerPayload(pb_istream_t *stream,
                                pb_istream_t *payload_stream,
                                pb_size_t *payload_tag) {
  ws_signal_BrokerToDevice envelope = ws_signal_BrokerToDevice_init_default;
  envelope.cb_payload.funcs.decode = saveBrokerPayload;
  envelope.cb_payload.arg = payload_stream;
  if (!pb_decode(stream, ws_signal_BrokerToDevice_fields, &envelope))
    return false;
  *payload_tag = envelope.which_payload;
  return true;
}

/*!
    @brief Handles a payload received in the shared MQTT buffer.
    @details Check-in stores its own copy. Other handlers receive a temporary
             copy because publishing can receive another MQTT message.
    @param stream Encoded component payload in the MQTT receive buffer.
    @param tag Component field tag from the decoded envelope.
    @return True if the component handled the payload, false otherwise.
*/
static bool handleBrokerPayload(pb_istream_t *stream, pb_size_t tag) {
  if (tag == ws_signal_BrokerToDevice_checkin_tag)
    return handleCheckinResponse(stream);

  const size_t size = stream->bytes_left;
  uint8_t *buffer = nullptr;
  if (size != 0) {
#if defined(ARDUINO_ARCH_ESP32)
    buffer = (uint8_t *)ps_malloc(size);
#endif
    if (buffer == nullptr)
      buffer = (uint8_t *)malloc(size);
    if (buffer == nullptr)
      PB_RETURN_ERROR(stream, "unable to allocate payload buffer");
    if (!pb_read(stream, buffer, size)) {
      free(buffer);
      return false;
    }
  }

  pb_istream_t payload_stream = pb_istream_from_buffer(buffer, size);
  bool handled = dispatchBrokerPayload(&payload_stream, tag);
  if (payload_stream.errmsg != nullptr)
    PB_SET_ERROR(stream, payload_stream.errmsg);
  free(buffer);
  return handled;
}

/*!
    @brief    Decodes a BrokerToDevice message and passes it to its component.
    @param    data
                Data (payload) from MQTT broker.
    @param    len
                Length of data received from MQTT broker.
*/
static void handleBrokerToDevice(char *data, uint16_t len) {
  WS_DEBUG_PRINTLN("=> New B2D message!");
  // Usable B2D payload capacity: the subscription buffer is allocated with
  // WS_MQTT_BUFFER_SZ bytes (checked in generateWSTopics()), one byte of which
  // is reserved for the NUL terminator.
  const uint32_t cap = (uint32_t)WS_MQTT_BUFFER_SZ - 1;
  WS_DEBUG_PRINT("[mqtt] B2D rx len=");
  WS_DEBUG_PRINTVAR((uint32_t)len);
  WS_DEBUG_PRINT(" cap=");
  WS_DEBUG_PRINTLNVAR(cap);
  if ((uint32_t)len >= cap) {
    WS_DEBUG_PRINT(
        "[mqtt] RX ERROR: B2D payload overfilled buffer, truncated (len=");
    WS_DEBUG_PRINTVAR((uint32_t)len);
    WS_DEBUG_PRINT(" cap=");
    WS_DEBUG_PRINTVAR(cap);
    WS_DEBUG_PRINTLN(")");
    return;
  }
#if defined(WS_DEBUG) && (WS_DEBUG_PROTO == 1)
  // Hex dump of the raw incoming payload
  WS_PRINTER.print("[proto] B2D payload, len=");
  WS_PRINTER.println(len);
  for (uint16_t i = 0; i < len; i++) {
    uint8_t b = (uint8_t)data[i];
    if (b < 0x10) {
      WS_PRINTER.print('0');
    }
    WS_PRINTER.print(b, HEX);
  }
  WS_PRINTER.println();
#endif
  // Borrowed stream over MQTT bytes; zero tag means no component payload.
  pb_istream_t payload_stream{};
  pb_size_t payload_tag = 0;

  // Decode only the outer envelope and capture its component stream and tag.
  // Returning from the decoder releases the large envelope before handling.
  pb_istream_t istream = pb_istream_from_buffer((uint8_t *)data, len);
  if (!decodeBrokerPayload(&istream, &payload_stream, &payload_tag)) {
    WS_DEBUG_PRINT("[mqtt] RX ERROR: B2D decode failed (len=");
    WS_DEBUG_PRINTVAR((uint32_t)len);
    WS_DEBUG_PRINT("): ");
    WS_DEBUG_PRINTLNVAR(PB_GET_ERROR(&istream));
    return;
  }
  // A valid envelope may contain no recognized component payload.
  if (payload_tag == 0)
    return;

  // Copy or store the borrowed MQTT bytes before component handling can
  // publish and receive another message into the same MQTT buffer.
  if (!handleBrokerPayload(&payload_stream, payload_tag)) {
    // Allocation, copy, and decode failures carry an error on the stream.
    if (payload_stream.errmsg != nullptr) {
      WS_DEBUG_PRINT("[mqtt] RX ERROR: B2D payload failed: ");
      WS_DEBUG_PRINTLNVAR(PB_GET_ERROR(&payload_stream));
      return;
    }
    // No stream error: the component rejected an otherwise valid request.
    WS_DEBUG_PRINT("[mqtt] B2D decode ok, request failed (tag=");
    WS_DEBUG_PRINTVAR(payload_tag);
    WS_DEBUG_PRINTLN(")");
    return;
  }
  WS_DEBUG_PRINTLN("[mqtt] B2D decode ok");
}

/// A BrokerToDevice message waiting for the current handler or publish.
struct PendingBrokerToDevice {
  PendingBrokerToDevice *next; ///< Next waiting message, or nullptr
  uint16_t len;                ///< Length of the message, in bytes
  char data[];                 ///< Copy of the message
};

static bool b2dBusy = false; ///< True while handling a message or publishing
static PendingBrokerToDevice *b2dFirst = nullptr;   ///< Oldest waiting message
static PendingBrokerToDevice **b2dLast = &b2dFirst; ///< Where the next goes

/*!
    @brief    Handles the messages that waited, oldest first, then lets new
              messages be handled as they arrive again.
    @details  Like handling inside a publish did, this does not stop at a
              pending components.Add the way ProcessPackets() does.
*/
static void finishBrokerToDevice() {
  while (b2dFirst != nullptr) {
    PendingBrokerToDevice *pending = b2dFirst;
    b2dFirst = pending->next;
    if (b2dFirst == nullptr)
      b2dLast = &b2dFirst;
    Ws->_wdt->feed();
    handleBrokerToDevice(pending->data, pending->len);
    free(pending);
  }
  b2dBusy = false;
}

/*!
    @brief    Called when client receives a message published across the
                Adafruit IO MQTT /ws-b2d/ "signal topic".
    @details  Publishing waits for the broker's reply, so a new message can
              arrive inside a publish. Handling it there needs a second
              envelope on the stack and a second DeviceToBroker message on the
              heap, which the ESP8266 does not have. It is copied and handled
              once the current handler or publish is done.
    @param    data
                Data (payload) from MQTT broker.
    @param    len
                Length of data received from MQTT broker.
*/
void cbBrokerToDevice(char *data, uint16_t len) {
  if (b2dBusy) {
    PendingBrokerToDevice *pending =
        (PendingBrokerToDevice *)malloc(sizeof(PendingBrokerToDevice) + len);
    if (pending == nullptr) {
      WS_DEBUG_PRINTLN("[mqtt] RX ERROR: No memory to keep B2D message");
      return;
    }
    pending->next = nullptr;
    pending->len = len;
    memcpy(pending->data, data, len);
    *b2dLast = pending;
    b2dLast = &pending->next;
    return;
  }

  b2dBusy = true;
  handleBrokerToDevice(data, len);
  finishBrokerToDevice();
}

/*!
    @brief    Decodes and parses a buffer containing configuration
              messages from the SD card.
*/
void callDecodeB2D() {
  for (size_t i = 0; i < Ws->_sharedConfigBuffers.size(); i++) {
    ws_signal_BrokerToDevice msg_signal = ws_signal_BrokerToDevice_init_default;
    // Configure the payload callback
    pb_size_t rejected_tag = 0;
    msg_signal.cb_payload.funcs.decode = routeBrokerToDevice;
    msg_signal.cb_payload.arg = &rejected_tag;
    const std::vector<uint8_t> &buffer = Ws->_sharedConfigBuffers[i];
    pb_istream_t istream = pb_istream_from_buffer(buffer.data(), buffer.size());
    // Decode the message
    if (!pb_decode(&istream, ws_signal_BrokerToDevice_fields, &msg_signal)) {
      WS_DEBUG_PRINTLN("ERROR: Unable to decode BrokerToDevice message!");
      continue; // Skip this message and move on!
    }
    if (rejected_tag != 0) {
      WS_DEBUG_PRINT("ERROR: BrokerToDevice request failed (tag=");
      WS_DEBUG_PRINTVAR(rejected_tag);
      WS_DEBUG_PRINTLN(")");
    }
  }
}

/*!
    @brief    Attempts to generate unique device identifier.
    @returns  True if device identifier generated successfully,
              False otherwise.
*/
bool wippersnapper::generateDeviceUID() {
  // Generate device unique identifier
  // Set machine_name
  Ws->_boardIdV2 = BOARD_ID;
  // Move the top 3 bytes from the UID
  for (int i = 5; i > 2; i--) {
    Ws->_macAddrV2[6 - 1 - i] = Ws->_macAddrV2[i];
  }
  snprintf(Ws->sUIDV2, sizeof(Ws->sUIDV2), "%02d%02d%02d", Ws->_macAddrV2[0],
           Ws->_macAddrV2[1], Ws->_macAddrV2[2]);
  // Conversion to match integer UID sent by createMsgCheckinRequest()
  itoa(atoi(Ws->sUIDV2), Ws->sUIDV2, 10);

  // Calculate the length of device and UID strings
  WS_DEBUG_PRINTLN("Calculating device UID length...");
  size_t lenBoardId = strlen(Ws->_boardIdV2);
  size_t lenUID = strlen(Ws->sUIDV2);
  size_t lenDeviceUID = lenBoardId + lenUID + 1;

  // Attempt to allocate memory for the _device_uid
#ifdef USE_PSRAM
  _device_uidV2 = (char *)ps_malloc(sizeof(char) * lenDeviceUID);
#else
  _device_uidV2 = (char *)malloc(sizeof(char) * lenDeviceUID);
#endif

  // Check if memory allocation was successful
  if (_device_uidV2 == NULL) {
    WS_DEBUG_PRINTLN("ERROR: Unable to create device uid, Malloc failure");
    return false;
  }

  // Create the device identifier
  snprintf(_device_uidV2, lenDeviceUID, "%s%s", Ws->_boardIdV2, Ws->sUIDV2);

  return true;
}

/*!
    @brief    Generates MQTT client ID by prepending "io-wipper-" to existing
   device UID.
    @returns  Pointer to _mqtt_client_id, or NULL on failure.
*/
char *wippersnapper::generateMQTTClientID() {
  if (_device_uidV2 == NULL) {
    WS_DEBUG_PRINTLN("ERROR: Device UID not initialized");
    return NULL;
  }

  // Free existing client ID
  if (_mqtt_client_id != NULL) {
    free(_mqtt_client_id);
    _mqtt_client_id = NULL;
  }

  // Allocate memory for the client ID
  size_t clientIdLen = strlen("io-wipper-") + strlen(_device_uidV2) + 1;
  _mqtt_client_id = (char *)malloc(clientIdLen);
  if (_mqtt_client_id == NULL) {
    WS_DEBUG_PRINTLN("ERROR: Unable to allocate memory for MQTT client ID");
    return NULL;
  }

  // Build the client-id
  snprintf(_mqtt_client_id, clientIdLen, "io-wipper-%s", _device_uidV2);
  return _mqtt_client_id;
}

/*!
    @brief    Generates device-specific Wippersnapper control topics and
              subscribes to them.
    @returns  True if memory for control topics allocated successfully,
                False otherwise.
*/
bool wippersnapper::generateWSTopics() {
  // Calculate length for topic strings
  size_t lenSignalTopic = strlen(Ws->_configV2.aio_user) + WS_TOPIC_PREFIX_LEN +
                          strlen(_device_uidV2) + 1;

  // Attempt to allocate memory for the broker-to-device topic
#ifdef USE_PSRAM
  Ws->_topicB2d = (char *)ps_malloc(sizeof(char) * lenSignalTopic);
#else
  Ws->_topicB2d = (char *)malloc(sizeof(char) * lenSignalTopic);
#endif
  // Check if memory allocation was successful
  if (Ws->_topicB2d == NULL)
    return false;
  // Build the broker-to-device topic
  snprintf(Ws->_topicB2d, lenSignalTopic, "%s/ws-b2d/%s",
           Ws->_configV2.aio_user, _device_uidV2);
  // Subscribe to broker-to-device topic. The subscription's payload buffer
  // must be at least as large as the MQTT packet buffer so a B2D payload that
  // fits in the packet buffer is never truncated.
  _subscribeB2d = new Adafruit_MQTT_Subscribe(Ws->_mqttV2, Ws->_topicB2d, 1,
                                              WS_MQTT_BUFFER_SZ);
  if (_subscribeB2d == NULL) {
    WS_DEBUG_PRINTLN("[mqtt] ERROR: B2D subscription not created");
    free(Ws->_topicB2d);
    Ws->_topicB2d = NULL;
    return false;
  }
  WS_DEBUG_PRINT("[mqtt] b2d sub buf: lastread_max=");
  WS_DEBUG_PRINTVAR((uint32_t)_subscribeB2d->lastread_max);
  WS_DEBUG_PRINT(" mqtt_buf=");
  WS_DEBUG_PRINTLNVAR((uint32_t)Ws->_mqttV2->bufferSize());
  bool subOk = true;
  if (_subscribeB2d->lastread_max == 0) {
    WS_DEBUG_PRINTLN("[mqtt] ERROR: B2D subscription buffer alloc failed");
    subOk = false;
  } else if (_subscribeB2d->lastread_max < Ws->_mqttV2->bufferSize()) {
    WS_DEBUG_PRINTLN(
        "[mqtt] ERROR: B2D subscription buffer smaller than MQTT buffer");
    subOk = false;
  } else if (!Ws->_mqttV2->subscribe(_subscribeB2d)) {
    WS_DEBUG_PRINTLN("[mqtt] ERROR: subscribe to B2D topic failed");
    subOk = false;
  }
  if (!subOk) {
    free(Ws->_topicB2d);
    Ws->_topicB2d = NULL;
    delete _subscribeB2d;
    _subscribeB2d = NULL;
    return false;
  }
  _subscribeB2d->setCallback(cbBrokerToDevice);

  // Create global device to broker topic
  // Attempt to allocate memory for the broker-to-device topic
#ifdef USE_PSRAM
  Ws->_topicD2b = (char *)ps_malloc(sizeof(char) * lenSignalTopic);
#else
  Ws->_topicD2b = (char *)malloc(sizeof(char) * lenSignalTopic);
#endif
  // Check if memory allocation was successful
  if (Ws->_topicD2b == NULL) {
    // Release resources and return false
    free(Ws->_topicB2d);
    Ws->_topicB2d = NULL;
    delete _subscribeB2d;
    _subscribeB2d = NULL;
    return false;
  }

  // Build the broker-to-device topic
  snprintf(Ws->_topicD2b, lenSignalTopic, "%s/ws-d2b/%s",
           Ws->_configV2.aio_user, _device_uidV2);
  return true;
}

/*!
    @brief    Writes an error message to the serial and the filesystem,
                blinks WS_LED_STATUS_ERROR_RUNTIME pattern and hangs.
    @param    error
              The error message to write to the serial and filesystem.
*/
void wippersnapper::errorWriteHangV2(const char *error) {
#ifdef USE_TINYUSB
  // Print error and write it to the boot file
  _fileSystemV2->writeToBootOut(error);
  _fileSystemV2->writeToBootOut("\n");
  TinyUSBDevice.attach();
  delay(500);
#else
  // Print error
  WS_DEBUG_PRINTLNVAR(error);
#endif
  // Signal and hang forever
  while (1) {
    WS_DEBUG_PRINTLN("ERROR: Halted execution");
    WS_DEBUG_PRINTLNVAR(error);
    Ws->_wdt->feed();
    statusLEDBlink(WS_LED_STATUS_ERROR_RUNTIME);
    delay(ONE_SECOND_IN_MS);
  }
}

/*!
    @brief    Checks network and MQTT connectivity. Handles network
              re-connection and mqtt re-establishment.
    @param    initial_connect
                If true, the FSM operates the initial connection routine with a
   failure mode for sleep mode.
*/
void wippersnapper::NetworkFSM(bool initial_connect) {
  Ws->_wdt->feed();
  // Initial state
  fsm_net_t fsmNetwork;
  fsmNetwork = FSM_NET_CHECK_MQTT;
  int maxAttempts;
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  // Handle sleep mode network failures
  bool handle_sleep_mode_error =
      initial_connect && _sleep_controller->isSleepEnabled();
#endif
  while (fsmNetwork != FSM_NET_CONNECTED) {
    switch (fsmNetwork) {
    case FSM_NET_CHECK_MQTT:
      // WS_DEBUG_PRINTLN("Checking MQTT connection...");
      if (Ws->_mqttV2->connected()) {
        // WS_DEBUG_PRINTLN("Connected to Adafruit IO!");
        fsmNetwork = FSM_NET_CONNECTED;
        return;
      }
      // WS_DEBUG_PRINTLN("Not connected to Adafruit IO!");
      fsmNetwork = FSM_NET_CHECK_NETWORK;
      break;
    case FSM_NET_CHECK_NETWORK:
      // WS_DEBUG_PRINTLN("Checking network connection...");
      if (networkStatus() == WS_NET_CONNECTED) {
        WS_DEBUG_PRINTLN("Connected to WiFi!");
        fsmNetwork = FSM_NET_ESTABLISH_MQTT;
        break;
      }
      // WS_DEBUG_PRINTLN("Not connected to WiFi!");
      fsmNetwork = FSM_NET_ESTABLISH_NETWORK;
      break;
    case FSM_NET_ESTABLISH_NETWORK:
      // WS_DEBUG_PRINTLN("Establishing network connection...");
      WS_PRINTER.flush();
      // Perform a WiFi scan and check if SSID within
      // secrets.json is within the scanned SSIDs
      WS_DEBUG_PRINT("Performing a WiFi scan for SSID...");
      switch (check_valid_ssid()) {
      case WS_SSID_SCAN_SSID_FOUND:
        break;
      case WS_SSID_SCAN_NO_NETWORKS:
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
        if (handle_sleep_mode_error) {
          // Returns only after a light sleep wake, retry the connection
          _sleep_controller->HandleNetFSMFailure();
          _wdt->feed();
          fsmNetwork = FSM_NET_CHECK_MQTT;
          continue;
        }
#endif
        haltErrorV2("ERROR: No WiFi networks found, rebooting soon...",
                    WS_LED_STATUS_WIFI_CONNECTING);
        break;
      case WS_SSID_SCAN_SSID_NOT_FOUND:
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
        if (handle_sleep_mode_error) {
          // Returns only after a light sleep wake, retry the connection
          _sleep_controller->HandleNetFSMFailure();
          _wdt->feed();
          fsmNetwork = FSM_NET_CHECK_MQTT;
          continue;
        }
#endif
        haltErrorV2("ERROR: Unable to find WiFi network, rebooting soon...",
                    WS_LED_STATUS_WIFI_CONNECTING);
        break;
      case WS_SSID_SCAN_NO_IFACE:
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
        if (handle_sleep_mode_error) {
          // Returns only after a light sleep wake, retry the connection
          _sleep_controller->HandleNetFSMFailure();
          _wdt->feed();
          fsmNetwork = FSM_NET_CHECK_MQTT;
          continue;
        }
#endif
        haltErrorV2("ERROR: No network interface defined, rebooting soon...",
                    WS_LED_STATUS_WIFI_CONNECTING);
        break;
      default:
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
        if (handle_sleep_mode_error) {
          // Returns only after a light sleep wake, retry the connection
          _sleep_controller->HandleNetFSMFailure();
          _wdt->feed();
          fsmNetwork = FSM_NET_CHECK_MQTT;
          continue;
        }
#endif
        haltErrorV2("ERROR: Unknown WiFi scan result, rebooting soon...",
                    WS_LED_STATUS_WIFI_CONNECTING);
        break;
      }
      // Attempt to connect to wireless network
      maxAttempts = 5;
      while (maxAttempts > 0) {
        // blink before we connect
        statusLEDBlink(WS_LED_STATUS_WIFI_CONNECTING);
        _wdt->feed();
        // attempt to connect
        WS_DEBUG_PRINT("Connecting to WiFi (attempt #");
        WS_DEBUG_PRINTVAR(5 - maxAttempts);
        WS_DEBUG_PRINTLN(")");
        WS_PRINTER.flush();
        _wdt->feed();
        _connect();
        _wdt->feed();
        // did we connect?
        if (networkStatus() == WS_NET_CONNECTED)
          break;
        maxAttempts--;
      }
      // Validate connection
      if (networkStatus() != WS_NET_CONNECTED) {
        WS_DEBUG_PRINTLN("ERROR: Unable to connect to WiFi!");
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
        if (handle_sleep_mode_error) {
          // Returns only after a light sleep wake, retry the connection
          _sleep_controller->HandleNetFSMFailure();
          _wdt->feed();
          fsmNetwork = FSM_NET_CHECK_MQTT;
          continue;
        }
#endif
        haltErrorV2("ERROR: Unable to connect to WiFi, rebooting soon...",
                    WS_LED_STATUS_WIFI_CONNECTING);
      }

      fsmNetwork = FSM_NET_CHECK_NETWORK;
      break;
    case FSM_NET_ESTABLISH_MQTT:
      Ws->_mqttV2->setKeepAliveInterval(_brokerKeepAliveIntervalSeconds);
      // Attempt to connect
      maxAttempts = 5;
      while (maxAttempts > 0) {
        WS_DEBUG_PRINT("Connecting to AIO MQTT (attempt #");
        WS_DEBUG_PRINTVAR(5 - maxAttempts);
        WS_DEBUG_PRINTLN(")");
        WS_PRINTER.flush();
        WS_DEBUG_PRINT("WiFi Status: ");
        WS_DEBUG_PRINTLNVAR(networkStatus());
        WS_PRINTER.flush();
        _wdt->feed();
        statusLEDBlink(WS_LED_STATUS_MQTT_CONNECTING);
        _wdt->feed();
        int8_t mqttRC = Ws->_mqttV2->connect();
        _wdt->feed();
        if (mqttRC == WS_MQTT_CONNECTED) {
          fsmNetwork = FSM_NET_CHECK_MQTT;
          break;
        }
        WS_DEBUG_PRINT("MQTT Connection Error: ");
        WS_DEBUG_PRINTLNVAR(mqttRC);
        WS_DEBUG_PRINTLNVAR(Ws->_mqttV2->connectErrorString(mqttRC));
        WS_DEBUG_PRINTLN(
            "Unable to connect to Adafruit IO MQTT, retrying in 3 seconds...");
        delay(3 * ONE_SECOND_IN_MS);
        maxAttempts--;
      }
      if (fsmNetwork != FSM_NET_CHECK_MQTT) {
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
        if (handle_sleep_mode_error) {
          // Returns only after a light sleep wake, retry the connection
          _sleep_controller->HandleNetFSMFailure();
          _wdt->feed();
          fsmNetwork = FSM_NET_CHECK_MQTT;
          continue;
        }
#endif
        haltErrorV2(
            "ERROR: Unable to connect to Adafruit.IO MQTT, rebooting soon...",
            WS_LED_STATUS_MQTT_CONNECTING);
      }
      break;
    default:
      break;
    }
  }
}

/*!
    @brief    Prints an error to the serial and halts the hardware until
              the WDT bites.
    @param    error
              The desired error to print to serial.
    @param    ledStatusColor
              The desired color to blink.
    @param    reboot
              If true, the device will reboot after the WDT bites.
              If false, the device will not allow the WDT to bite and
              instead hang indefinitely, holding the WIPPER drive open
*/
void wippersnapper::haltErrorV2(const char *error,
                                ws_led_status_t ledStatusColor, bool reboot) {
  WS_DEBUG_PRINT("ERROR ");
  if (reboot) {
    WS_DEBUG_PRINT("[RESET]: ");
  } else {
    WS_DEBUG_PRINT("[HANG]: ");
  }
  WS_DEBUG_PRINTLNVAR(error);
  statusLEDSolid(ledStatusColor);
#ifdef USE_TINYUSB
  if (reboot) {
    // Disconnect from the host before the WDT resets the device, so the host
    // sees a clean unplug rather than a device that stops responding
    WS_PRINTER.flush();
    TinyUSBDevice.detach();
  }
#endif
  for (;;) {
    if (!reboot) {
      Ws->_wdt->feed(); // Feed the WDT indefinitely to hold the WIPPER drive
                        // open
    } else {
// Let the WDT fail out and reset!
#ifndef ARDUINO_ARCH_ESP8266
      delay(ONE_SECOND_IN_MS);
#else
      // Calls to delay() and yield() feed the ESP8266's
      // hardware and software watchdog timers, delayMicroseconds does not.
      delayMicroseconds(ONE_SECOND_IN_US);
#endif
    }
  }
}

/*!
    @brief    Prints " tag=<tag>" and a newline, terminating a
              "[mqtt] ... D2B ..." log line.
    @param    tag
              The DeviceToBroker payload tag (which_payload).
*/
static void printD2bTag(pb_size_t tag) {
  WS_DEBUG_PRINT(" tag=");
  WS_DEBUG_PRINTLNVAR((uint32_t)tag);
}

/*!
    @brief    Wraps and publishes a DeviceToBroker signal message
                to Adafruit IO.
    @param    which_payload
              The DeviceToBroker payload type.
    @param    payload
              The payload to publish.
    @returns  True if the signal message published successfully,
              False otherwise.
*/
bool wippersnapper::PublishD2b(pb_size_t which_payload, void *payload) {
  WS_DEBUG_PRINTLN("=> Publishing DeviceToBroker signal message...");

  // The MQTT client and D2B topic must exist before anything is published
  if (Ws->_mqttV2 == NULL || Ws->_topicD2b == NULL) {
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B not ready (client/topic null)");
    printD2bTag(which_payload);
    return false;
  }

  // Alloc memory on heap for the DeviceToBroker message
  ws_signal_DeviceToBroker *msg =
      (ws_signal_DeviceToBroker *)malloc(sizeof(ws_signal_DeviceToBroker));
  if (msg == NULL) {
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B msg alloc failed size=");
    WS_DEBUG_PRINTVAR((uint32_t)sizeof(ws_signal_DeviceToBroker));
    printD2bTag(which_payload);
    return false;
  }

  // Initialize DeviceToBroker message
  // NOTE: memset only - do not re-add `*msg =
  // ws_signal_DeviceToBroker_init_zero;` ESP8266's GCC rejects braced-list
  // re-assignment now that the initializer contains string-literal char-array
  // members (the i2c/uart pin name fields). memset is bit-identical to
  // init_zero for this all-static struct.
  memset(msg, 0, sizeof(ws_signal_DeviceToBroker));

  // Fill generic signal payload with the payload from the args.
  switch (which_payload) {
  case ws_signal_DeviceToBroker_error_tag:
    msg->which_payload = ws_signal_DeviceToBroker_error_tag;
    msg->payload.error = *(ws_error_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_checkin_tag:
    msg->which_payload = ws_signal_DeviceToBroker_checkin_tag;
    msg->payload.checkin = *(ws_checkin_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_digital_tag:
    msg->which_payload = ws_signal_DeviceToBroker_digital_tag;
    msg->payload.digital = *(ws_digital_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_analog_tag:
    msg->which_payload = ws_signal_DeviceToBroker_analog_tag;
    msg->payload.analog = *(ws_analog_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_ds18x20_tag:
    msg->which_payload = ws_signal_DeviceToBroker_ds18x20_tag;
    msg->payload.ds18x20 = *(ws_ds18x20_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_uart_tag:
    msg->which_payload = ws_signal_DeviceToBroker_uart_tag;
    msg->payload.uart = *(ws_uart_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_i2c_tag:
    msg->which_payload = ws_signal_DeviceToBroker_i2c_tag;
    msg->payload.i2c = *(ws_i2c_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_gps_tag:
    msg->which_payload = ws_signal_DeviceToBroker_gps_tag;
    msg->payload.gps = *(ws_gps_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_telemetry_tag:
    msg->which_payload = ws_signal_DeviceToBroker_telemetry_tag;
    msg->payload.telemetry = *(ws_telemetry_D2B *)payload;
    break;
  case ws_signal_DeviceToBroker_sleep_tag:
    msg->which_payload = ws_signal_DeviceToBroker_sleep_tag;
    msg->payload.sleep = *(ws_sleep_D2B *)payload;
    break;
  default:
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B invalid payload tag");
    printD2bTag(which_payload);
    free(msg);
    return false;
  }

  // Get the encoded size of the signal message
  size_t szMessageBuf;
  if (!pb_get_encoded_size(&szMessageBuf, ws_signal_DeviceToBroker_fields,
                           msg)) {
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B encoded size failed");
    printD2bTag(which_payload);
    free(msg);
    return false;
  }

  // Refuse messages that will not fit in the MQTT packet buffer, rather than
  // letting Adafruit_MQTT::publishPacket() send them truncated. This runs
  // before the msgBuf VLA so an oversized message never takes stack space.
  // Overhead: fixed header (1) + remaining-length varint (max 4) + topic
  // length (2) + topic + QoS 1 packet id (2)
  size_t mqttBufSz = Ws->_mqttV2->bufferSize();
  size_t d2bOverhead = 1 + 4 + 2 + strlen(Ws->_topicD2b) + 2;
  if (mqttBufSz <= d2bOverhead || szMessageBuf > mqttBufSz - d2bOverhead) {
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B too large payload=");
    WS_DEBUG_PRINTVAR((uint32_t)szMessageBuf);
    WS_DEBUG_PRINT(" max=");
    if (mqttBufSz > d2bOverhead) {
      WS_DEBUG_PRINTVAR((uint32_t)(mqttBufSz - d2bOverhead));
    } else {
      WS_DEBUG_PRINTVAR((uint32_t)0);
    }
    printD2bTag(which_payload);
    free(msg);
    return false;
  }

  // Size the message buffer to fit the encoded d2b message
  uint8_t msgBuf[szMessageBuf];
  // Encode the signal message into the buffer. ws_pb_encode() prints the
  // nanopb error string itself on failure.
  pb_ostream_t stream = pb_ostream_from_buffer(msgBuf, szMessageBuf);
  if (!ws_pb_encode(&stream, ws_signal_DeviceToBroker_fields, msg)) {
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B encode failed size=");
    WS_DEBUG_PRINTVAR((uint32_t)szMessageBuf);
    printD2bTag(which_payload);
    free(msg);
    return false;
  }

#if defined(WS_DEBUG) && (WS_DEBUG_PROTO == 1)
  // Hex dump of the raw outgoing payload
  WS_PRINTER.print("[proto] D2B payload, len=");
  WS_PRINTER.println((unsigned)szMessageBuf);
  for (size_t i = 0; i < szMessageBuf; i++) {
    if (msgBuf[i] < 0x10) {
      WS_PRINTER.print('0');
    }
    WS_PRINTER.print(msgBuf[i], HEX);
  }
  WS_PRINTER.println();
#endif
  // Attempt to publish the signal message to the broker
  WS_DEBUG_PRINTLN("Publishing signal message to broker...");
  // BrokerToDevice messages that arrive during the publish wait until it is
  // done and its memory is freed
  bool was_busy = b2dBusy;
  b2dBusy = true;
  if (!Ws->_mqttV2->publish(Ws->_topicD2b, msgBuf, szMessageBuf, 1)) {
    WS_DEBUG_PRINT("[mqtt] TX ERROR: D2B publish failed size=");
    WS_DEBUG_PRINTVAR((uint32_t)szMessageBuf);
    printD2bTag(which_payload);
    free(msg);
    if (!was_busy)
      finishBrokerToDevice();
    return false;
  }

  WS_DEBUG_PRINTLN("Published!");
  WS_DEBUG_PRINT("[mqtt] D2B tx ok tag=");
  WS_DEBUG_PRINTVAR((uint32_t)which_payload);
  WS_DEBUG_PRINT(" size=");
  WS_DEBUG_PRINTLNVAR((uint32_t)szMessageBuf);
  // Free the allocated message's memory
  free(msg);
  if (!was_busy)
    finishBrokerToDevice();
  return true;
}

/*!
    @brief  Pings the MQTT broker within the keepalive interval
            to keep the connection alive. Blinks the keepalive LED
            every STATUS_LED_KAT_BLINK_TIME milliseconds.
*/
void wippersnapper::pingBrokerV2() {
  Ws->_wdt->feed();
  // if it's past time to send the next ping
  if (millis() > (_prv_pingV2 + WS_DEVICE_PING_MS)) {
    WS_DEBUG_PRINT("Sending MQTT PING: ");
    if (Ws->_mqttV2->ping()) {
      WS_DEBUG_PRINTLN("SUCCESS!");
    } else {
      WS_DEBUG_PRINTLN("FAILURE! Running network FSM...");
      Ws->_mqttV2->disconnect();
      NetworkFSM();
    }
    _prv_pingV2 = millis();
    WS_DEBUG_PRINT("WiFi RSSI: ");
    WS_DEBUG_PRINTLNVAR(getRSSI());
  }
  // Blink the status LED to indicate that the device is still alive
  BlinkKATStatus();
}

/*!
    @brief  Blinks the status LED every STATUS_LED_KAT_BLINK_TIME
            milliseconds to indicate that the device is still alive.
*/
void wippersnapper::BlinkKATStatus() {
  if (millis() > (_prvKATBlinkV2 + STATUS_LED_KAT_BLINK_TIME)) {
    statusLEDBlink(WS_LED_STATUS_HEARTBEAT);
    _prvKATBlinkV2 = millis();
  }
}

/*!
    @brief  Blinks the status LED at a configurable interval for offline mode.
            Interval is parsed from config.json, defaults to 60 seconds.
*/
void wippersnapper::blinkOfflineHeartbeat() {
  if (_sdCardV2 == nullptr)
    return;

  if (millis() > (_sdCardV2->getPreviousHeartbeatIntervalMs() +
                  _sdCardV2->getHeartbeatIntervalMs())) {
    statusLEDBlink(WS_LED_STATUS_HEARTBEAT);
    _sdCardV2->setPreviousHeartbeatIntervalMs(millis());
  }
}

/*!
    @brief  Process incoming packets from the Adafruit IO MQTT broker for
            WS_MQTT_POLL_TIMEOUT_MS. Stops reading as soon as a
            components.Add is pending, so ComponentsController::update()
            applies it before any later message is read.
*/
void wippersnapper::ProcessPackets() {
  // NetworkFSM(); // NOTE: Removed for now, causes error with virtual
  // _connect() method when caused with Ws object in another file.
  Ws->_wdt->feed();
  // Adafruit_MQTT::processPackets(), with a stop once a components.Add is
  // pending: messages sent after the Add stay unread until it is applied
  uint32_t start = millis();
  uint32_t elapsed = 0;
  while (!Ws->_components_controller->hasPendingAdds() &&
         elapsed < WS_MQTT_POLL_TIMEOUT_MS) {
    Adafruit_MQTT_Subscribe *sub = Ws->_mqttV2->readSubscription(
        (int16_t)(WS_MQTT_POLL_TIMEOUT_MS - elapsed));
    if (sub != nullptr)
      Ws->_mqttV2->processSubscriptionPacket(sub);
    elapsed = millis() - start;
  }
}

/*!
    @brief    Prints information about the Ws device to the serial monitor.
*/
void PrintDeviceInfo() {
  WS_DEBUG_PRINTLN("-------Device Information-------");
  WS_DEBUG_PRINTLN("Firmware Version: " WS_VERSION WS_BUILD);
#ifdef WS_PB_BUNDLE_VERSION
  WS_DEBUG_PRINTLN("Protobuf Bundle Version: " WS_PB_BUNDLE_VERSION);
#else
  WS_DEBUG_PRINTLN("ERROR: Protobuf Bundle Version missing");
#endif
  WS_DEBUG_PRINTLN("API: Version 2");
  WS_DEBUG_PRINT("Board ID: ");
  WS_DEBUG_PRINTLNVAR(BOARD_ID);
  WS_DEBUG_PRINT("Adafruit.io User: ");
  WS_DEBUG_PRINTLNVAR(Ws->_configV2.aio_user);
  // Surface non-production broker details (mirrors v1's printDeviceInfo())
  if (strncmp(Ws->_configV2.aio_url, "io.adafruit.com", 16) != 0) {
    WS_DEBUG_PRINT("Adafruit.io URL: ");
    WS_DEBUG_PRINTLNVAR(Ws->_configV2.aio_url);
    WS_DEBUG_PRINT("Adafruit.io Port: ");
    WS_DEBUG_PRINTLNVAR(Ws->_configV2.io_port);
  }
  WS_DEBUG_PRINT("WiFi Network: ");
  WS_DEBUG_PRINTLNVAR(Ws->_configV2.network.ssid);

  char sMAC[18] = {0};
  sprintf(sMAC, "%02X:%02X:%02X:%02X:%02X:%02X", Ws->_macAddrV2[0],
          Ws->_macAddrV2[1], Ws->_macAddrV2[2], Ws->_macAddrV2[3],
          Ws->_macAddrV2[4], Ws->_macAddrV2[5]);
  WS_DEBUG_PRINT("MAC Address: ");
  WS_DEBUG_PRINTLNVAR(sMAC);
  WS_DEBUG_PRINTLN("-------------------------------");

// (ESP32-Only) - Print reset reason
#ifdef ARDUINO_ARCH_ESP32
  esp_reset_reason_t r = esp_reset_reason();
  WS_DEBUG_PRINT("ESP Reset Reason: ");
  WS_DEBUG_PRINTLNVAR(resetReasonName(r));
#endif
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  // If reset was caused by sleep wakeup, print the wakeup reason
  if (Ws->_sleep_controller->DidWakeFromSleep()) {
    WS_DEBUG_PRINT("Sleep Wakeup Reason: ");
    WS_DEBUG_PRINTLNVAR(Ws->_sleep_controller->GetWakeupReasonName());
    WS_DEBUG_PRINT("Prv. Sleep Mode: ");
    WS_DEBUG_PRINTLNVAR(Ws->_sleep_controller->GetPrvSleepMode());
    WS_DEBUG_PRINT("Total Sleep Duration (sec): ");
    WS_DEBUG_PRINTLNVAR(Ws->_sleep_controller->GetSleepDurationSecs());
  }
#endif
}

/*!
    @brief    Connects to Adafruit IO+ wippersnapper broker.
*/
void wippersnapper::connect() {
  WS_DEBUG_PRINTLN("Adafruit.io WipperSnapper");
  // Tagged build line for HIL / log parsers - keep the format stable
  WS_DEBUG_PRINTLN("[ws:boot] build=" WS_VERSION WS_BUILD);
#ifdef WS_PB_BUNDLE_VERSION
  WS_DEBUG_PRINTLN("[ws:boot] protobuf bundle=" WS_PB_BUNDLE_VERSION);
#else
  WS_DEBUG_PRINTLN("[ws:boot] ERROR: protobuf bundle version missing "
                   "(src/protos/VERSION not found at build time)");
#endif
  // Dump device info to the serial monitor
  PrintDeviceInfo();

  _brokerKeepAliveIntervalSeconds = WS_BROKER_KEEPALIVE_MS / ONE_SECOND_IN_MS;

  Ws->error_handler = new ErrorHandler();

  // enable global WDT
  if (!Ws->_wdt->enable(WS_TIMEOUT_WDT)) {
    haltErrorV2("Unable to enable watchdog timer!");
  }

  // Generate device identifier
  if (!generateDeviceUID()) {
    haltErrorV2("Unable to generate Device UID");
  }
  WS_DEBUG_PRINT("Device UID: io-wipper-");
  WS_DEBUG_PRINTLNVAR(_device_uidV2);

  // If we are running in offline mode, we skip the network setup
  // and MQTT connection process and jump to the offline device config process
  // NOTE: After this, bail out of this function and run the app loop!!!
  // TODO: This is kinda gnarly, refactor into its own function?
  if (Ws->_sdCardV2->isModeOffline() == true) {
    WS_DEBUG_PRINTLN("[Offline] Running device configuration...");
// If debug mode, wait for serial config
#ifdef OFFLINE_MODE_DEBUG
    Ws->_sdCardV2->waitForSerialConfig();
#endif
    // Parse the JSON file
    if (!Ws->_sdCardV2->parseConfigFile())
      haltErrorV2("Failed to parse config.json!");
    WS_DEBUG_PRINTLN("[Offline] Attempting to configure hardware...");
#ifndef OFFLINE_MODE_DEBUG
    if (!Ws->_sdCardV2->CreateNewLogFile())
      haltErrorV2("Unable to create new .log file on SD card!");
#endif
    // Call the TL signal decoder to parse the incoming JSON data
    callDecodeB2D();
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
    // Arm sleep only now that components are added, an ext0 wakeup pin must
    // already be configured by the Digital or Analog controller
    if (!Ws->_sdCardV2->ApplySleepConfig())
      haltErrorV2("Failed to configure sleep from config.json!");
#endif
    WS_DEBUG_PRINTLN("[Offline] Hardware configured, skipping network setup "
                     "and running app...");
    // Blink status LED to green to indicate successful configuration
    statusLEDFlashConnected(500);
    return;
  } else {
    // If SD init failed during provisioning and we're not offline,
    // we can only proceed if this instance supports networking.
    if ((!Ws->_sdCardV2 || !Ws->_sdCardV2->isSDCardInitialized()) &&
        !isWiFiAdapterInstance()) {
      haltErrorV2("SD initialization failed, offline mode failure; cannot "
                  "fallback to online mode on a non-network adapter.\nCheck SD "
                  "wiring/CS pin and config.json.");
    }

    WS_DEBUG_PRINTLN("Running in online mode...");
  }

  // Configures an Adafruit Arduino MQTT object
  WS_DEBUG_PRINTLN("Setting up MQTT client...");
  char *mqttClientId = generateMQTTClientID();
  if (mqttClientId == NULL) {
    haltErrorV2("Unable to generate MQTT client ID");
    return;
  }
  uint32_t heapBefore = WS_FREE_HEAP();
  setupMQTTClient(mqttClientId);
  uint32_t heapAfter = WS_FREE_HEAP();
  if (Ws->_mqttV2 == NULL) {
    WS_DEBUG_PRINTLN("[mqtt] ERROR: MQTT client not created");
    haltErrorV2("Unable to create MQTT client");
    return;
  }
  WS_DEBUG_PRINT("[mqtt] buf alloc: requested=");
  WS_DEBUG_PRINTVAR((uint32_t)WS_MQTT_BUFFER_SZ);
  WS_DEBUG_PRINT(" got=");
  WS_DEBUG_PRINTVAR((uint32_t)Ws->_mqttV2->bufferSize());
  WS_DEBUG_PRINT(" heap_before=");
  WS_DEBUG_PRINTVAR(heapBefore);
  WS_DEBUG_PRINT(" heap_after=");
  WS_DEBUG_PRINTLNVAR(heapAfter);
  if (Ws->_mqttV2->bufferSize() == 0) {
    WS_DEBUG_PRINTLNVAR(Ws->_mqttV2->connectErrorString(-3));
    haltErrorV2("Unable to allocate MQTT buffer");
    return;
  }
  WS_DEBUG_PRINTLN("Set up MQTT client successfully!");

  WS_DEBUG_PRINTLN("Generating device's MQTT topics...");
  if (!generateWSTopics()) {
    haltErrorV2("Unable to allocate space for MQTT topics");
  }
  WS_DEBUG_PRINTLN("Generated device's MQTT topics successfully!");
  // Print out topics (TODO: Remove in Beta)
  WS_DEBUG_PRINT("Broker to Device Topic: ");
  WS_DEBUG_PRINTLNVAR(Ws->_topicB2d);
  WS_DEBUG_PRINT("Device to Broker Topic: ");
  WS_DEBUG_PRINTLNVAR(Ws->_topicD2b);

  // Connect to Network
  WS_DEBUG_PRINTLN("Running Network FSM...");
// Connect to wireless network and Adafruit IO's MQTT broker
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  bool sleepMode = _sleep_controller && _sleep_controller->isSleepEnabled();
  NetworkFSM(sleepMode);
#else
  NetworkFSM();
#endif
  Ws->_wdt->feed();
  WS_DEBUG_PRINTLN("Connected to Adafruit IO");

  checkin();

  // Flash green to indicate successful configuration, then off for runtime
  statusLEDFlashConnected();

  WS_DEBUG_PRINTLN("Running app loop...");
}

/*!
    @brief    Publishes a CheckinRequest and blocks until the broker's
              CheckinResponse has been handled.
    @param    timeout_ms
              Time to wait for the response, in milliseconds. 0 halts on a
              publish failure and waits for the WDT to reset the device if no
              response arrives.
    @param    wake
              True if checking in after a light sleep wake, where the
              response is reconciled against the last one applied.
    @returns  True if the response was handled, False on a publish failure or
              timeout.
*/
bool wippersnapper::checkin(uint32_t timeout_ms, bool wake) {
  // TODO: Possibly refactor checkin process into a component class
  // for clarity
  // TODO: Remove logging from checkin process,
  // but only after we test on staging
  Ws->CheckInModel = new CheckinModel();
  Ws->CheckInModel->SetWakeCheckin(wake);
  WS_DEBUG_PRINTLN("Creating checkin request...");
  // Publish the checkin request
  bool got_response = false;
  if (!Ws->CheckInModel->Checkin(BOARD_ID, WS_VERSION)) {
    if (timeout_ms == 0)
      haltErrorV2("ERROR: Unable to create and/or checkin request");
    WS_DEBUG_PRINTLN("ERROR: Unable to create and/or checkin request");
  } else {
    WS_DEBUG_PRINTLN("Published checkin request...");
    // Poll for checkin response
    WS_DEBUG_PRINTLN("Waiting for checkin response...");
    Ws->_wdt->feed();
    // NOTE: Without a timeout, if we do not receive a response within a
    // certain time frame, the WDT will reset the device and try again
    unsigned long start = millis();
    while (!Ws->CheckInModel->GotResponse() &&
           (timeout_ms == 0 || (millis() - start) < timeout_ms)) {
      Ws->_mqttV2->processPackets(
          WS_MQTT_POLL_TIMEOUT_MS); // TODO: Test with lower timeout value
      pingBrokerV2();               // Keep MQTT connection alive
    }
    got_response = Ws->CheckInModel->GotResponse();
    if (!got_response) {
      WS_DEBUG_PRINTLN("ERROR: Timed out waiting for checkin response");
    } else {
      // Apply the response now the MQTT callback has returned
      pb_istream_t response = Ws->CheckInModel->GetStoredResponse();
      applyCheckinResponse(&response);
      // Publish the complete response message to indicate the checkin routine
      // is done and the device is ready for use. Done here rather than in the
      // response callback, which may run inside pingBrokerV2() while it waits
      // for a PINGRESP: publishing there consumed the PINGRESP while waiting
      // for the PUBACK ("Dropped a packet"), failing the ping and forcing a
      // reconnect.
      // Without Complete, IO and the device are out of sync (the response is
      // already applied), so retry and then reboot to check in afresh rather
      // than run or sleep with a mismatched config.
      bool completed = false;
      for (int attempt = 0; attempt < 3 && !completed; attempt++) {
        completed = Ws->CheckInModel->Complete();
        if (!completed) {
          WS_DEBUG_PRINTLN("ERROR: Unable to publish checkin complete message");
          Ws->_wdt->feed();
        }
      }
      if (!completed) {
        haltErrorV2("ERROR: Unable to publish checkin complete message, "
                    "rebooting soon...");
      }
      Ws->CheckInModel->SaveResponseHash();
      WS_DEBUG_PRINTLN("Completed checkin process!");
    }
  }
  // Perform cleanup for checkin process, we don't need it anymore
  delete Ws->CheckInModel;
  Ws->CheckInModel = nullptr;
  return got_response;
}

/*!
    @brief    Determines which loop() to call depending on the power mode.
*/
void wippersnapper::run() {
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
  while (true) {
    // Sleep mode may be enabled during runtime
    while (!Ws->_sleep_controller->isSleepEnabled()) {
      loop();
    }
    // Sleep is enabled: feed the TWDT and hand control to loopSleep()
    WS_DEBUG_PRINTLN("[app] Sleep enabled, entering loopSleep()");
    Ws->_wdt->feed();
    // Start a fresh cycle, a previous one may have been cut short by a
    // SleepConfig disabling sleep, leaving a stale timer and controller flags
    ResetAllControllerFlags();
    _loop_start_time = 0;
    _loop_timer_started = false;
    // A checkin after a light sleep wake may disable sleep again
    while (Ws->_sleep_controller->isSleepEnabled()) {
      loopSleep();
    }
    WS_DEBUG_PRINTLN("[app] Sleep disabled, entering loop()");
  }
#else
  while (true) {
    loop();
  }
#endif
}

void wippersnapper::loop() {
  Ws->_wdt->feed();
  if (!Ws->_sdCardV2->isModeOffline()) {
    // Handle networking functions
    NetworkFSM();
    pingBrokerV2();
    // Process incoming packets from wippersnapper MQTT Broker, stopping at a
    // components.Add so update() applies it before later messages
    ProcessPackets();
  } else {
    blinkOfflineHeartbeat();
  }

  // Apply runtime component adds received outside the MQTT callback
  Ws->_components_controller->update();

  // Process all digital events
  Ws->digital_controller->update();

  // Process all analog input events
  Ws->analog_controller->update();

  // Process all DS18x20 sensor events
  Ws->_ds18x20_controller->update();

  // Process I2C driver events
  Ws->_i2c_controller->update();

  // Process UART driver events
  Ws->_uart_controller->update();

  // Process GPS controller events
  Ws->_gps_controller->update();

  // Process telemetry (RSSI, boot reason, etc.) events
  Ws->_telemetry_controller->update();

  // Update display status bars
  Ws->_display_controller->update(getRSSI(), Ws->_mqttV2->connected());
}

#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2350)
/*!
    @brief    loop() variant that uses a component-driven readiness tracking and
   a global timer for run duration and entrypoints for sleep management.
*/
void wippersnapper::loopSleep() {
  // NOTE: loopSleep() will eventually lead to sleep entry, either by
  // component-driven sleep readiness or by global timestamp expiration.

  // Track when the loop started for run duration timeout
  if (!_loop_timer_started) {
    _loop_start_time = millis();
    _loop_timer_started = true;
  }

  Ws->_wdt->feed();

  if (!Ws->_sdCardV2->isModeOffline()) {
    // Handle networking functions
    NetworkFSM();
    pingBrokerV2();
    // Process incoming packets from wippersnapper MQTT Broker, stopping at a
    // components.Add so update() applies it before later messages
    ProcessPackets();
  }

  // Apply runtime component adds received outside the MQTT callback. No
  // periodic data, so not tracked for completion
  Ws->_components_controller->update();

  // Track completion of all controllers
  bool all_controllers_complete = true;

  if (!Ws->digital_controller->UpdateComplete()) {
    Ws->digital_controller->update(true);
    all_controllers_complete = false;
  }

  if (!Ws->analog_controller->UpdateComplete()) {
    Ws->analog_controller->update(true);
    all_controllers_complete = false;
  }

  if (!Ws->_ds18x20_controller->UpdateComplete()) {
    Ws->_ds18x20_controller->update(true);
    all_controllers_complete = false;
  }

  if (!Ws->_i2c_controller->UpdateComplete()) {
    Ws->_i2c_controller->update(true);
    all_controllers_complete = false;
  }

  if (!Ws->_uart_controller->UpdateComplete()) {
    Ws->_uart_controller->update(true);
    all_controllers_complete = false;
  }

  if (!Ws->_gps_controller->UpdateComplete()) {
    Ws->_gps_controller->update(true);
    all_controllers_complete = false;
  }

  if (!Ws->_telemetry_controller->UpdateComplete()) {
    Ws->_telemetry_controller->update(true);
    all_controllers_complete = false;
  }

  // Has this wake cycle's loopSleep() duration expired? If it has, it's a
  // hard-deadline and the MCU sleeps regardless of controller status
  bool has_deadline_expired = false;
  if (Ws->_sleep_controller->getRunDurationMs() > 0 &&
      (millis() - _loop_start_time) >=
          Ws->_sleep_controller->getRunDurationMs()) {
    has_deadline_expired = true;
  }

  // Controllers haven't completed and the deadline hasn't expired, so hold off
  // sleep and exec. loopSleep() again
  if (!all_controllers_complete && !has_deadline_expired) {
    return;
  }

  // Let's begin the sleep process. All controllers are complete or the deadline
  // has expired, so we can enter sleep mode.
  if (!Ws->_sleep_controller->publishMsgGoodnight()) {
    if (!has_deadline_expired) {
      WS_DEBUG_PRINTLN("[app] Failed to publish Goodnight message, holding off "
                       "sleep to retry...");
      return;
    }
    WS_DEBUG_PRINTLN("[app] Failed to publish Goodnight message, sleeping "
                     "anyway (deadline reached)!");
  }

  // Reset all flags and variables for use in the next loopsleep() (for light
  // sleep mode)
  ResetAllControllerFlags();
  _loop_start_time = 0;
  _loop_timer_started = false;

  // Disconnect from MQTT Broker and WiFi before sleep to prevent issues with
  // connection state on-wake
  if (!Ws->_sdCardV2->isModeOffline() && Ws->_mqttV2 != nullptr) {
    if (Ws->_mqttV2->disconnect()) {
      WS_DEBUG_PRINTLN("[app] Disconnected from IO.");
    } else {
      WS_DEBUG_PRINTLN("[app] Failed to disconnect from IO.");
    }
  }
  // wait a bit before attempting to disconnect from WiFi
  delay(500);

  // Attempt to disconnect from WiFi
  if (disconnect(true)) {
    WS_DEBUG_PRINTLN("[app] Disconnected from WiFi.");
  } else {
    WS_DEBUG_PRINTLN("[app] Failed to disconnect from WiFi.");
  }

  // Enter sleep
  if (all_controllers_complete) {
    WS_DEBUG_PRINTLN("[app] All components updated, entering sleep...");
  } else {
    WS_DEBUG_PRINTLN("[app] loopSleep() duration elapsed, entering sleep...");
  }
  while (true) {
    Ws->_sleep_controller->StartSleep();

    // For light sleep, we woke up here
    Ws->_sleep_controller->WakeFromLightSleep();
    if (Ws->_sdCardV2->isModeOffline())
      break;
    // Reconnect WiFi/MQTT after light sleep wake
    WS_DEBUG_PRINTLN("[app] Reconnecting network after light sleep wake...");
    NetworkFSM(true);
    // Sync with IO before sleeping again, an unchanged response is skipped
    WS_DEBUG_PRINTLN("[app] Checking in after light sleep wake...");
    if (checkin(WS_TIMEOUT_WAKE_CHECKIN, true)) {
      // Green: connected to WiFi and IO, running the loop
      statusLEDFlashConnected();
      break;
    }
    // Save battery: sleep again with the existing config, retry on next wake
    WS_DEBUG_PRINTLN("[app] Wake checkin failed, going back to sleep...");
    if (Ws->_mqttV2 != nullptr)
      Ws->_mqttV2->disconnect();
    disconnect(true);
  }
  // For light sleep, this allows the next loopSleep() cycle to begin
}

/*!
    @brief  Resets all controller polling flags for use
            in the next loopsleep() cycle.
*/
void wippersnapper::ResetAllControllerFlags() {
  Ws->digital_controller->ResetFlags();
  Ws->analog_controller->ResetFlags();
  Ws->_ds18x20_controller->ResetFlags();
  Ws->_i2c_controller->ResetFlags();
  Ws->_uart_controller->ResetFlags();
  Ws->_gps_controller->ResetFlags();
  Ws->_telemetry_controller->ResetFlags();
}

#endif // ARDUINO_ARCH_ESP32 || ARDUINO_ARCH_RP2350
