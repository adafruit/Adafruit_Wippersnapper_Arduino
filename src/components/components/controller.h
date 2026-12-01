/*!
 * @file src/components/components/controller.h
 *
 * Controller for the components.proto API, applies bulk component messages
 * (Add) during checkin and at runtime.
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
#ifndef WS_COMPONENTS_CONTROLLER_H
#define WS_COMPONENTS_CONTROLLER_H
// Defined before wippersnapper.h, which includes checkin/model.h that uses
// them
/*!
    @brief  Which component adds a decode pass of a components.Add applies.
*/
enum AddsPass {
  ADDS_PASS_ALL,       ///< Every type (RemoveStaleComponents() marking)
  ADDS_PASS_EXPANDERS, ///< Expanders only, applied first
  ADDS_PASS_OTHERS     ///< Every type but expanders
};

/*!
    @brief  How to apply a component Add, see decideAddAction().
*/
enum AddAction {
  ADD_ACTION_ADD,     ///< New component, add it
  ADD_ACTION_REPLACE, ///< Existing component changed, replace it
  ADD_ACTION_SKIP     ///< Existing component unchanged, leave it alone
};

#include "wippersnapper.h"

#define WS_COMPONENTS_MAX_PENDING_ADDS                                         \
  2 ///< Runtime components.Add messages stored until update() applies them

class wippersnapper; ///< Forward declaration
class CheckinModel;  ///< Forward declaration

/*!
    @brief  Routes messages from the components.proto API and applies the
            component Adds within a components.Add, for both the checkin
            response and runtime messages.
*/
class ComponentsController {
public:
  ComponentsController();
  ~ComponentsController();
  // Runtime components.B2D
  bool router(pb_istream_t *stream);
  void update();
  bool hasPendingAdds();
  // These functions are reused by both checkin and runtime add messages
  // Must be paired: call endAdds() after every beginAdds(), with no early
  // return in between, or _checkin and _display_add outlive the decode
  void beginAdds(CheckinModel *checkin);
  void endAdds();
  void wireAddCallbacks(ws_components_Add *add, AddsPass pass);
  uint16_t getTotalAdds();
  uint16_t getFailedAdds();

private:
  bool decodeAdds(pb_istream_t *stream, AddsPass pass);
  static bool cbWireAddCallbacks(pb_istream_t *stream, const pb_field_t *field,
                                 void **arg);
  static bool cbDigitalAdds(pb_istream_t *stream, const pb_field_t *field,
                            void **arg);
  static bool cbAnalogAdds(pb_istream_t *stream, const pb_field_t *field,
                           void **arg);
  static bool cbServoAdds(pb_istream_t *stream, const pb_field_t *field,
                          void **arg);
  static bool cbPWMAdds(pb_istream_t *stream, const pb_field_t *field,
                        void **arg);
  static bool cbPixelsAdds(pb_istream_t *stream, const pb_field_t *field,
                           void **arg);
  static bool cbDs18x20Adds(pb_istream_t *stream, const pb_field_t *field,
                            void **arg);
  static bool cbUartAdds(pb_istream_t *stream, const pb_field_t *field,
                         void **arg);
  static bool cbI2cAdds(pb_istream_t *stream, const pb_field_t *field,
                        void **arg);
  static bool cbTelemetryAdds(pb_istream_t *stream, const pb_field_t *field,
                              void **arg);
  static bool cbDisplayAdds(pb_istream_t *stream, const pb_field_t *field,
                            void **arg);
  static bool cbExpanderAdds(pb_istream_t *stream, const pb_field_t *field,
                             void **arg);
  bool skipFailedAdd(pb_istream_t *stream, const pb_istream_t *raw,
                     const char *add_type);
  AddAction decideAddAction(const pb_istream_t *raw, pb_size_t type,
                            const pb_msgdesc_t *remove_fields,
                            const void *remove_msg);
  bool recordAdd(pb_size_t type, bool added);
  AddsPass _pass = ADDS_PASS_ALL;   ///< Adds the runtime decode
                                    ///< pass applies
  CheckinModel *_checkin = nullptr; ///< Checkin reconciling the adds, nullptr
                                    ///< for runtime adds
  uint16_t _total_adds = 0;         ///< Component adds seen
  uint16_t _failed_adds = 0;        ///< Component adds that failed
  std::vector<std::vector<uint8_t>>
      _pending_adds;                   ///< Raw runtime components.B2D messages,
                                       ///< applied outside the MQTT callback
  const char *_router_error = nullptr; ///< Last router() failure, published by
                                       ///< update() outside the MQTT callback
  ws_display_Add *_display_add =
      nullptr; ///< Display add decode buffer (~1.8KB), allocated on the
               ///< first display add of a decode and freed by endAdds()
};
extern wippersnapper *Ws; ///< Wippersnapper V2 instance
#endif                    // WS_COMPONENTS_CONTROLLER_H
