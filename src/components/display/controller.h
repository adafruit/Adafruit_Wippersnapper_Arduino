/*!
 * @file src/components/display/controller.h
 *
 * Controller for the display API (V2)
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Tyeth Gundry 2025 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#ifndef WS_DISPLAY_CONTROLLER_H
#define WS_DISPLAY_CONTROLLER_H
#include "hardware.h"
#include "wippersnapper.h"

#define MAX_DISPLAYS 4 ///< Maximum number of displays

class wippersnapper;   ///< Forward declaration
class DisplayHardware; ///< Forward declaration

/*!
    @brief  Routes messages using the display.proto API to the
            appropriate hardware classes, controls and tracks
            the state of displays.
*/
class DisplayController {
public:
  DisplayController();
  ~DisplayController();
  bool Router(pb_istream_t *stream);
  void RemoveAll();
  bool Handle_Display_Add(ws_display_Add *msg);
  bool Handle_Display_Remove(ws_display_Remove *msg);
  bool Handle_Display_Write(ws_display_Write *msg);
  void PublishDisplayComponentError(ws_display_Descriptor iface,
                                    const char *error);
  static ws_display_Descriptor
  identityDescriptor(const ws_display_Descriptor &desc);
  void update(int32_t rssi, bool is_connected);
  void setBacklights(bool on);
  void reinitFromLightSleep();

private:
  DisplayHardware *_displays[MAX_DISPLAYS] = {nullptr};
  uint8_t _num_displays;
  unsigned long _last_bar_update; ///< Timestamp of last status bar update
  bool removeExistingDisplay(const ws_display_Descriptor *desc);
  int8_t findDisplayIndexByDescriptor(const ws_display_Descriptor *desc);
};
extern wippersnapper *Ws; ///< Global V2 instance
#endif                    // WS_DISPLAY_CONTROLLER_H
