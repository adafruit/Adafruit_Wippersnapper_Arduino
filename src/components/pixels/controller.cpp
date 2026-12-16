/*!
 * @file src/components/pixels/controller.cpp
 *
 * Implementation for the pixels API controller.
 *
 * Adafruit invests time and resources providing this open source code,
 * please support Adafruit and open-source hardware by purchasing
 * products from Adafruit!
 *
 * Copyright (c) Brent Rubell 2025 for Adafruit Industries.
 *
 * BSD license, all text here must be included in any redistribution.
 *
 */
#include "controller.h"

/*!
    @brief  Constructs a new PixelsController object
*/
PixelsController::PixelsController() {
  _pixels_model = new PixelsModel();
  _num_strands = 0;
}

/*!
    @brief  Destructs a PixelsController object
*/
PixelsController::~PixelsController() {
  RemoveAll();
  delete _pixels_model;
}

/*!
    @brief  Removes every pixel strand, turning it off, as a checkin that
   applies its response in full re-adds them.
*/
void PixelsController::RemoveAll() {
  for (uint8_t i = 0; i < _num_strands; i++) {
    if (_pixel_strands[i] != nullptr) {
      _pixel_strands[i]->RemoveStrand();
      delete _pixel_strands[i];
      _pixel_strands[i] = nullptr;
    }
  }
  _num_strands = 0;
}

/*!
    @brief  Routes messages using the pixels.proto API to the
            appropriate controller functions.
    @param  stream
            The nanopb input stream.
    @return True if the message was successfully routed, False otherwise.
*/
bool PixelsController::Router(pb_istream_t *stream) {
  // Attempt to decode the Pixels B2D envelope
  ws_pixels_B2D b2d = ws_pixels_B2D_init_zero;
  if (!ws_pb_decode(stream, ws_pixels_B2D_fields, &b2d)) {
    WS_DEBUG_PRINTLN("[pixels] ERROR: Unable to decode Pixels B2D envelope");
    return false;
  }

  // A component change the saved checkin response may not have, see
  // CheckinModel::NoteStandaloneChange()
  if (b2d.which_payload == ws_pixels_B2D_add_tag ||
      b2d.which_payload == ws_pixels_B2D_remove_tag ||
      b2d.which_payload == ws_pixels_B2D_modify_tag)
    CheckinModel::NoteStandaloneChange(ws_signal_BrokerToDevice_pixels_tag);

  // Route based on payload type
  bool res = false;
  switch (b2d.which_payload) {
  case ws_pixels_B2D_add_tag:
    res = Handle_Pixels_Add(&b2d.payload.add);
    break;
  case ws_pixels_B2D_remove_tag:
    res = Handle_Pixels_Remove(&b2d.payload.remove);
    break;
  case ws_pixels_B2D_modify_tag: {
    // Modify = Remove the old component, then Add the new one. Bail before
    // removing anything if there is no Add to replace it with.
    auto &m = b2d.payload.modify;
    if (!m.has_add) {
      Ws->error_handler->publishComponentError(
          m.has_remove ? m.remove.pin_data : "",
          "Modify requires an Add, nothing was removed");
      res = false;
      break;
    }
    if (m.has_remove) {
      (void)Handle_Pixels_Remove(&m.remove);
    }
    res = Handle_Pixels_Add(&m.add);
    break;
  }
  case ws_pixels_B2D_write_tag:
    res = Handle_Pixels_Write(&b2d.payload.write);
    break;
  default:
    WS_DEBUG_PRINTLN("[pixels] WARNING: Unsupported Pixels payload");
    res = false;
    break;
  }

  return res;
}

/*!
    @brief  Handles a request to add a pixel strand, replacing any strand
            already on its data pin
    @param  msg
            The PixelsAdd message.
    @returns True if successful, False otherwise
*/
bool PixelsController::Handle_Pixels_Add(ws_pixels_Add *msg) {
  // If a strand already exists on this pin, remove it before re-adding
  if (GetStrandIndex(atoi(msg->pin_data + 1)) != STRAND_NOT_FOUND) {
    ws_pixels_Remove remove_msg = ws_pixels_Remove_init_zero;
    strncpy(remove_msg.pin_data, msg->pin_data,
            sizeof(remove_msg.pin_data) - 1);
    if (!Handle_Pixels_Remove(&remove_msg))
      return false;
  }

  if (_num_strands >= MAX_PIXEL_STRANDS) {
    Ws->error_handler->publishComponentError(
        msg->pin_data, "Maximum number of pixel strands on a device!");
    return false;
  }

  _pixel_strands[_num_strands] = new PixelsHardware();

  // Configure the pixel strand
  if (!_pixel_strands[_num_strands]->AddStrand(
          msg->type, msg->ordering, msg->num, msg->brightness, msg->pin_data,
          msg->pin_dotstar_clock)) {
    // Free the strand, and bring back the status pixel if it took its pin
    _pixel_strands[_num_strands]->RemoveStrand();
    delete _pixel_strands[_num_strands];
    _pixel_strands[_num_strands] = nullptr;
    Ws->error_handler->publishComponentError(
        msg->pin_data, "Failed to initialize pixel strand!");
    return false;
  }

  WS_DEBUG_PRINT("[pixels]: Added strand on Pin ");
  WS_DEBUG_PRINTLNVAR(msg->pin_data);

  // Handle optional initial write
  if (msg->has_write) {
    WS_DEBUG_PRINT("[pixels]: Processing initial write, color ");
    WS_DEBUG_PRINTLNVAR(msg->write.color);
    _pixel_strands[_num_strands]->FillStrand(msg->write.color);
  }
  _num_strands++;

  return true;
}

/*!
    @brief  Handles a request to write to a pixel strand
    @param  msg
            The PixelsWrite message.
    @returns True if successful, False otherwise
*/
bool PixelsController::Handle_Pixels_Write(ws_pixels_Write *msg) {
  uint16_t pin_data = atoi(msg->pin_data + 1);
  uint16_t idx = GetStrandIndex(pin_data);
  if (idx == STRAND_NOT_FOUND) {
    WS_DEBUG_PRINTLN("[pixels]: Failed to find strand index!");
    return false;
  }

  // Call hardware to fill the strand
  WS_DEBUG_PRINTLN("[pixels]: Filling strand on Pin ");
  WS_DEBUG_PRINTVAR(msg->pin_data);
  WS_DEBUG_PRINTLN(" with color ");
  WS_DEBUG_PRINTLNVAR(msg->color);

  _pixel_strands[idx]->FillStrand(msg->color);
  return true;
}

/*!
    @brief  Handles a request to remove a pixel strand
    @param  msg
            The PixelsRemove message.
    @returns True if successful, False otherwise
*/
bool PixelsController::Handle_Pixels_Remove(ws_pixels_Remove *msg) {
  uint16_t pin_data = atoi(msg->pin_data + 1);
  uint16_t idx = GetStrandIndex(pin_data);
  if (idx == STRAND_NOT_FOUND) {
    Ws->error_handler->publishComponentError(msg->pin_data,
                                             "Failed to find strand index!");
    return false;
  }

  // Call hardware to deinitialize the strand
  _pixel_strands[idx]->RemoveStrand();
  delete _pixel_strands[idx];
  _pixel_strands[idx] = nullptr;

  // Shift remaining strands down to keep the array contiguous
  for (uint8_t i = idx; i < _num_strands - 1; i++) {
    _pixel_strands[i] = _pixel_strands[i + 1];
  }
  _pixel_strands[_num_strands - 1] = nullptr;
  _num_strands--;

  WS_DEBUG_PRINT("[pixels]: Removed strand on Pin ");
  WS_DEBUG_PRINTLNVAR(msg->pin_data);
  return true;
}

/*!
    @brief  Gets the index of a strand by its data pin
    @param  pin_data
            The desired data pin
    @returns Desired strand index, or STRAND_NOT_FOUND if not found.
*/
uint16_t PixelsController::GetStrandIndex(uint16_t pin_data) {
  for (uint8_t i = 0; i < _num_strands; i++) {
    if (_pixel_strands[i]->GetPinData() == pin_data) {
      return i;
    }
  }
  return STRAND_NOT_FOUND; // Sentinel value indicating "not found"
}