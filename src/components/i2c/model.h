/*!
 * @file src/components/i2c/model.h
 *
 * Provides high-level interfaces for messages within i2c.proto and
 * display.proto (for I2C output devices like OLED, LED backpack, char LCD).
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
#ifndef WS_I2C_MODEL_H
#define WS_I2C_MODEL_H
#include <Adafruit_Sensor.h>
#include <memory>
#include <nanopb/pb_decode.h>
#include <nanopb/pb_encode.h>
#include <protos/display.pb.h>
#include <protos/i2c.pb.h>

#define MAX_PROBE_SPACES 16     ///< Maximum address spaces in one probe
#define MAX_PROBE_ADDRESSES 112 ///< Maximum addresses in one probe
#define MAX_DEVICE_EVENTS 16 ///< Maximum number of SensorEvents within I2cEvent
#define MAX_I2C_SETTINGS 8   ///< Maximum settings per I2C device
#define MAX_SETTING_KEY_LEN 32 ///< Maximum length of a setting key string
// MAX_SETTING_STR_LEN must match ws.config.Value.str_value max_size in
// Wippersnapper_Protobuf proto/wippersnapper/config.options.
#define MAX_SETTING_STR_LEN 32 ///< Maximum length of a setting string value

/// A single decoded key-value setting from ws_config_Settings.
struct DecodedSetting {
  char key[MAX_SETTING_KEY_LEN]; ///< Setting key name (e.g., "gain")
  bool has_value;                ///< Whether the value field is present
  pb_size_t which_value;         ///< ws_config_Value_*_tag indicating type
  int32_t int_value;             ///< Valid when which_value == int_value_tag
  float float_value;             ///< Valid when which_value == float_value_tag
  bool bool_value;               ///< Valid when which_value == bool_value_tag
  char str_value[MAX_SETTING_STR_LEN]; ///< Valid when which_value ==
                                       ///< str_value_tag
};

/*!
    @brief  Repackages a flattened DecodedSetting into the proto ws_config_Value
            oneof expected by driver setters.
    @param  setting
            The decoded setting to convert.
    @returns A ws_config_Value carrying the setting's tag and active value.
*/
ws_config_Value DecodedSettingToValue(const DecodedSetting &setting);

/*!
    @brief  Provides an interface for creating, encoding, and parsing
            messages from i2c.proto.
*/
class I2cModel {
public:
  I2cModel();
  ~I2cModel();
  /**
   * @brief Stack context owning the heap buffers for one probe.
   * The controller calls beginProbe/endProbe. Destruction also ends an active
   * probe, releasing its buffers if the controller returns early.
   */
  struct ProbeContext {
    /// @brief Creates an unbound probe context without allocating buffers.
    ProbeContext() = default;
    /// @brief Ends the probe if this context is still bound to a model.
    ~ProbeContext();
    /**
     * @brief Probe contexts cannot be copied.
     * @param other Context that would otherwise be copied.
     */
    ProbeContext(const ProbeContext &other) = delete;
    /**
     * @brief Probe contexts cannot be assigned.
     * @param other Context that would otherwise be assigned.
     * @return Assignment is disabled.
     */
    ProbeContext &operator=(const ProbeContext &other) = delete;

  private:
    /// @cond INTERNAL
    friend class I2cModel;
    /// @endcond
    struct FoundAddressesCtx {
      uint8_t addresses[MAX_PROBE_ADDRESSES];
      size_t count;
    };
    I2cModel *_model = nullptr;
    std::unique_ptr<ws_i2c_AddressSpace[]> spaces;
    std::unique_ptr<uint32_t[]> addresses;
    std::unique_ptr<FoundAddressesCtx[]> found;
    size_t spaces_count = 0;
    size_t spaces_capacity = 0;
    size_t addresses_count = 0;
    size_t addresses_capacity = 0;
    bool allocation_failed = false;
    bool prepared = false;
  };

  /**
   * @brief Binds a probe context and installs request decode callbacks.
   * @param buffers Context that must remain alive until endProbe.
   * @param request Probe request whose callbacks will populate the context.
   * @return True if bound; false for a null request or an already bound context
   * or model.
   */
  bool beginProbe(ProbeContext &buffers, ws_i2c_Probe *request);
  /// @brief Clears response callbacks, frees probe buffers, and unbinds
  /// context.
  void endProbe();
  /**
   * @brief Allocates and clears result buffers for the decoded address spaces.
   * @return True if ready; false if no probe is active or allocation fails.
   */
  bool prepareProbeResults();
  /**
   * @brief Reports allocation failures during the active probe.
   * @return True if a probe buffer allocation failed.
   */
  bool probeAllocationFailed() const;
  /**
   * @brief Gets the decoded address spaces for the active probe.
   * @return Borrowed array, or nullptr if no buffer exists.
   */
  ws_i2c_AddressSpace *GetProbeAddressSpaces();
  /**
   * @brief Gets the number of decoded address spaces.
   * @return Address space count, or zero if no probe is active.
   */
  size_t GetProbeAddressSpacesCount() const;
  /**
   * @brief Gets the decoded addresses to probe.
   * @return Borrowed array, or nullptr if no buffer exists.
   */
  uint32_t *GetProbeAddresses();
  /**
   * @brief Gets the number of decoded probe addresses.
   * @return Address count, or zero if no probe is active.
   */
  size_t GetProbeAddressesCount() const;
  /**
   * @brief Reserves the next address space result in the probe response.
   * @return Result slot, or nullptr if unprepared or all slots are used.
   */
  ws_i2c_AddressSpaceResult *GetNextProbedResult();
  /**
   * @brief Gets storage for addresses found in one address space.
   * @param idx Address space index.
   * @return Borrowed buffer, or nullptr if unprepared or out of range.
   */
  uint8_t *GetFoundAddressBuf(size_t idx);
  /**
   * @brief Gets the mutable count of found addresses in one address space.
   * @param idx Address space index.
   * @return Borrowed count, or nullptr if unprepared or out of range.
   */
  size_t *GetFoundAddressCount(size_t idx);
  /**
   * @brief Installs found-address encoding callbacks and sizes the response.
   * @return True if the prepared response can be encoded.
   */
  bool EncodeProbed();

  // Decoders
  bool DecodeI2cDeviceAddReplace(pb_istream_t *stream);
  bool DecodeI2cDeviceRemove(pb_istream_t *stream);
  /*!
      @brief    Decodes an I2C output device write message.
      @param    stream
                The nanopb input stream.
      @returns  True if decoded successfully, False otherwise.
  */
  bool DecodeI2cDeviceOutputWrite(pb_istream_t *stream);
  // Encoders
  bool EncodeI2cDeviceEvent();
  bool EncodeI2cDeviceEventD2B();
  // Getters
  ws_i2c_Remove *GetI2cDeviceRemoveMsg();
  ws_i2c_Add *GetI2cDeviceAddOrReplaceMsg();
  /*!
      @brief  Returns the I2C output Add message.
      @returns Pointer to the I2C output Add message.
  */
  ws_i2c_Event *GetI2cDeviceEvent();
  ws_i2c_D2B *GetI2cD2B();
  // Settings API — decode settings from ws_i2c_Add
  void SetupAddDecodeCallbacks(ws_i2c_Add *add);
  /*!
      @brief  Returns decoded settings array.
      @returns Pointer to the decoded settings array.
  */
  DecodedSetting *GetDecodedSettings();
  /*!
      @brief  Returns decoded settings count.
      @returns The number of decoded settings.
  */
  size_t GetDecodedSettingsCount();
  // DeviceEvent Message API
  void ClearI2cDeviceEvent();
  void SetI2cDeviceEventDeviceDescripton(const char *pin_scl,
                                         const char *pin_sda,
                                         uint32_t addr_device,
                                         uint32_t addr_mux,
                                         uint32_t mux_channel);
  bool AddI2cDeviceSensorEvent(sensors_event_t &event,
                               ws_i2c_Add_TypesEntry type_entry);

private:
  ProbeContext *_probe = nullptr; // Borrowed only between beginProbe/endProbe.
  static bool cbDecodeAddressSpace(pb_istream_t *, const pb_field_t *, void **);
  static bool cbDecodeAddress(pb_istream_t *, const pb_field_t *, void **);
  static bool cbEncodeFoundAddresses(pb_ostream_t *, const pb_field_t *,
                                     void *const *);
  // Settings decode buffers
  DecodedSetting _decoded_settings[MAX_I2C_SETTINGS];
  size_t _decoded_settings_count;
  // Settings nanopb callbacks
  static bool cbDecodeSettingsEntry(pb_istream_t *stream,
                                    const pb_field_t *field, void **arg);
  static bool cbDecodeSettingKey(pb_istream_t *stream, const pb_field_t *field,
                                 void **arg);
  // Message storage
  ws_i2c_D2B _msg_i2c_d2b;
  ws_i2c_Add _msg_i2c_add;
  ws_i2c_Remove _msg_i2c_remove;
  ws_i2c_Event _msg_i2c_event;
};

#endif // WS_I2C_MODEL_H
