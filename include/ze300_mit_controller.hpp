#ifndef ZE300_MIT_CONTROLLER_HPP_
#define ZE300_MIT_CONTROLLER_HPP_

#include <stdint.h>

#include <string>

namespace ze300_can {

struct DeviceOptions {
  std::string dev = "/dev/USB2CAN0";
  uint8_t channel = 1;
  uint16_t id = 1;
  int timeout_us = 300000;
  bool use_id_0x100 = false;
};

struct VersionInfo {
  uint16_t boot = 0;
  uint16_t app = 0;
  uint16_t hw = 0;
  uint8_t can_aux = 0;
};

struct StatusInfo {
  float vbus_v = 0.0f;
  float ibus_a = 0.0f;
  uint8_t temp_c = 0;
  uint8_t mode = 0;
  uint8_t fault = 0;
};

struct MitLimits {
  float pos_max = 95.5f;  // rad
  float vel_max = 45.0f;  // rad/s
  float t_max = 18.0f;    // Nm
};

struct MitRealtime {
  float pos_rad = 0.0f;
  float vel_rad_s = 0.0f;
  float torq_nm = 0.0f;
  uint8_t status = 0;
};

class MitController {
 public:
  explicit MitController(DeviceOptions options);
  ~MitController();

  MitController(const MitController&) = delete;
  MitController& operator=(const MitController&) = delete;

  bool Open();
  void Close();
  bool IsOpen() const;

  bool ReadInfo(VersionInfo* out);
  bool ReadStatus(StatusInfo* out);
  bool Disable(StatusInfo* out);

  bool ReadMitLimits(MitLimits* out);
  bool WriteMitLimits(const MitLimits& in, MitLimits* applied);
  bool ReadMitRealtime(MitRealtime* out);

  bool SendMitControl(float pos_rad, float vel_rad_s, float kp, float kd,
                      float torq_nm, MitRealtime* feedback);

  const std::string& LastError() const;

 private:
  struct RawFrame {
    uint8_t channel = 0;
    uint32_t can_id = 0;
    uint8_t dlc = 0;
    uint8_t data[64] = {0};
  };

  bool SendCommand(uint8_t cmd, const uint8_t* payload, uint8_t payload_len);
  bool SendCommandAndWait(uint8_t cmd, const uint8_t* payload, uint8_t payload_len,
                          RawFrame* out);
  bool WaitByCmd(uint8_t cmd, RawFrame* out, int wait_total_us);

  bool SendFrame(uint32_t can_id, const uint8_t* data, uint8_t dlc);

  static float Clamp(float x, float minv, float maxv);
  static uint16_t FloatToUint(float x, float x_min, float x_max, int bits);
  static float UintToFloat(int x_int, float x_min, float x_max, int bits);

  bool ParseInfo(const RawFrame& rf, VersionInfo* out) const;
  bool ParseStatus(const RawFrame& rf, StatusInfo* out) const;
  bool ParseMitLimits(const RawFrame& rf, MitLimits* out) const;
  bool ParseMitRealtime(const RawFrame& rf, const MitLimits& lim, MitRealtime* out) const;

  DeviceOptions options_;
  int dev_handle_ = -1;
  MitLimits cached_limits_;
  std::string last_error_;
};

}  // namespace ze300_can

#endif  // ZE300_MIT_CONTROLLER_HPP_
