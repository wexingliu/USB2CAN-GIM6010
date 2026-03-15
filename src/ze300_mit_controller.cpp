#include "ze300_mit_controller.hpp"

#include <cstring>
#include <utility>

extern "C" {
#include <usb_can.h>
}

namespace ze300_can {

MitController::MitController(DeviceOptions options) : options_(std::move(options)) {}

MitController::~MitController() { Close(); }

bool MitController::Open() {
  Close();
  dev_handle_ = openUSBCAN(options_.dev.c_str());
  if (dev_handle_ < 0) {
    last_error_ = "openUSBCAN failed: " + options_.dev;
    return false;
  }
  last_error_.clear();
  return true;
}

void MitController::Close() {
  if (dev_handle_ >= 0) {
    closeUSBCAN(dev_handle_);
    dev_handle_ = -1;
  }
}

bool MitController::IsOpen() const { return dev_handle_ >= 0; }

bool MitController::SendFrame(uint32_t can_id, const uint8_t* data, uint8_t dlc) {
  FrameInfo info{};
  info.canID = can_id;
  info.frameType = STANDARD;
  info.dataLength = dlc;
  int ret = sendUSBCAN(dev_handle_, options_.channel, &info, const_cast<uint8_t*>(data));
  if (ret < 0) {
    last_error_ = "sendUSBCAN failed";
    return false;
  }
  return true;
}

bool MitController::SendCommand(uint8_t cmd, const uint8_t* payload, uint8_t payload_len) {
  if (!IsOpen()) {
    last_error_ = "device not open";
    return false;
  }

  if (payload_len > 7) {
    last_error_ = "payload too long";
    return false;
  }

  uint8_t tx[8] = {0};
  tx[0] = cmd;
  for (uint8_t i = 0; i < payload_len; ++i) {
    tx[1 + i] = payload[i];
  }

  uint32_t tx_id = options_.id;
  if (options_.use_id_0x100) {
    tx_id = static_cast<uint32_t>(0x100 | options_.id);
  }
  return SendFrame(tx_id, tx, static_cast<uint8_t>(1 + payload_len));
}

bool MitController::WaitByCmd(uint8_t cmd, RawFrame* out, int wait_total_us) {
  int left = wait_total_us;
  while (left > 0) {
    int slice = left > 30000 ? 30000 : left;
    left -= slice;

    uint8_t rx_channel = 0;
    FrameInfo rx_info{};
    uint8_t rx_data[64] = {0};
    int ret = readUSBCAN(dev_handle_, &rx_channel, &rx_info, rx_data, slice);
    if (ret != 0) {
      continue;
    }

    if (rx_channel != options_.channel) {
      continue;
    }
    if (rx_info.frameType != STANDARD) {
      continue;
    }
    if (rx_info.canID != options_.id) {
      continue;
    }
    if (rx_info.dataLength < 1) {
      continue;
    }
    if (rx_data[0] != cmd) {
      continue;
    }

    out->channel = rx_channel;
    out->can_id = rx_info.canID;
    out->dlc = rx_info.dataLength;
    std::memcpy(out->data, rx_data, rx_info.dataLength);
    return true;
  }

  last_error_ = "timeout waiting command response";
  return false;
}

bool MitController::SendCommandAndWait(uint8_t cmd, const uint8_t* payload, uint8_t payload_len,
                                       RawFrame* out) {
  if (!SendCommand(cmd, payload, payload_len)) {
    return false;
  }
  return WaitByCmd(cmd, out, options_.timeout_us);
}

bool MitController::ParseInfo(const RawFrame& rf, VersionInfo* out) const {
  if (rf.dlc < 8) {
    return false;
  }
  out->boot = static_cast<uint16_t>(rf.data[1] | (rf.data[2] << 8));
  out->app = static_cast<uint16_t>(rf.data[3] | (rf.data[4] << 8));
  out->hw = static_cast<uint16_t>(rf.data[5] | (rf.data[6] << 8));
  out->can_aux = rf.data[7];
  return true;
}

bool MitController::ParseStatus(const RawFrame& rf, StatusInfo* out) const {
  if (rf.dlc < 8) {
    return false;
  }
  uint16_t vbus = static_cast<uint16_t>(rf.data[1] | (rf.data[2] << 8));
  uint16_t ibus = static_cast<uint16_t>(rf.data[3] | (rf.data[4] << 8));
  out->vbus_v = static_cast<float>(vbus) / 100.0f;
  out->ibus_a = static_cast<float>(ibus) / 100.0f;
  out->temp_c = rf.data[5];
  out->mode = rf.data[6];
  out->fault = rf.data[7];
  return true;
}

bool MitController::ParseMitLimits(const RawFrame& rf, MitLimits* out) const {
  if (rf.dlc < 7) {
    return false;
  }
  uint16_t p = static_cast<uint16_t>(rf.data[1] | (rf.data[2] << 8));
  uint16_t v = static_cast<uint16_t>(rf.data[3] | (rf.data[4] << 8));
  uint16_t t = static_cast<uint16_t>(rf.data[5] | (rf.data[6] << 8));
  out->pos_max = static_cast<float>(p) / 10.0f;
  out->vel_max = static_cast<float>(v) / 100.0f;
  out->t_max = static_cast<float>(t) / 100.0f;
  return true;
}

bool MitController::ParseMitRealtime(const RawFrame& rf, const MitLimits& lim,
                                     MitRealtime* out) const {
  if (rf.dlc < 7) {
    return false;
  }

  int pos_i = static_cast<int>((rf.data[1] << 8) | rf.data[2]);
  int vel_i = static_cast<int>((rf.data[3] << 4) | (rf.data[4] >> 4));
  int tor_i = static_cast<int>(((rf.data[4] & 0x0F) << 8) | rf.data[5]);

  out->pos_rad = UintToFloat(pos_i, -lim.pos_max, lim.pos_max, 16);
  out->vel_rad_s = UintToFloat(vel_i, -lim.vel_max, lim.vel_max, 12);
  out->torq_nm = UintToFloat(tor_i, -lim.t_max, lim.t_max, 12);
  out->status = rf.data[6];
  return true;
}

bool MitController::ReadInfo(VersionInfo* out) {
  RawFrame rf;
  if (!SendCommandAndWait(0xA0, nullptr, 0, &rf)) {
    return false;
  }
  if (!ParseInfo(rf, out)) {
    last_error_ = "invalid info frame";
    return false;
  }
  return true;
}

bool MitController::ReadStatus(StatusInfo* out) {
  RawFrame rf;
  if (!SendCommandAndWait(0xAE, nullptr, 0, &rf)) {
    return false;
  }
  if (!ParseStatus(rf, out)) {
    last_error_ = "invalid status frame";
    return false;
  }
  return true;
}

bool MitController::Disable(StatusInfo* out) {
  RawFrame rf;
  if (!SendCommandAndWait(0xCF, nullptr, 0, &rf)) {
    return false;
  }
  if (!ParseStatus(rf, out)) {
    last_error_ = "invalid disable response";
    return false;
  }
  return true;
}

bool MitController::ReadMitLimits(MitLimits* out) {
  RawFrame rf;
  if (!SendCommandAndWait(0xF0, nullptr, 0, &rf)) {
    return false;
  }
  if (!ParseMitLimits(rf, out)) {
    last_error_ = "invalid mit limit frame";
    return false;
  }
  cached_limits_ = *out;
  return true;
}

bool MitController::WriteMitLimits(const MitLimits& in, MitLimits* applied) {
  uint8_t payload[6] = {0};
  uint16_t pi = static_cast<uint16_t>(Clamp(in.pos_max, 0.1f, 6553.5f) * 10.0f);
  uint16_t vi = static_cast<uint16_t>(Clamp(in.vel_max, 0.01f, 655.35f) * 100.0f);
  uint16_t ti = static_cast<uint16_t>(Clamp(in.t_max, 0.01f, 655.35f) * 100.0f);
  payload[0] = static_cast<uint8_t>(pi & 0xFF);
  payload[1] = static_cast<uint8_t>((pi >> 8) & 0xFF);
  payload[2] = static_cast<uint8_t>(vi & 0xFF);
  payload[3] = static_cast<uint8_t>((vi >> 8) & 0xFF);
  payload[4] = static_cast<uint8_t>(ti & 0xFF);
  payload[5] = static_cast<uint8_t>((ti >> 8) & 0xFF);

  RawFrame rf;
  if (!SendCommandAndWait(0xF0, payload, 6, &rf)) {
    return false;
  }
  if (!ParseMitLimits(rf, applied)) {
    last_error_ = "invalid mit limit write response";
    return false;
  }
  cached_limits_ = *applied;
  return true;
}

bool MitController::ReadMitRealtime(MitRealtime* out) {
  MitLimits lim;
  if (!ReadMitLimits(&lim)) {
    return false;
  }

  RawFrame rf;
  if (!SendCommandAndWait(0xF1, nullptr, 0, &rf)) {
    return false;
  }
  if (!ParseMitRealtime(rf, lim, out)) {
    last_error_ = "invalid mit realtime frame";
    return false;
  }
  return true;
}

bool MitController::SendMitControl(float pos_rad, float vel_rad_s, float kp, float kd,
                                   float torq_nm, MitRealtime* feedback) {
  MitLimits lim;
  if (!ReadMitLimits(&lim)) {
    return false;
  }

  uint16_t p_i = FloatToUint(pos_rad, -lim.pos_max, lim.pos_max, 16);
  uint16_t v_i = FloatToUint(vel_rad_s, -lim.vel_max, lim.vel_max, 12);
  uint16_t kp_i = FloatToUint(kp, 0.0f, 500.0f, 12);
  uint16_t kd_i = FloatToUint(kd, 0.0f, 5.0f, 12);
  uint16_t t_i = FloatToUint(torq_nm, -lim.t_max, lim.t_max, 12);

  uint8_t tx[8] = {0};
  tx[0] = static_cast<uint8_t>(p_i >> 8);
  tx[1] = static_cast<uint8_t>(p_i & 0xFF);
  tx[2] = static_cast<uint8_t>(v_i >> 4);
  tx[3] = static_cast<uint8_t>(((v_i & 0x0F) << 4) | (kp_i >> 8));
  tx[4] = static_cast<uint8_t>(kp_i & 0xFF);
  tx[5] = static_cast<uint8_t>(kd_i >> 4);
  tx[6] = static_cast<uint8_t>(((kd_i & 0x0F) << 4) | (t_i >> 8));
  tx[7] = static_cast<uint8_t>(t_i & 0xFF);

  uint32_t tx_id = static_cast<uint32_t>(0x400 | options_.id);
  if (options_.use_id_0x100) {
    tx_id = static_cast<uint32_t>(0x500 | options_.id);
  }

  if (!SendFrame(tx_id, tx, 8)) {
    return false;
  }

  RawFrame rf;
  if (!WaitByCmd(0xF1, &rf, options_.timeout_us)) {
    last_error_ = "timeout waiting mit feedback";
    return false;
  }

  if (!ParseMitRealtime(rf, lim, feedback)) {
    last_error_ = "invalid mit feedback frame";
    return false;
  }

  return true;
}

const std::string& MitController::LastError() const { return last_error_; }

float MitController::Clamp(float x, float minv, float maxv) {
  if (x < minv) return minv;
  if (x > maxv) return maxv;
  return x;
}

uint16_t MitController::FloatToUint(float x, float x_min, float x_max, int bits) {
  x = Clamp(x, x_min, x_max);
  float span = x_max - x_min;
  float offset = x_min;
  int max_int = (1 << bits) - 1;
  return static_cast<uint16_t>((x - offset) * (static_cast<float>(max_int) / span));
}

float MitController::UintToFloat(int x_int, float x_min, float x_max, int bits) {
  float span = x_max - x_min;
  int max_int = (1 << bits) - 1;
  return static_cast<float>(x_int) * span / static_cast<float>(max_int) + x_min;
}

}  // namespace ze300_can
