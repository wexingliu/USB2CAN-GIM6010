//
// Created by liuux on 26-3-15.
//

#ifndef MOTOR_H
#define MOTOR_H

#include <iostream>

enum class MotorType {
  GIM6010_8,
};

struct MotorCmd {
  MotorType motorType = MotorType::GIM6010_8;
  uint16_t id = 1;
  uint8_t mode = 0;  // 0: MIT控制，1: 失能
  float K_P = 0.0f;
  float K_W = 0.0f;  // 作为 MIT 的 Kd
  float Pos = 0.0f;  // rad
  float W = 0.0f;    // rad/s
  float T = 0.5f;    // Nm
};

struct MotorData {
  bool correct = false;
  float Pos = 0.0f;     // rad
  uint8_t Temp = 0;     // C
  float W = 0.0f;       // rad/s
  float T = 0.0f;       // Nm
  uint8_t MError = 0;   // 状态位bit1表示故障
  uint8_t rawStatus = 0;
};

class SerialPort {
 public:
  explicit SerialPort(const std::string& dev) {
    ze300_can::DeviceOptions opt;
    opt.dev = dev;
    opt.channel = 1;
    opt.id = 1;
    opt.timeout_us = 300000;
    opt.use_id_0x100 = false;

    motor_ = new ze300_can::MitController(opt);
    opened_ = motor_->Open();
    if (!opened_) {
      std::cerr << "Open failed: " << motor_->LastError() << std::endl;
    }
  }

  ~SerialPort() {
    if (motor_ != nullptr) {
      ze300_can::StatusInfo st;
      motor_->Disable(&st);
      motor_->Close();
      delete motor_;
      motor_ = nullptr;
    }
  }

  bool sendRecv(const MotorCmd* cmd, MotorData* data) {
    data->correct = false;
    if (!opened_ || cmd == nullptr || data == nullptr) {
      return false;
    }

    ze300_can::MitRealtime fb;
    bool ok = false;

    if (cmd->mode == 0) {
      ok = motor_->SendMitControl(cmd->Pos, cmd->W, cmd->K_P, cmd->K_W, cmd->T, &fb);
      if (!ok) {
        std::cerr << "SendMitControl failed: " << motor_->LastError() << std::endl;
        return false;
      }

      ze300_can::StatusInfo st;
      if (!motor_->ReadStatus(&st)) {
        std::cerr << "ReadStatus failed: " << motor_->LastError() << std::endl;
        return false;
      }

      data->Pos = fb.pos_rad;
      data->W = fb.vel_rad_s;
      data->T = fb.torq_nm;
      data->rawStatus = fb.status;
      data->MError = ((fb.status & 0x02) != 0) ? 1 : 0;
      data->Temp = st.temp_c;
      data->correct = true;
      return true;
    }

    if (cmd->mode == 1) {
      ze300_can::StatusInfo st;
      ok = motor_->Disable(&st);
      if (!ok) {
        std::cerr << "Disable failed: " << motor_->LastError() << std::endl;
        return false;
      }
      data->Temp = st.temp_c;
      data->MError = st.fault;
      data->correct = true;
      return true;
    }

    std::cerr << "Unsupported mode: " << static_cast<int>(cmd->mode) << std::endl;
    return false;
  }

 private:
  ze300_can::MitController* motor_ = nullptr;
  bool opened_ = false;
};

#endif //MOTOR_H
