#include "ze300_mit_controller.hpp"

#include <stdint.h>
#include <unistd.h>

#include "motor.h"
#include <iostream>
#include <string>



int main() {
  // USB2CAN 设备路径：/dev/USB2CAN0
  SerialPort serial("/dev/USB2CAN0");
  MotorCmd cmd;
  MotorData data;

  while (true) {
    cmd.motorType = MotorType::GIM6010_8;
    cmd.id = 1;
    cmd.mode = 0;

    // 你指定的参数：--pos 1.0 --vel 0 --kp 20 --kd 1.0 --torq 0
    cmd.K_P = 0.0f;
    cmd.K_W = 0.0f;
    cmd.Pos = 0.0f;
    cmd.W = 0.0f;
    cmd.T = 0.2f;

    serial.sendRecv(&cmd, &data);

    if (data.correct) {
      std::cout << std::endl;
      std::cout << "id: " << cmd.id << std::endl;
      std::cout << "motor.Pos: " << data.Pos << " rad" << std::endl;
      std::cout << "motor.Temp: " << static_cast<int>(data.Temp) << " C" << std::endl;
      std::cout << "motor.W: " << data.W << " rad/s" << std::endl;
      std::cout << "motor.T: " << data.T << " N.m" << std::endl;
      std::cout << "motor.MError: " << static_cast<int>(data.MError)
                << " (rawStatus=0x" << std::hex << static_cast<int>(data.rawStatus)
                << std::dec << ")" << std::endl;
      std::cout << std::endl;
    }

    usleep(1000);
  }
}
