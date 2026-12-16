#pragma once

#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/uart/uart.h"

namespace esphome {
namespace ze08_ch2o {

class ZE08CH2OSensor : public PollingComponent, public uart::UARTDevice {
 public:
  ZE08CH2OSensor() : uart::UARTDevice(nullptr) {}

  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;

  void set_formaldehyde_sensor(sensor::Sensor *sensor) { this->ch2o_ppb_ = sensor; }

 protected:
  void send_qa_mode_();

  sensor::Sensor *ch2o_ppb_{nullptr};

  uint8_t buf_[9];            // One full frame: FF 86 + 6 data bytes + checksum
  uint8_t pos_{0};            // Frame-sync state machine: number of bytes received so far
  bool awaiting_{false};      // Whether a query is still waiting for its response
  uint32_t request_ms_{0};    // Timestamp of when the query was sent
  uint8_t timeout_count_{0};  // Consecutive timeout counter (used for self-healing)
};

}  // namespace ze08_ch2o
}  // namespace esphome
