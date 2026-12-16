#include "ze08_ch2o.h"
#include "esphome/core/log.h"

namespace esphome {
namespace ze08_ch2o {

static const char *const TAG = "ze08_ch2o";

static const uint8_t ZE08_SET_QA_MODE[] = {0xFF, 0x01, 0x78, 0x41, 0x00, 0x00, 0x00, 0x00, 0x46};
static const uint8_t ZE08_QUESTION[]    = {0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79};
static constexpr uint32_t RESPONSE_TIMEOUT_MS = 1000;

void ZE08CH2OSensor::setup() {
  // The module ships in active-upload mode (1 Hz) by default; switch it to Q&A mode.
  // This command may be lost if the module is not ready yet when the ESP boots;
  // the timeout self-healing logic in loop() will re-send it when needed.
  this->send_qa_mode_();
}

void ZE08CH2OSensor::send_qa_mode_() {
  this->write_array(ZE08_SET_QA_MODE, sizeof(ZE08_SET_QA_MODE));
  this->flush();
}

void ZE08CH2OSensor::update() {
  // Non-blocking: only send the query here; frame reception is handled in loop().
  // Skip if the previous query has not timed out yet (only possible when
  // update_interval < 1s), so queries never stack up.
  if (this->awaiting_)
    return;
  this->request_ms_ = millis();
  this->awaiting_ = true;
  this->write_array(ZE08_QUESTION, sizeof(ZE08_QUESTION));
  this->flush();
}

void ZE08CH2OSensor::loop() {
  // Feed every received byte into the frame-sync state machine:
  // header 0xFF -> command 0x86 -> collect 9 bytes -> verify checksum
  while (this->available()) {
    uint8_t byte;
    if (!this->read_byte(&byte))
      break;

    if (this->pos_ == 0) {
      if (byte != 0xFF)
        continue;                     // Discard noise / leftover mid-frame bytes; slide until a header is found
    } else if (this->pos_ == 1) {
      if (byte == 0xFF)
        continue;                     // Consecutive 0xFF bytes: treat the later one as the real header
      if (byte != 0x86) {
        this->pos_ = 0;               // Not a data frame; resynchronize
        continue;
      }
    }
    this->buf_[this->pos_++] = byte;

    if (this->pos_ < 9)
      continue;
    this->pos_ = 0;                   // Full frame received; reset the state machine

    uint8_t sum = 0;
    for (int i = 1; i < 8; i++)
      sum += this->buf_[i];
    const uint8_t checksum = (uint8_t) (~sum + 1);
    if (this->buf_[8] != checksum) {
      ESP_LOGW(TAG, "Bad checksum: got 0x%02X, expected 0x%02X", this->buf_[8], checksum);
      continue;                       // Drop the bad frame; the state machine resyncs on the next header
    }

    const uint16_t ugm3 = (this->buf_[2] << 8) | this->buf_[3];
    const uint16_t ppb  = (this->buf_[6] << 8) | this->buf_[7];
    ESP_LOGD(TAG, "Received %u ug/m3, %u ppb", ugm3, ppb);
    if (this->ch2o_ppb_ != nullptr)
      this->ch2o_ppb_->publish_state(ppb);

    this->awaiting_ = false;
    this->timeout_count_ = 0;
    this->status_clear_warning();
  }

  // Non-blocking timeout supervision
  if (this->awaiting_ && millis() - this->request_ms_ > RESPONSE_TIMEOUT_MS) {
    this->awaiting_ = false;
    ESP_LOGW(TAG, "Timeout waiting for ZE08 response (%u/9 bytes received)", this->pos_);
    this->status_set_warning();
    if (++this->timeout_count_ >= 3) {
      // Three consecutive timeouts: the module may have fallen back to active-upload
      // mode (power-cycle timing / lost mode command). Re-send the Q&A mode switch.
      this->timeout_count_ = 0;
      ESP_LOGW(TAG, "Re-sending Q&A mode command");
      this->send_qa_mode_();
    }
  }
}

void ZE08CH2OSensor::dump_config() {
  ESP_LOGCONFIG(TAG, "ZE08-CH2O:");
  LOG_SENSOR("  ", "Formaldehyde", this->ch2o_ppb_);
  this->check_uart_settings(9600);
}

}  // namespace ze08_ch2o
}  // namespace esphome
