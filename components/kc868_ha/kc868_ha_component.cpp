#include "kc868_ha_component.h"
#include "math.h"

namespace esphome {
  namespace kc868_ha {

    static const char* const TAG = "kc868_ha";

    void KC868HaComponent::setup() {
      this->last_rx_ms_ = millis();
      this->last_stats_ms_ = this->last_rx_ms_;
      ESP_LOGD(TAG, "KC868HaComponent::setup");
    }

    bool KC868HaComponent::is_release_pending_() {
      for (auto *sensor : this->binary_sensors_) {
        if (sensor->is_release_pending(this->tx_release_timeout_ms_))
          return true;
      }
      return false;
    }

    void KC868HaComponent::log_stats_() {
      const uint32_t now = millis();
      if (this->stats_interval_ms_ == 0 ||
          static_cast<uint32_t>(now - this->last_stats_ms_) < this->stats_interval_ms_)
        return;
      this->last_stats_ms_ = now;
      ESP_LOGI(TAG, "stats: rx_bytes=%u rx_frames=%u unmatched=%u discarded_bytes=%u recovered=%u tx_frames=%u last_rx=%us ago",
               static_cast<unsigned>(this->stat_rx_bytes_), static_cast<unsigned>(this->stat_rx_frames_),
               static_cast<unsigned>(this->stat_rx_unmatched_), static_cast<unsigned>(this->stat_rx_discarded_),
               static_cast<unsigned>(this->stat_recovered_), static_cast<unsigned>(this->stat_tx_frames_),
               static_cast<unsigned>(static_cast<uint32_t>(now - this->last_rx_ms_) / 1000));
    }

    void KC868HaComponent::enqueue_tx(KC868HaSwitch *output) {
      const uint8_t target = output->get_target_relay_controller_addr();
      for (const auto &pending : this->tx_queue_) {
        if (pending.target_relay_controller_addr == target) {
          ESP_LOGD(TAG, "TX coalesced for target %u", static_cast<unsigned>(target));
          return;
        }
      }
      this->tx_queue_.push_back({target, output});
      ESP_LOGD(TAG, "TX queued for target %u (%u pending)", static_cast<unsigned>(target),
               static_cast<unsigned>(this->tx_queue_.size()));
    }

    void KC868HaComponent::loop() {
      this->log_stats_();

      // Read the currently available batch before scanning it without moving bytes.
      const size_t available_bytes = this->available();
      for (size_t i = 0; i < available_bytes; i++) {
        uint8_t byte;
        if (!this->read_byte(&byte))
          break;
        this->last_rx_ms_ = millis();
        this->rx_buffer_.push_back(byte);
        this->stat_rx_bytes_++;
      }

      size_t offset = 0;
      while (this->rx_buffer_.size() - offset >= 21) {
        auto *data = this->rx_buffer_.data() + offset;

        uint8_t crc_data[19] =  {
          data[0],data[1],data[2],data[3],
          data[4],data[5],data[6],data[7],
          data[8],data[9],data[10],data[11],
          data[12],data[13],data[14],data[15],
          data[16],data[17],data[18]};
        uint16_t crc = crc16(crc_data, sizeof(crc_data));
        uint8_t crc_h = static_cast<uint8_t>(crc & 0x00FF);
        uint8_t crc_l = static_cast<uint8_t>((crc & 0xFF00) >> 8);
        if (!(data[19] == crc_h && data[20] == crc_l)) {
          offset++;
          this->rx_discarded_bytes_++;
          this->stat_rx_discarded_++;
          continue;
        }

        if (this->rx_discarded_bytes_ > 0) {
          ESP_LOGD(TAG, "RX resynchronized after discarding %zu bytes", this->rx_discarded_bytes_);
          this->rx_discarded_bytes_ = 0;
        }
        ESP_LOGD(TAG, "uart bus receive %s", format_uart_data(data, 21));
        ESP_LOGD(TAG, "uart crc=%x:%x, calc crc=%x:%x", data[19], data[20], crc_h, crc_l);

        this->stat_rx_frames_++;
        bool matched = false;
        for (auto *element : this->binary_sensors_) {
          if (element->get_target_relay_controller_addr() != data[0] ||
              element->get_switch_adapter_addr() != data[3])
            continue;
          matched = true;
          for (int i = 7; i <= 17; i += 2) {
            if (element->handle_event(data[i], data[i + 1]))
              this->stat_recovered_++;
          }
        }
        if (!matched) {
          this->stat_rx_unmatched_++;
          ESP_LOGD(TAG, "RX frame for target %u from adapter %u matches no binary_sensor", data[0], data[3]);
        }
        offset += 21;
      }
      // Compact once per batch; retain any incomplete frame for the next loop.
      if (offset > 0)
        this->rx_buffer_.erase(this->rx_buffer_.begin(), this->rx_buffer_.begin() + offset);

      // Defer if a byte arrived after the RX loop or a read could not complete.
      if (this->available() > 0) {
        this->last_rx_ms_ = millis();
        return;
      }
      if (this->tx_queue_.empty())
        return;
      if (static_cast<uint32_t>(millis() - this->last_rx_ms_) < this->tx_quiet_time_ms_) {
        if (!this->tx_deferred_logged_) {
          ESP_LOGD(TAG, "TX deferred because bus is active");
          this->tx_deferred_logged_ = true;
        }
        return;
      }

      // The adapter does not check for a busy bus before reporting a release, so
      // transmitting while a button is held is likely to destroy that frame.
      if (this->is_release_pending_())
        return;

      if (this->has_tx_occurred_ &&
          static_cast<uint32_t>(millis() - this->last_tx_ms_) < this->tx_guard_time_ms_)
        return;

      // Construct the full bitmap now, so other outputs cannot be reverted by
      // a snapshot captured before their most recent desired state changed.
      const auto pending = this->tx_queue_.front();
      auto *output = pending.representative_output;
      auto frame = output->build_tx_frame(output->state);
      this->tx_queue_.erase(this->tx_queue_.begin());
      ESP_LOGD(TAG, "TX sending after quiet period");
      this->write_array(frame.data(), frame.size());
      this->flush();
      this->last_tx_ms_ = millis();
      this->has_tx_occurred_ = true;
      this->stat_tx_frames_++;
      ESP_LOGD(TAG, "TX guard started (%u ms)", static_cast<unsigned>(this->tx_guard_time_ms_));
      ESP_LOGD(TAG, "uart bus send %s", format_uart_data(frame.data(), frame.size()));
      this->tx_deferred_logged_ = false;
    }

    void KC868HaComponent::dump_config(){
      ESP_LOGCONFIG(TAG, "KC868HaComponent::dump_config");
      ESP_LOGCONFIG(TAG, "KC868-HA code version: 2026.12.25.1");
      ESP_LOGCONFIG(TAG, "  TX quiet time: %u ms", static_cast<unsigned>(this->tx_quiet_time_ms_));
      ESP_LOGCONFIG(TAG, "  TX guard time: %u ms", static_cast<unsigned>(this->tx_guard_time_ms_));
      ESP_LOGCONFIG(TAG, "  TX release timeout: %u ms", static_cast<unsigned>(this->tx_release_timeout_ms_));
      ESP_LOGCONFIG(TAG, "  Stats interval: %u ms", static_cast<unsigned>(this->stats_interval_ms_));
    }

    bool KC868HaBinarySensor::handle_event(uint8_t output, uint8_t action) {
      if (this->input_mode_ == INPUT_MODE_MOMENTARY) {
        // Momentary frames carry the plain output number and action 1.
        if (output != this->bind_output_ || action != 1)
          return false;
        // No release will follow, so emit a complete press for on_press to fire every time.
        this->publish_state(true);
        this->publish_state(false);
        return false;
      }

      // EdgeEvent frames carry the output number + 100.
      if (output != this->bind_output_ + 100)
        return false;

      if (action == 1) {
        const bool release_lost = this->pressed_;
        // ESPHome drops repeated states: without this, a lost release would also
        // swallow the next press.
        if (release_lost)
          this->publish_state(false);
        this->pressed_ = true;
        this->pressed_ms_ = millis();
        this->publish_state(true);
        return release_lost;
      }

      if (action == 2) {
        const bool press_lost = !this->pressed_;
        // A release without a press means that the press frame was lost.
        if (press_lost)
          this->publish_state(true);
        this->pressed_ = false;
        this->publish_state(false);
        return press_lost;
      }
      return false;
    }

    bool KC868HaBinarySensor::is_release_pending(uint32_t timeout_ms) const {
      return this->pressed_ && static_cast<uint32_t>(millis() - this->pressed_ms_) < timeout_ms;
    }

    void KC868HaBinarySensor::setup() {
      ESP_LOGD(TAG, "KC868HaBinarySensor::setup");
      this->publish_initial_state(false);
    }
    void KC868HaBinarySensor::dump_config(){
      ESP_LOGCONFIG(TAG, "KC868HaBinarySensor::dump_config; target=%u adapter=%u output=%u mode=%s",
        this->get_target_relay_controller_addr(),
        this->get_switch_adapter_addr(),
        this->get_bind_output(),
        this->input_mode_ == INPUT_MODE_MOMENTARY ? "momentary" : "edge_event"
      );
    }

    void KC868HaSwitch::setup() {
      ESP_LOGD(TAG, "KC868HaSwitch::setup");

      bool initial_state = this->get_initial_state_with_restore_mode().value_or(false);

      if (initial_state) {
        this->turn_on();
      } else {
        this->turn_off();
      }
    }
    void KC868HaSwitch::dump_config(){
      ESP_LOGCONFIG(TAG, "KC868HaSwitch::dump_config; target=%u adapter=%u output=%u",
        this->get_target_relay_controller_addr(),
        this->get_switch_adapter_addr(),
        this->get_bind_output()
      );
    }

    void KC868HaSwitch::write_state(bool state) {
      this->parent_->enqueue_tx(this);
      this->publish_state(state);
    }

    std::vector<uint8_t> KC868HaSwitch::build_tx_frame(bool state) {

      uint8_t data[21] = {  this->get_target_relay_controller_addr(), 0x03, 0x12, 0x55, 0xBB,
                            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

      int channel = this->get_bind_output();
      int byteIndex = (channel - 1) / 8; // determine which byte to modify
      int bitPosition = (channel - 1) % 8; // determine which bit to modify

      for (auto &element : *(this->switches_)) {
        if ((element->get_target_relay_controller_addr() == this->get_target_relay_controller_addr()) &&
            (element->get_bind_output() != this->get_bind_output())) {
          int elementChannel = element->get_bind_output();
          int elementByteIndex = (elementChannel - 1) / 8;
          int elementBitPosition = (elementChannel - 1) % 8;
          if (element->state == true) {
            data[20 - elementByteIndex] |= (1 << elementBitPosition); // set the bit
          } else {
            data[20 - elementByteIndex] &= ~(1 << elementBitPosition); // clear the bit
          }
        }
      }

      if (state == true) {
        data[20 - byteIndex] |= (1 << bitPosition); // set the bit
      } else {
        data[20 - byteIndex] &= ~(1 << bitPosition); // clear the bit
      }

      uint16_t crc = crc16(data, sizeof(data));
      uint8_t crc_h = static_cast<uint8_t>(crc & 0x00FF);
      uint8_t crc_l = static_cast<uint8_t>((crc & 0xFF00) >> 8);
      uint8_t uart_data[23] = {data[0], data[1], data[2], data[3],
                               data[4], data[5], data[6], data[7], data[8], data[9], data[10], data[11],
                               data[12], data[13], data[14], data[15], data[16], data[17], data[18], data[19], data[20],
                               crc_h, crc_l};

      return std::vector<uint8_t>(uart_data, uart_data + sizeof(uart_data));
    }

    uint16_t crc16(uint8_t *data, uint8_t length) {
      uint16_t crc = 0xFFFF;

      for (uint8_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 8; j > 0; j--) {
          if (crc & 0x0001) {
            crc = (crc >> 1) ^ 0xA001;
          } else {
            crc >>= 1;
          }
        }
      }

      return crc;
    }

    char* format_uart_data(uint8_t *uart_data, int length) {
      static char str[256] = {0};  // Output buffer
      char tmp[10];  // Temporary buffer

      str[0] = '\0';  // Clear the buffer
      for (int i = 0; i < length; i++) {
        sprintf(tmp, "%x:", uart_data[i]);
        strcat(str, tmp);  // Append to str
      }

      str[strlen(str)-1] = '\0';  // Replace the last colon with a null terminator

      return str;
    }


  }
}
