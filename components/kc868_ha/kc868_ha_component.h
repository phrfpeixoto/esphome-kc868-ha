#pragma once

#include <vector>

#include "esphome.h"

#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/switch/switch.h"

namespace esphome {
  namespace kc868_ha {

    class KC868HaComponent;

    // Must match the "Switcher Type" configured on the adapter with HA485_Ctrl.
    enum InputMode : uint8_t {
      // Adapter reports the press (EvtON) and the release (EvtOFF).
      INPUT_MODE_EDGE_EVENT = 0,
      // Adapter reports only the press; there is no release frame.
      INPUT_MODE_MOMENTARY = 1,
    };

    class KC868HaBinarySensor : public Component, public binary_sensor::BinarySensor {
    public:
      void set_target_relay_controller_addr(uint8_t addr) { this->target_relay_controller_addr_=addr; };
      uint8_t get_target_relay_controller_addr() { return this->target_relay_controller_addr_; };
      void set_switch_adapter_addr(uint8_t addr) { this->switch_adapter_addr_ = addr; };
      uint8_t get_switch_adapter_addr() { return this->switch_adapter_addr_; };
      void set_bind_output(uint8_t bind_output) { this->bind_output_ = bind_output; };
      uint8_t get_bind_output() { return this->bind_output_; };
      void set_input_mode(InputMode mode) { this->input_mode_ = mode; }
      InputMode get_input_mode() { return this->input_mode_; }
      // Handles one (output, action) pair of an adapter frame. Returns true if
      // a lost frame had to be compensated for.
      bool handle_event(uint8_t output, uint8_t action);
      // True while an EdgeEvent button is held and its release frame is still due.
      bool is_release_pending(uint32_t timeout_ms) const;
      void setup() override;
      void dump_config() override;

    protected:
      uint8_t target_relay_controller_addr_;
      uint8_t switch_adapter_addr_;
      uint8_t bind_output_;
      InputMode input_mode_{INPUT_MODE_EDGE_EVENT};
      bool pressed_{false};
      uint32_t pressed_ms_{0};
    };

    class KC868HaSwitch : public Component, public switch_::Switch {
    public:
      void set_parent(KC868HaComponent *parent) { this->parent_ = parent; }
      void set_uart(uart::UARTComponent *uartComponent) { this->uart_ = uartComponent;};
      void set_target_relay_controller_addr(uint8_t addr) { this->target_relay_controller_addr_=addr; };
      uint8_t get_target_relay_controller_addr() { return this->target_relay_controller_addr_; };
      void set_switch_adapter_addr(uint8_t addr) { this->switch_adapter_addr_ = addr; };
      uint8_t get_switch_adapter_addr() { return this->switch_adapter_addr_; };
      void set_bind_output(uint8_t bind_output) { this->bind_output_ = bind_output; };
      uint8_t get_bind_output() { return this->bind_output_; };

      void setup() override;
      void write_state(bool state) override;
      std::vector<uint8_t> build_tx_frame(bool state);
      void dump_config() override;
      void set_switches(std::vector<kc868_ha::KC868HaSwitch *>* switches_)  { this->switches_ = switches_; };

    protected:
      KC868HaComponent *parent_{nullptr};
      uart::UARTComponent *uart_;
      uint8_t target_relay_controller_addr_;
      uint8_t switch_adapter_addr_;
      uint8_t bind_output_;
      std::vector<kc868_ha::KC868HaSwitch *>* switches_;
    };

    class KC868HaComponent : public Component, public uart::UARTDevice {
    public:
      KC868HaComponent(uart::UARTComponent *uartComponent) : UARTDevice(uartComponent) {
        this->uart_ = uartComponent;
      }
      //void set_target_relay_controller_addr(uint8_t addr) { this->target_relay_controller_addr_=addr; };
      //uint8_t get_target_relay_controller_addr() { return this->target_relay_controller_addr_; };
      //void set_switch_adapter_addr(uint8_t addr) { this->switch_adapter_addr_=addr; };
      //uint8_t get_switch_adapter_addr() { return this->switch_adapter_addr_; };
      void register_binary_sensor(kc868_ha::KC868HaBinarySensor *obj)  { this->binary_sensors_.push_back(obj); };
      void register_switch(kc868_ha::KC868HaSwitch *obj)  {
        obj->set_parent(this);
        obj->set_uart(this->uart_);
        obj->set_switches(&(this->switches_));
        this->switches_.push_back(obj);
      };
      void setup() override;
      void loop() override;
      void dump_config() override;

      void enqueue_tx(KC868HaSwitch *output);
      void set_tx_quiet_time(uint32_t quiet_time_ms) { this->tx_quiet_time_ms_ = quiet_time_ms; }
      void set_tx_guard_time(uint32_t guard_time_ms) { this->tx_guard_time_ms_ = guard_time_ms; }
      void set_tx_release_timeout(uint32_t timeout_ms) { this->tx_release_timeout_ms_ = timeout_ms; }
      void set_stats_interval(uint32_t interval_ms) { this->stats_interval_ms_ = interval_ms; }

    protected:
      uint32_t tx_quiet_time_ms_{100};
      uint32_t tx_guard_time_ms_{100};
      uint32_t tx_release_timeout_ms_{2000};
      uint32_t stats_interval_ms_{60000};
      bool is_release_pending_();
      void log_stats_();
      uint32_t last_stats_ms_{0};
      uint32_t stat_rx_bytes_{0};
      uint32_t stat_rx_frames_{0};
      uint32_t stat_rx_unmatched_{0};
      uint32_t stat_rx_discarded_{0};
      uint32_t stat_recovered_{0};
      uint32_t stat_tx_frames_{0};
      struct PendingController {
        uint8_t target_relay_controller_addr;
        KC868HaSwitch *representative_output;
      };
      uint32_t last_rx_ms_{0};
      uint32_t last_tx_ms_{0};
      bool has_tx_occurred_{false};
      std::vector<uint8_t> rx_buffer_;
      size_t rx_discarded_bytes_{0};
      bool tx_deferred_logged_{false};
      std::vector<PendingController> tx_queue_;
      uart::UARTComponent *uart_;
      uint8_t target_relay_controller_addr_;
      uint8_t switch_adapter_addr_;
      std::vector<kc868_ha::KC868HaBinarySensor *> binary_sensors_;
      std::vector<kc868_ha::KC868HaSwitch *> switches_;
    };

    uint16_t crc16(uint8_t *data, uint8_t length);
    char* format_uart_data(uint8_t *uart_data, int length);
  }
}
