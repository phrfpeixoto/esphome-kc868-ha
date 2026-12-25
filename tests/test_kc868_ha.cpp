#include "kc868_ha_component.h"
#include <cassert>
#include <iostream>
using namespace esphome;
using namespace esphome::kc868_ha;

class TestComponent : public KC868HaComponent {
 public:
  using KC868HaComponent::KC868HaComponent;
  size_t queued() const { return tx_queue_.size(); }
  size_t buffered() const { return rx_buffer_.size(); }
  uint8_t first_target() const { return tx_queue_.front().target_relay_controller_addr; }
  uint32_t recovered() const { return stat_recovered_; }
};
struct Fixture {
  uart::UARTComponent uart;
  TestComponent component{&uart};
  KC868HaSwitch outputs[10];
  KC868HaBinarySensor sensor;
  Fixture() {
    now=0; component.setup();
    for (int i=0;i<10;i++) {
      outputs[i].set_target_relay_controller_addr(1);
      outputs[i].set_switch_adapter_addr(10);
      outputs[i].set_bind_output(i+1);
      component.register_switch(&outputs[i]);
    }
    sensor.set_target_relay_controller_addr(1);
    sensor.set_switch_adapter_addr(10);
    sensor.set_bind_output(1);
    component.register_binary_sensor(&sensor);
  }
  // The TX queue holds one entry per target controller.
  void split_targets() { for (int i=0;i<10;i++) outputs[i].set_target_relay_controller_addr(i+1); }
  void tick(uint32_t t) {now=t; component.loop();}
  void receive(const std::vector<uint8_t> &bytes) {uart.rx.insert(uart.rx.end(),bytes.begin(),bytes.end());}
};
std::vector<uint8_t> frame(uint8_t output, uint8_t action) {
  std::vector<uint8_t> d(21); d[0]=1; d[3]=10; d[7]=output; d[8]=action;
  auto crc=crc16(d.data(),19); d[19]=crc&255; d[20]=crc>>8; return d;
}
std::vector<uint8_t> event(uint8_t action) { return frame(101, action); }
int main() {
  { // Repeated transitions collapse; later frames cannot replay stale bitmaps.
    Fixture f;
    f.outputs[0].write_state(true); f.outputs[1].write_state(true);
    f.outputs[0].write_state(false);
    assert(f.component.queued()==1 && f.uart.tx.empty());
    f.tick(99); assert(f.uart.tx.empty());
    f.tick(100); assert(f.uart.tx.size()==1 && f.uart.tx[0][20]==2);
    f.tick(1000); assert(f.uart.tx.size()==1 && f.uart.flushes==1);
    auto &sent=f.uart.tx[0]; assert(sent.size()==23);
    auto crc=crc16(sent.data(),21); assert(sent[21]==(crc&255) && sent[22]==(crc>>8));
  }
  { // Every adapter accepts any frame for its target, so one frame covers all adapters.
    Fixture f; f.outputs[1].set_switch_adapter_addr(11);
    f.outputs[0].write_state(true); f.outputs[1].write_state(true);
    assert(f.component.queued()==1);
    f.tick(100); assert(f.uart.tx.size()==1 && f.uart.tx[0][20]==3);
  }
  { // All outputs of one target fit in one frame.
    Fixture f; for(int i=0;i<10;i++) f.outputs[i].write_state(true);
    assert(f.component.queued()==1);
    f.tick(100); assert(f.uart.tx.size()==1 && f.uart.tx[0][20]==255 && f.uart.tx[0][19]==3);
  }
  { // Different targets stay queued, in order, without a fixed limit.
    Fixture f; f.split_targets();
    for(int i=0;i<10;i++) f.outputs[i].write_state(true);
    f.outputs[0].write_state(false); f.outputs[0].write_state(true);
    assert(f.component.queued()==10);
    for(int i=0;i<10;i++) {
      assert(f.component.first_target()==i+1);
      f.tick(100*(i+1));
      assert(f.uart.tx.size()==static_cast<size_t>(i+1) && f.uart.tx.back()[0]==i+1);
    }
    assert(f.component.queued()==0);
  }
  { // The guard begins after flush and applies even with zero RX quiet time.
    Fixture f; f.split_targets(); f.component.set_tx_quiet_time(0); f.uart.flush_duration=24;
    f.outputs[0].write_state(true); f.outputs[1].write_state(true);
    f.tick(0); assert(now==24 && f.uart.tx.size()==1);
    f.tick(123); assert(f.uart.tx.size()==1);
    f.tick(124); assert(f.uart.tx.size()==2);
  }
  { // A configured guard is measured from flush completion, independently of RX quiet time.
    Fixture f; f.split_targets(); f.component.set_tx_guard_time(250); f.uart.flush_duration=24;
    f.outputs[0].write_state(true); f.outputs[1].write_state(true);
    f.tick(100); assert(now==124 && f.uart.tx.size()==1);
    f.receive(event(1)); f.receive(event(2)); f.tick(150); assert(f.sensor.updates==2);
    f.tick(250); f.tick(373); assert(f.uart.tx.size()==1);
    f.tick(374); assert(f.uart.tx.size()==2);
  }
  { // RX during the guard is delivered immediately and extends the RX wait.
    Fixture f; f.split_targets(); f.component.set_tx_quiet_time(250);
    f.outputs[0].write_state(true); f.outputs[1].write_state(true); f.tick(250);
    f.receive(event(1)); f.tick(300); assert(f.sensor.state && f.sensor.updates==1);
    f.receive(event(2)); f.tick(340); assert(!f.sensor.state && f.sensor.updates==2);
    f.tick(589); assert(f.uart.tx.size()==1); f.tick(590); assert(f.uart.tx.size()==2);
  }
  { // Noise followed by fragmented and consecutive valid frames resynchronizes.
    Fixture f; auto press=event(1); f.receive({255,255,17});
    f.receive(std::vector<uint8_t>(press.begin(),press.begin()+10)); f.tick(1);
    assert(f.sensor.updates==0 && f.component.buffered()==13);
    f.receive(std::vector<uint8_t>(press.begin()+10,press.end())); f.receive(event(2)); f.tick(2);
    assert(f.sensor.updates==2 && !f.sensor.state && f.component.buffered()==0);
  }
  { // Corruption, a deleted byte, and an inserted byte must not lose following frames.
    for(int mode=0;mode<3;mode++) {
      Fixture f; auto broken=event(1);
      if(mode==0) broken[19]^=1;
      if(mode==1) broken.erase(broken.begin()+8);
      if(mode==2) broken.insert(broken.begin()+8,255);
      f.receive(broken); f.receive(event(2)); f.tick(1);
      assert(f.sensor.updates==2 && !f.sensor.state && f.component.buffered()==0);
      assert(f.component.recovered()==1);
    }
  }
  { // Persistent noise uses bounded storage; partial RX restarts the quiet timer.
    Fixture f; f.outputs[0].write_state(true);
    f.receive(std::vector<uint8_t>(4096,255)); f.tick(50);
    assert(f.component.buffered()==20 && f.uart.tx.empty());
    f.receive({255}); f.tick(149); f.tick(248); assert(f.uart.tx.empty());
    f.tick(249); assert(f.uart.tx.size()==1);
  }
  { // RX callbacks can enqueue/coalesce commands without disrupting parsing.
    Fixture f; f.sensor.on_state=[&](bool state){f.outputs[0].write_state(state);};
    f.receive(event(1)); f.receive(event(2)); f.tick(100);
    assert(f.sensor.updates==2 && f.component.queued()==1 && f.uart.tx.empty());
    f.tick(200); assert(f.uart.tx.size()==1 && f.uart.tx[0][20]==0);
  }
  { // Guard and RX elapsed-time arithmetic survive millis rollover.
    Fixture f; f.split_targets(); f.component.set_tx_quiet_time(0);
    f.outputs[0].write_state(true); f.outputs[1].write_state(true);
    f.tick(0xfffffff0U); f.tick(83); assert(f.uart.tx.size()==1);
    f.tick(84); assert(f.uart.tx.size()==2);
  }
  { // RX observed before rollover still requires the complete quiet period.
    Fixture f; f.outputs[0].write_state(true);
    f.receive({255}); f.tick(0xfffffff0U);
    f.tick(83); assert(f.uart.tx.empty());
    f.tick(84); assert(f.uart.tx.size()==1);
  }
  { // Lost EdgeEvent frames: every tap still fires on_press exactly once.
    for (int lost=0; lost<6; lost++) {
      Fixture f; int presses=0; f.sensor.on_state=[&](bool state){presses+=state;};
      for (int i=0;i<6;i++) {
        if (i!=lost) f.receive(event(i%2==0 ? 1 : 2));
        f.tick(150*(i+1));
      }
      assert(presses==3);
      // Losing the very last release cannot be noticed until the next tap.
      assert(f.component.recovered()==(lost==5 ? 0U : 1U));
    }
  }
  { // Momentary: one frame per tap, each one fires on_press; the +100 form is ignored.
    Fixture f; f.sensor.set_input_mode(INPUT_MODE_MOMENTARY);
    int presses=0; f.sensor.on_state=[&](bool state){presses+=state;};
    for(int i=0;i<3;i++) {f.receive(frame(1,1)); f.tick(150*(i+1)); assert(!f.sensor.state);}
    assert(presses==3);
    f.receive(event(1)); f.receive(frame(2,1)); f.receive(frame(1,0)); f.tick(600);
    assert(presses==3);
  }
  { // EdgeEvent sensors ignore Momentary frames.
    Fixture f; f.receive(frame(1,1)); f.tick(1); assert(f.sensor.updates==0);
  }
  { // Exact frame produced by adapter firmware 231025 in Momentary mode (target 2, adapter 20, output 6).
    Fixture f; f.sensor.set_input_mode(INPUT_MODE_MOMENTARY);
    f.sensor.set_target_relay_controller_addr(2); f.sensor.set_switch_adapter_addr(20); f.sensor.set_bind_output(6);
    f.receive({0x02,0x10,0x00,0x14,0x00,0x06,0x0c,0x06,0x01,0,0,0,0,0,0,0,0,0,0,0x4d,0x68});
    f.tick(1); assert(f.sensor.updates==2 && !f.sensor.state);
  }
  { // LED frames wait for the release of a held button.
    Fixture f; f.receive(event(1)); f.tick(10); f.outputs[0].write_state(true);
    f.tick(600); assert(f.uart.tx.empty());
    f.receive(event(2)); f.tick(700); assert(f.uart.tx.empty());
    f.tick(799); assert(f.uart.tx.empty()); f.tick(800); assert(f.uart.tx.size()==1);
  }
  { // A lost release delays LED frames only until the timeout.
    Fixture f; f.receive(event(1)); f.tick(10); f.outputs[0].write_state(true);
    f.tick(2009); assert(f.uart.tx.empty()); f.tick(2010); assert(f.uart.tx.size()==1);
  }
  std::cout << "PASS: lost frames, momentary, release hold, coalescing, fresh bitmaps, registered output retention, TX guard, RX quiet time, CRC recovery, callbacks, rollover\n";
}
