#include <synhal.h>
#include <stdio.h>

#include "motorcontrol.h"
#include "OD.h"

// uncomment when using usb-synrpc
//#include "synrpc_usbcon.h"
//syn::UsbRpc::Handler packethandler;
#include <zd24c08a/zd24c08a.hpp>

syn::Mutex mut;
Zetta8k eeprom;
MotorTask mot_task;


static void _Write(char const *s, int i)
{
  mut.lock();
  printf(s, i);
  mut.unlock();
}

static void printf_eeprom(uint16_t addr, uint32_t val, bool succ, bool r_nw)
{
  mut.lock();
  if(r_nw)
    printf("Read %d: %d %x\n", addr, succ, val);
  else
    printf("Write %d: %d %x\n", addr, succ, val);
  mut.unlock();
}

static void test_eeprom()
{
  uint32_t value;
  bool success;

  success = eeprom.read(0, value);
  printf_eeprom(0, value, success, true);

  value = 0xFFAA9955;
  success = eeprom.write(4, value);
  printf_eeprom(4, value, success, false);
  syn::Thread::sleep(3);

  success = eeprom.read(4, value);
  printf_eeprom(4, value, success, true);

  success = eeprom.read(2, value);
  printf_eeprom(2, value, success, true);


  value = 0xDEADBEEF;
  success = eeprom.write(12, value);
  printf_eeprom(12, value, success, false);
  syn::Thread::sleep(3);

  value = 0xDEADBEEF;
  success = eeprom.write(1020, value);
  printf_eeprom(1020, value, success, false);
  syn::Thread::sleep(3);

  success = eeprom.read(14, value);
  printf_eeprom(14, value, success, true);

  success = eeprom.read(16, value);
  printf_eeprom(16, value, success, true);
}


class HPTask : public syn::Thread
{
public:
  HPTask() : syn::Thread("HP_Task", 100, 512, stack)
  {
  }

  void run()
  {
    int i = 0;
    syn::Gpio green('f', 1);
    syn::Gpio red('g', 10);

    //angle_sens.init(1);

    //syn::Gpio a8('a', 8);
    //syn::Gpio a9('a', 9);


    //a8.mode(syn::Gpio::Mode::out_open_drain);
    //a9.mode(syn::Gpio::Mode::out_open_drain);

    //a8.set();
    //a9.clear();

    green.mode(syn::Gpio::Mode::out_open_drain);
    red.mode(syn::Gpio::Mode::out_open_drain);
    //eeprom.init(2, true);
    float target = 0.0f;
    while (1)
    {
      //_Write("HPTask %d\n", i++);
      ++i;
      if(i == 40)
      {
        i = 0;
        green.toggle();
        red.toggle();
        //a8.toggle();
        //a9.toggle();
        if(target > 0.0f)
        {
          target = 0.0f;
        }
        else
        {
          target = 2.0f;
        }

        mot_task.set_target(target);
        //printf("T %d\n", int(target));
        //test_eeprom();
        //angle_sens.update();
        //printf("%d  -  %d  - %x\n", angle_sens.angle(), angle_sens.magnet_ok(), angle_sens.status());
      }
      sleep(50);
    }
  }

  uint32_t stack[512];
};


class LPTask : public syn::Thread
{
public:
  LPTask() : syn::Thread("LP_Task", 50, 256, 0)
  {
  }

  void run()
  {
    uint32_t i = 0;
    uint32_t b = 0;
    uint32_t mask = (1 << 11);
    uint32_t state = 0;
    //syn::Gpio rx('a', 11);
    sleep(5000);
    while (1)
    {
      uint32_t idr = GPIOA->IDR & mask;
      if(idr == 0)
      {
        if(idr != state)
        {
          state = idr;
          if(state)
            b |= 1;
          b <<= 1;
          ++i;
          if(i == 32)
          {
            i = 0;
            printf("%x\n", b);
            b = 0;
          }
        } 
      } 
    }
  }

  //uint32_t stack[256];
};


LPTask lptask;


// Lowest priority thread
// process potentially long running CAN tasks
// wake up higher priority threads if neccessairy
// can do application code after call to process
class CANopenApp : public syn::Thread
{
public:
  CANopenApp() : syn::Thread("CAN_app", SYN_OS_PRIO_LOW, 200, _stack)
  {
  }

  void run()
  {
    led_rd.init('g', 10);
    led_rd.mode(syn::Gpio::out_push_pull);
    led_gr.init('f', 1);
    led_gr.mode(syn::Gpio::out_push_pull);
    //led_app.init('c', 15);
    //led_app.mode(syn::Gpio::out_push_pull);

    //syn::VirtualEeprom storage(0);
    syn::CANopenNode::init_lss_store(0, 0x2323);
    {
      int32_t ret = syn::CANopenNode::init(0x27, 500);
      if(ret == 0)
        ;
        //servoloop.start();
      else
        printf("CAN init return %d\n", ret);
    }

    // set heartbeat timer to 100ms using CANopen node OD interface
    OD_set_u16(OD_find(OD, 0x1017), 0, 1000, false);
    //int counter = 0;
    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      //update_cyc_app_led();
      syn::Thread::sleep(1);
      //if(++counter == 1000)
      //{
      //  counter = 0;
      //  uint32_t val;
      //  motors[0].motor.read_reg(val, 0x6f);
      //  printf("%x\n", val);
      //}
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;

  uint32_t _stack[200];
};


CANopenApp canprocess;


int main(void)
{
  syn::System::init();
  // also start the usb-synrpc handler
  //packethandler.start();
  syn::Gpio::enable_gpio_osc_out();

  //lptask.start();
  canprocess.start();
  //mot_task.start();

  mut.init();
  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
