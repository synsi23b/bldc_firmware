#include <synhal.h>
#include <stdio.h>

#include "motorcontrol.h"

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


//class LPTask : public syn::Thread
//{
//public:
//  LPTask() : syn::Thread("LP_Task", 50, 256, 0)
//  {
//  }

//  void run()
//  {
//    int i = 0;
//    while (1)
//    {
//      //_Write("LPTask %d\n", i++);
//      sleep(100);
//    }
//  }

//  //uint32_t stack[256];
//};


HPTask hptask;


int main(void)
{
  syn::System::init();
  // also start the usb-synrpc handler
  //packethandler.start();
  syn::Gpio::enable_gpio_osc_out();

  hptask.start();
  mot_task.start();

  mut.init();
  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
