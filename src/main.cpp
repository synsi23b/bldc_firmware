#include <synhal.h>
#include <stdio.h>
// include motor task
#include "motorcontrol.h"
MotorTask mot_task;

// include canopen object dictionary
#include "OD.h"

// include eeprom
#include <zd24c08a/zd24c08a.hpp>
Zetta8k eeprom;


//#ifndef NDEBUG
//syn::Mutex mut;
//static void _Write(char const *s, int i)
//{
//  mut.lock();
//  printf(s, i);
//  mut.unlock();
//}
//#endif


//static void printf_eeprom(uint16_t addr, uint32_t val, bool succ, bool r_nw)
//{
//#ifndef NDEBUG
//  mut.lock();
//  if(r_nw)
//    printf("Read %d: %d %x\n", addr, succ, val);
//  else
//    printf("Write %d: %d %x\n", addr, succ, val);
//  mut.unlock();
//#endif
//}

//static void test_eeprom()
//{
//  uint32_t value;
//  bool success;

//  success = eeprom.read(0, value);
//  printf_eeprom(0, value, success, true);

//  value = 0xFFAA9955;
//  success = eeprom.write(4, value);
//  printf_eeprom(4, value, success, false);
//  syn::Thread::sleep(3);

//  success = eeprom.read(4, value);
//  printf_eeprom(4, value, success, true);

//  success = eeprom.read(2, value);
//  printf_eeprom(2, value, success, true);


//  value = 0xDEADBEEF;
//  success = eeprom.write(12, value);
//  printf_eeprom(12, value, success, false);
//  syn::Thread::sleep(3);

//  value = 0xDEADBEEF;
//  success = eeprom.write(1020, value);
//  printf_eeprom(1020, value, success, false);
//  syn::Thread::sleep(3);

//  success = eeprom.read(14, value);
//  printf_eeprom(14, value, success, true);

//  success = eeprom.read(16, value);
//  printf_eeprom(16, value, success, true);
//}


//class HPTask : public syn::Thread
//{
//public:
//  HPTask() : syn::Thread("HP_Task", 100, 300)
//  {
//  }

//  void run()
//  {
//    int i = 0;
//    syn::Gpio green('f', 1);
//    syn::Gpio red('g', 10);

//    green.mode(syn::Gpio::Mode::out_open_drain);
//    red.mode(syn::Gpio::Mode::out_open_drain);
//    //eeprom.init(2, true);
//    float target = 0.0f;
//    sleep(5000);
//    while (1)
//    {
//      //green.toggle();
//      //red.toggle();
//      mot_task.set_target(2.0);
//      sleep(1000);
//      //green.toggle();
//      //red.toggle();
//      mot_task.set_target(0.0);
//      sleep(1000);
//      //green.toggle();
//      //red.toggle();
//      mot_task.set_target(-4.0);
//      sleep(500);
//      //green.toggle();
//      //red.toggle();
//      mot_task.set_target(0.0);
//      sleep(1000);
//    }
//  }
//};
//static uint32_t stack2[2000];

// Lowest priority thread
// process potentially long running CAN tasks
// wake up higher priority threads if neccessairy
// can do application code after call to process

#define EEPROM_LSS_STORE 0
#define EEPROM_MOTOR_CFG 48
// #define EEPROM_RESISTANCE_STORE 8
// #define EEPROM_SENSOR_DIR_STORE 12
// #define EEPROM_SENSOR_ZERO_STORE 16
// #define EEPROM_SENSOR_OFFSET_STORE 20


class CANopenApp : public syn::Thread
{
public:
  CANopenApp() : syn::Thread("CAN_app", SYN_OS_PRIO_LOW, 256)
  {
  }

  void run()
  {
    led_rd.init('f', 1);
    led_rd.mode(syn::Gpio::out_push_pull);
    led_gr.init('g', 10);
    led_gr.mode(syn::Gpio::out_push_pull);
    {
      syn::Gpio led_nfault('a', 3);
      led_nfault.mode(syn::Gpio::out_open_drain);
      led_nfault.clear();
    }

    // initialize eeprom and link with canopen
    eeprom.init(2, true);
    syn::CANopenNode::init_lss_store(&eeprom, EEPROM_LSS_STORE);
    {
      // initialize node with address 0xff to put it into config mode
      // if there is a config found in the eeprom, it will load that instead.
      // do it in the brackets because we do not need the return value after this
      int32_t ret = syn::CANopenNode::init(0xff, 1000);
      if(ret == 0)
        mot_task.start();
      else
        printf("CAN init return %d\n", ret);
    }

    eeprom_motor_params_load();

    // set heartbeat timer to 5000ms using CANopen node OD interface
    //OD_set_u16(OD_find(OD, 0x1017), 0, 5000, false);

    // link the motor OD command entries with the motor task
    MotorTask::init_state(&OD_RAM.x6041_statusWord, &OD_RAM.x6061_modesOfOperationDisplay);
    uint16_t counter = 0;
    uint16_t counter_eeprom = 0;
    while (1)
    {
      syn::CANopenNode::process(led_gr, led_rd);
      if(++counter == 10)
      {
        counter = 0;
        MotorTask::update_state();
      }
      if(++counter_eeprom == 1000)
      {
        counter_eeprom = 0;
        eeprom_motor_params_edit();
      }
      syn::Thread::sleep(1);
    }
  }

  static void eeprom_motor_params_load()
  {
    Zetta8k::Page page;
    if(!eeprom.read_page(EEPROM_MOTOR_CFG, page) || (page.data.ui32[0] & 0xFFFFFF00) != 0x73657400)
    {
      printf("no cfg\n");
      return;
    }

    OD_RAM.x3000_motorPoles = page.data.ui8[0];
    OD_RAM.x3001_motorResistance = page.data.ui16[2];
    OD_RAM.x3080_motorSensorDirection = page.data.ui16[3];
    OD_RAM.x3081_motorZeroElectricAngle = page.data.ui32[2];
    OD_RAM.x3082_motorSensorOffset = page.data.ui32[3];
  }

  static void eeprom_motor_params_edit()
  {
    if(OD_RAM.x1011_restoreDefaultParameters[3] == 0x64616F6C)
    {
      printf("restore\n");
      OD_RAM.x1011_restoreDefaultParameters[3] = 1;
      eeprom.write(EEPROM_MOTOR_CFG, 0);
    }
    if(OD_RAM.x1010_storeParameters[3] == 0x65766173)
    {
      printf("save\n");
      OD_RAM.x1010_storeParameters[3] = 1;
      // OD_RAM.x3000_motorPoles = page.ui8[0];
      // OD_RAM.x3001_motorResistance = page.ui16[2];
      // OD_RAM.x3080_motorSensorDirection = page.ui16[3];
      // OD_RAM.x3081_motorZeroElectricAngle = page.ui32[2];
      // OD_RAM.x3082_motorSensorOffset = page.ui32[3];
      Zetta8k::Page page;
      page.data.ui32[0] = 0x73657400 | OD_RAM.x3000_motorPoles;
      page.data.ui16[2] = OD_RAM.x3001_motorResistance;
      page.data.ui16[3] = OD_RAM.x3080_motorSensorDirection;
      page.data.ui32[2] = OD_RAM.x3081_motorZeroElectricAngle;
      //page.data.ui32[3] = OD_RAM.x3082_motorSensorOffset;
      page.data.ui32[3] = MotorTask::angle_zero_offset();
      eeprom.write_page(EEPROM_MOTOR_CFG, page);
    }
  }
private:
  syn::Gpio led_gr;
  syn::Gpio led_rd;
  //syn::Gpio led_nfault;
};


CANopenApp canprocess;


int main(void)
{
  syn::System::init();
  syn::Gpio::enable_gpio_osc_out();

  //hptask.start();

  canprocess.start();

  // only for debugging
  //mut.init();
  /* Start scheduler */
  syn::System::spin();
  /* We should never get here as control is now taken by the scheduler */
  for (;;)
    ;
}
