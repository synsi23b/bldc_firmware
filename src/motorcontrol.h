#pragma once

// include arduino FOC generic angle sensor and synhal angle sensor
#include "sensors/GenericSensor.h"
#include "as5048/as5048.h"

// introduce the spi driver
#include "common/base_classes/BLDCDriver.h"
#include "drv8311p/drv8311p.hpp"

class Driver8311p : public BLDCDriver {
public:
  Driver8311p();

  /** Initialise hardware */
  virtual int init();
  /** Enable hardware */
  virtual void enable();
  /** Disable hardware */
  virtual void disable();

  //long pwm_frequency; //!< pwm frequency value in hertz
  //float voltage_power_supply; //!< power supply voltage
  //float voltage_limit; //!< limiting voltage set to the motor


  //float dc_a; //!< currently set duty cycle on phaseA
  //float dc_b; //!< currently set duty cycle on phaseB
  //float dc_c; //!< currently set duty cycle on phaseC

  //bool initialized = false; // true if driver was successfully initialized
  //void* params = 0; // pointer to hardware specific parameters of driver

  /**
   * Set phase voltages to the harware
   *
   * @param Ua - phase A voltage
   * @param Ub - phase B voltage
   * @param Uc - phase C voltage
  */
  virtual void setPwm(float Ua, float Ub, float Uc);

  /**
   * Set phase state, enable/disable
   *
   * @param sc - phase A state : active / disabled ( high impedance )
   * @param sb - phase B state : active / disabled ( high impedance )
   * @param sa - phase C state : active / disabled ( high impedance )
  */
  virtual void setPhaseState(PhaseState sa, PhaseState sb, PhaseState sc);

  //debug
  void print_status();
private:
  Drv8311p _drv;
};

#include "BLDCMotor.h"

class MotorTask : public syn::Thread {
  static const int MODE_INI = 0x01;
  static const int MODE_VEL = 0x02;

public:
  MotorTask();

  void set_target(float x)
  {
    _target = x;
  }

  void stop()
  {
    _command = MODE_INI;
  }

  void mode_velocity()
  {
    _command = MODE_VEL;
  }
private:
  // the foc update loop
  void run();
  // init function for the entire motorcontrol and simple-foc
  void motor_init(BLDCMotor& foc_motor);
  // specify read angle function for SimpleFoc generic sensor
  static float read_as5048();
  // foc compatible angle sensor setup
  static AS5048 _angle_sens;
  static GenericSensor _foc_angle_sense;
  // foc compatible spi abstraction
  static Driver8311p _foc_driver;
  // target to be reached, value depends on mode
  float _target;
  syn::Gpio pin_drv_nfault;
  uint8_t _command;
  uint8_t _mode;
  uint32_t stack[512];
};
