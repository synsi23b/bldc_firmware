#pragma once

// include arduino FOC generic angle sensor and synhal angle sensor
#include "sensors/GenericSensor.h"
#include "as5048/as5048.h"

// introduce the spi driver
#include "common/base_classes/BLDCDriver.h"
#include "drv8311p/drv8311p.hpp"

#include "CO_402.h"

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

#define  MOTOR_TASK_STACK_SIZE 512

class MotorTask : public syn::Thread {
  class StateChange {
    public:
    uint8_t type;
    uint8_t value;

    template<typename T>
    void set_value(T val)
    {
      value = (uint8_t)val;
    }
  };
public:
  MotorTask();

  static void init_state(uint16_t* pStatus, int8_t* pMode)
  {
    _motor_state.init(pStatus, pMode);
    _motor_state.set_modechange_cb(&MotorTask::set_mode);
  }

  static void update_state();

  static void set_target(float x)
  {
    _target = x;
  }

  static void set_mode(State402::OperationMode mode)
  {
    _setmode = mode;
  }

  static int32_t angle_zero_offset()
  {
    if (_pfoc_motor)
    {//return sensor_direction*LPF_angle(sensor->getAngle()) - sensor_offset;
      float meca = _foc_angle_sense.getMechanicalAngle();
      if(_pfoc_motor->sensor_direction < 0)
        meca = -meca;
      return meca*1000.0;
    }
    return 0;
  }

private:
  // the foc update loop
  void run();
  // init function for hardware and whatever needs to init just once
  static void hard_init();
  // init function for the entire motorcontrol and simple-foc
  static bool motor_init();
  // copy OD PID values
  static void motor_set_pid();
  // run motor homing if necessary
  static bool enable_motor();
  // run motor homing if necessary
  static bool home_motor();
  // set motor offset if necessary
  static void set_motor_sensor_offset();
  // specify read angle function for SimpleFoc generic sensor
  static float read_as5048();
  // set or clear nfault, get nfault state
  static void set_nfault(bool yesglow);
  static bool nfault_low();
  // foc compatible angle sensor setup
  static AS5048 _angle_sens;
  static GenericSensor _foc_angle_sense;
  // foc compatible spi abstraction
  static Driver8311p _foc_driver;
  static BLDCMotor* _pfoc_motor;

  static State402 _motor_state;
  // target to be reached, value depends on mode
  static float _target;
  syn::Gpio pin_drv_nfault;
  //syn::MailBox_Embos _statechange;
  static volatile State402::OperationMode _setmode;
  static volatile State402::OperationMode _actmode;
  // PID check values
  static int32_t velo_p;
  static int32_t velo_i;
  static int32_t velo_d;
  static int32_t velo_ramp;
  static int32_t angle_p;
  static int32_t angle_ramp;
  // nfault indicator LED
  static syn::Gpio _led_nfault;
  static bool motor_initialized;
  // adc voltages 3x phase + chip temp
  static uint16_t _voltages[4];
  // proces stack
  static uint32_t motor_stack[MOTOR_TASK_STACK_SIZE];
};
