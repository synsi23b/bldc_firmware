#include "motorcontrol.h"
#include "math.h"
#include "common/foc_utils.h"
#include "common/defaults.h"
#include "drivers/hardware_api.h"
#include <stdio.h>


const float SENS_TO_RAD = (16383.0 / (2 * M_PI));

AS5048 MotorTask::_angle_sens;
GenericSensor MotorTask::_foc_angle_sense(&MotorTask::read_as5048, NULL);
Driver8311p MotorTask::_foc_driver;

Print serial_out;



MotorTask::MotorTask() : syn::Thread("Mot", SYN_OS_PRIO_HIGHEST, 512, stack) {
  _target = 0.0f;
  _command = 0;
  _mode = 0;
}

float MotorTask::read_as5048()
{
  _angle_sens.update();
  float val = float(_angle_sens.angle()) / SENS_TO_RAD;
  //SimpleFOCDebug::print(val);
  return val;
}

Driver8311p::Driver8311p()
{
  voltage_power_supply = DEF_POWER_SUPPLY;
  voltage_limit = NOT_SET;
  pwm_frequency = NOT_SET;
}

  /** Initialise hardware */
int Driver8311p::init()
{
  _drv.init(3, 0);
  //print_status();
  _drv.clear_faults();
  //print_status();
    // PWM pins
  //pinMode(pwmA, OUTPUT);
  //pinMode(pwmB, OUTPUT);
  //pinMode(pwmC, OUTPUT);
  //if( _isset(enableA_pin)) pinMode(enableA_pin, OUTPUT);
  //if( _isset(enableB_pin)) pinMode(enableB_pin, OUTPUT);
  //if( _isset(enableC_pin)) pinMode(enableC_pin, OUTPUT);


  // sanity check for the voltage limit configuration
  if(!_isset(voltage_limit) || voltage_limit > voltage_power_supply) voltage_limit =  voltage_power_supply;

  // Set the pwm frequency to the pins
  // hardware specific function - depending on driver and mcu
  //params = _configure3PWM(pwm_frequency, pwmA, pwmB, pwmC);
  //initialized = (params!=SIMPLEFOC_DRIVER_INIT_FAILED);
  initialized = _drv.write_pwm_period(500);
  return initialized;
}

void Driver8311p::print_status()
{
  printf("STS: %X\n", _drv.status());
  printf("TMP: %X\n", _drv.get_temp_status());
  printf("SUP: %X\n", _drv.get_supply_status());
  printf("DRV: %X\n", _drv.get_driver_status());
  printf("SYS: %X\n", _drv.get_system_status());
}

  /** Enable hardware */
void Driver8311p::enable()
{
    // enable_pin the driver - if enable_pin pin available
    //if ( _isset(enableA_pin) ) digitalWrite(enableA_pin, enable_active_high);
    //if ( _isset(enableB_pin) ) digitalWrite(enableB_pin, enable_active_high);
    //if ( _isset(enableC_pin) ) digitalWrite(enableC_pin, enable_active_high);
    // set zero to PWM
    //setPwm(0,0,0);
    _drv.enable_pwm(true);
}
  
  /** Disable hardware */
void Driver8311p::disable()
{
  _drv.enable_pwm(false);
// set zero to PWM
  //setPwm(0, 0, 0);
  // disable the driver - if enable_pin pin available
  //if ( _isset(enableA_pin) ) digitalWrite(enableA_pin, !enable_active_high);
  //if ( _isset(enableB_pin) ) digitalWrite(enableB_pin, !enable_active_high);
  //if ( _isset(enableC_pin) ) digitalWrite(enableC_pin, !enable_active_high);
}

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
void Driver8311p::setPwm(float Ua, float Ub, float Uc)
{
  // limit the voltage in driver
  Ua = _constrain(Ua, 0.0f, voltage_limit);
  Ub = _constrain(Ub, 0.0f, voltage_limit);
  Uc = _constrain(Uc, 0.0f, voltage_limit);
  // calculate duty cycle
  // limited in [0,1]
  dc_a = _constrain(Ua / voltage_power_supply, 0.0f , 1.0f );
  dc_b = _constrain(Ub / voltage_power_supply, 0.0f , 1.0f );
  dc_c = _constrain(Uc / voltage_power_supply, 0.0f , 1.0f );

  // hardware specific writing
  // hardware specific function - depending on driver and mcu
  //_writeDutyCycle3PWM(dc_a, dc_b, dc_c, params);
  uint32_t a, b, c;
  a = 500.0 * dc_a;
  b = 500.0 * dc_b;
  c = 500.0 * dc_c;
  _drv.write_pwms(a, b,c);
}

  /**
   * Set phase state, enable/disable
   *
   * @param sc - phase A state : active / disabled ( high impedance )
   * @param sb - phase B state : active / disabled ( high impedance )
   * @param sa - phase C state : active / disabled ( high impedance )
  */
void Driver8311p::setPhaseState(PhaseState sa, PhaseState sb, PhaseState sc)
{
  (void)sa;
  (void)sb;
  (void)sc;
  // disable if needed
  //if( _isset(enableA_pin) &&  _isset(enableB_pin)  && _isset(enableC_pin) ){
    //digitalWrite(enableA_pin, sa == PhaseState::PHASE_ON ? enable_active_high:!enable_active_high);
    //digitalWrite(enableB_pin, sb == PhaseState::PHASE_ON ? enable_active_high:!enable_active_high);
    //digitalWrite(enableC_pin, sc == PhaseState::PHASE_ON ? enable_active_high:!enable_active_high);
  //}
}

void MotorTask::motor_init(BLDCMotor& foc_motor)
{
  // initialize angle sensor
  _angle_sens.init(1);
  _foc_angle_sense.init();
  // initialize the driver
  _foc_driver.pwm_frequency = 20000;
  _foc_driver.voltage_power_supply = 12;
  _foc_driver.voltage_limit = 3;
  _foc_driver.init();
  // initialize and link the motor
  foc_motor.linkSensor(&_foc_angle_sense);
  foc_motor.linkDriver(&_foc_driver);
  //foc_motor.linkCurrentSense();
  // set control loop type to be used
  foc_motor.controller = MotionControlType::velocity;
  //foc_motor.controller = MotionControlType::velocity_openloop;
  foc_motor.init();

  foc_motor.initFOC();
}

void MotorTask::run()
{
  syn::Gpio nfault('a', 3);
  nfault.mode(syn::Gpio::in_pullup);
  SimpleFOCDebug::enable(&serial_out);
  sleep(1000);
  BLDCMotor foc_motor(7);
  motor_init(foc_motor);

  //int counter = 0;
  while(true)
  {
    foc_motor.loopFOC();
    foc_motor.move(_target);
    usleep(100);
    //++counter;
    //if(counter == 10000)
    //{
    //  counter = 0;
    //  _foc_driver.print_status();
    //}
    //else
    //{
    //  usleep(100);
    //}
  }
}