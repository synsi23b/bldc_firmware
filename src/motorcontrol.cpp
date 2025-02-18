#include "motorcontrol.h"
#include "math.h"
#include "common/foc_utils.h"
#include "common/defaults.h"
#include "drivers/hardware_api.h"
#include <stdio.h>
//#include "301/CO_ODinterface.h"
#include "OD.h"

const float SENSOR_RESOLUTION = 16383.0; // 14 bit
const float SENS_TO_RAD = (SENSOR_RESOLUTION / (2 * M_PI));


AS5048 MotorTask::_angle_sens;
GenericSensor MotorTask::_foc_angle_sense(&MotorTask::read_as5048, NULL);
Driver8311p MotorTask::_foc_driver;
State402 MotorTask::_motor_state;
BLDCMotor* MotorTask::_pfoc_motor;
float MotorTask::_target;
volatile State402::OperationMode MotorTask::_setmode;
volatile State402::OperationMode MotorTask::_actmode;
  // PID check values
int32_t MotorTask::velo_p;
int32_t MotorTask::velo_i;
int32_t MotorTask::velo_d;
int32_t MotorTask::velo_ramp;
int32_t MotorTask::angle_p;
int32_t MotorTask::angle_ramp;
syn::Gpio MotorTask::_led_nfault;
uint16_t MotorTask::_voltages[4];
uint32_t MotorTask::motor_stack[MOTOR_TASK_STACK_SIZE];

Print serial_out;

static void DEBUG_ONCE(const char* msg)
{
#ifndef NDEBUG
  static const char* DEBUG_ONCE_CHECK = 0;

  if(DEBUG_ONCE_CHECK != msg)
  {
    DEBUG_ONCE_CHECK = msg;
    printf(msg);
  }
#endif
}


MotorTask::MotorTask() : syn::Thread("Mot", SYN_OS_PRIO_HIGHEST, MOTOR_TASK_STACK_SIZE, motor_stack) {
  _pfoc_motor = NULL;
  _target = 0.0f;
  //_command = 0;
  _setmode = State402::OperationMode::No_Mode;
  _actmode = State402::OperationMode::No_Mode;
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
  bool success = _drv.init(3, 0);
  //print_status();
  if(success)
    success = _drv.clear_faults();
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
  if(success)
    success = _drv.write_pwm_period(500);
  initialized = success;
  return success;
}

void Driver8311p::print_status()
{
  //printf("STS: %X\n", _drv.status());
  //printf("TMP: %X\n", _drv.get_temp_status());
  //printf("SUP: %X\n", _drv.get_supply_status());
  //printf("DRV: %X\n", _drv.get_driver_status());
  //printf("SYS: %X\n", _drv.get_system_status());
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

void MotorTask::hard_init()
{
  // initialize adc
  //syn::Adc::init_auto_dma(_voltages, 4);
  //syn::Adc::enable(0, 0);
  //syn::Adc::enable(1, 1);
  //syn::Adc::enable(2, 2);
  //syn::Adc::enable(16, 3);
  syn::Adc::init_cont_single(16);
  syn::Adc::enable_temp();
  syn::Adc::start();
   // initialize angle sensor
  _angle_sens.init(1);
  _foc_angle_sense.init();

  // initialize the driver
  _foc_driver.pwm_frequency = 20000;
  _foc_driver.voltage_power_supply = 12.0;
  if(!_foc_driver.init())
  {
    while(1)
    {
      printf("Failed to init foc driver");
      sleep(1000);
    }
  }
}

bool MotorTask::motor_init()
{
  MotionControlType new_mode;
  switch(_setmode)
  {
  //case State402::OperationMode::Velocity:
  //  foc_motor.controller = MotionControlType::v;
  //  _actmode = _setmode;
  //  break;
  case State402::OperationMode::Profiled_Velocity:
    printf("velocity\n", _setmode);
    new_mode = MotionControlType::velocity;
    _actmode = _setmode;
    break;
  case State402::OperationMode::Profiled_Position:
    printf("position\n", _setmode);
    new_mode = MotionControlType::angle;
    _actmode = _setmode;
    break;
  case State402::OperationMode::Homing:
    printf("homing\n", _setmode);
    new_mode = MotionControlType::velocity;
    _actmode = _setmode;
    break;
  //case State402::OperationMode::Profiled_Torque:
  //  _pfoc_motor->controller = MotionControlType::torque;
  //  _actmode = _setmode;
  //  break;
  default:
    printf("init unknown mode %d\n", _setmode);
    _actmode = State402::OperationMode::No_Mode;
  }

  if(_actmode == State402::OperationMode::No_Mode)
    return false;

  if(_pfoc_motor == NULL)
  {
    // initialize and link the motor
    _pfoc_motor = new BLDCMotor(OD_RAM.x3000_motorPoles);
    _pfoc_motor->linkSensor(&_foc_angle_sense);
    _pfoc_motor->linkDriver(&_foc_driver);
    //foc_motor.linkCurrentSense();

    // if the sensor is already initialized, copy values here
    _pfoc_motor->sensor_direction = (Direction)OD_RAM.x3080_motorSensorDirection;
    if(OD_RAM.x3081_motorZeroElectricAngle != -12345)
      _pfoc_motor->zero_electric_angle = OD_RAM.x3081_motorZeroElectricAngle / 1000000.0;
  }

  // setup running parameters
  _foc_driver.voltage_power_supply = OD_RAM.x2000_voltage / 1000.0;
  // limit at the motor level?
  _foc_driver.voltage_limit = OD_RAM.x2000_voltage / 1000.0;
  
  // select modulation mode
  _pfoc_motor->foc_modulation = FOCModulationType::SpaceVectorPWM;

  // set control loop type to be used
  printf("set controller %d\n", new_mode);
  _pfoc_motor->controller = new_mode;
  velo_p = -1;
  velo_i = -1;
  velo_d = -1;
  velo_ramp = -1;
  angle_p = -1;
  angle_ramp = -1;
  motor_set_pid();
  return true;
}

void MotorTask::motor_set_pid()
{
  if(_pfoc_motor != NULL)
  {
    // set the motor PIDs and Limits
    _pfoc_motor->voltage_limit = OD_RAM.x2001_voltageLimit / 1000.0;
    _pfoc_motor->PID_velocity.limit = _pfoc_motor->voltage_limit;
    _pfoc_motor->velocity_limit = OD_RAM.x2002_velocityLimit / 1000.0;
    _pfoc_motor->P_angle.limit = _pfoc_motor->velocity_limit;
    //_pfoc_motor->current_limit = OD_RAM.x2003_currentLimit / 1000.0; // only needed if current control is actually possible

    if(velo_p != OD_RAM.x2010_velocityp ||
      velo_i != OD_RAM.x2011_velocityi ||
      velo_d != OD_RAM.x2012_velocityd ||
      velo_ramp != OD_RAM.x2013_velocityRamp)
    {
      velo_p = OD_RAM.x2010_velocityp;
      velo_i = OD_RAM.x2011_velocityi;
      velo_d = OD_RAM.x2012_velocityd;
      velo_ramp = OD_RAM.x2013_velocityRamp;
      printf("New V PID\n");
      syn::Region r;
      _pfoc_motor->PID_velocity.P = velo_p / 1000.0;
      _pfoc_motor->PID_velocity.I = velo_i / 1000.0;
      _pfoc_motor->PID_velocity.D = velo_d / 1000.0;
      _pfoc_motor->PID_velocity.output_ramp = velo_ramp;
      _pfoc_motor->PID_velocity.reset();
    }
    _pfoc_motor->LPF_velocity.Tf = OD_RAM.x2015_LPFVelocityTF / 1000.0;

    if(angle_p != OD_RAM.x2020_anglep ||
      angle_ramp != OD_RAM.x2023_angleRamp)
    {
      angle_p = OD_RAM.x2020_anglep;
      angle_ramp = OD_RAM.x2023_angleRamp;
      printf("New A PID\n");
      syn::Region r;
      _pfoc_motor->P_angle.P = angle_p / 1000.0;
      //_pfoc_motor->P_angle.I = OD_RAM.x2021_anglei / 1000.0;
      //_pfoc_motor->P_angle.D = OD_RAM.x2022_angled / 1000.0;
      _pfoc_motor->P_angle.output_ramp = angle_ramp;
      _pfoc_motor->P_angle.reset();
    }
    _pfoc_motor->LPF_angle.Tf = OD_RAM.x2025_LPFAngleTF / 1000.0;
  }
}

bool MotorTask::enable_motor() 
{
  if (_pfoc_motor->motor_status == FOCMotorStatus::motor_ready)
  {
    _pfoc_motor->enable();
    return true;
  }
  _pfoc_motor->init();
    // check if we can skip this if the motor is already homed and the config stored  
  bool ret = _pfoc_motor->initFOC() == 1;
  // copy new values to OD
  OD_RAM.x3080_motorSensorDirection = (uint8_t)_pfoc_motor->sensor_direction;
  OD_RAM.x3081_motorZeroElectricAngle = _pfoc_motor->zero_electric_angle * 1000000.0;
  printf("MOT_DIR %d\n", OD_RAM.x3080_motorSensorDirection);
  printf("MOT_ANG %d\n", OD_RAM.x3081_motorZeroElectricAngle);
  return ret;
}

void MotorTask::update_state()
{
  static uint16_t set_pid_throttle = 0;

  int16_t temp = syn::Adc::temperature(syn::Adc::read());
  if(temp > 127) temp = 127;
  else if(temp < -128) temp = -128;
  int8_t temp8 = temp & 0xFF;
  if(_motor_state.is_enabled())
  {
    syn::CANopenNode::lock_OD();
    _motor_state.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);
    OD_RAM.x6064_positionActualValue = _pfoc_motor->shaft_angle * 1000.0;
    OD_RAM.x606C_velocityActualValue = _pfoc_motor->shaft_velocity * 1000.0;
    OD_RAM.x6077_torqueActualValue = (_pfoc_motor->current_sp / _pfoc_motor->voltage_limit) * 1000.0;
    OD_RAM.x2500_coreTemperature = temp8;
    if(_actmode == State402::OperationMode::Profiled_Position)
    {
      //if(abs(OD_RAM.x607A_targetPosition - OD_RAM.x6064_positionActualValue) < 25)
      //{
      //  _motor_state.set_target_reached(true);
      //}
      //else
      //{
      //  _motor_state.set_target_reached(false);
      //}
      set_target(OD_RAM.x607A_targetPosition / 1000.0);
    }
    else if(_actmode == State402::OperationMode::Profiled_Velocity)
    {
      //if(abs(OD_RAM.x60FF_targetVelocity - OD_RAM.x606C_velocityActualValue) < 250)
      //{
      //  _motor_state.set_target_reached(true);
      //}
      //else
      //{
      //  _motor_state.set_target_reached(false);
      //}
      set_target(OD_RAM.x60FF_targetVelocity / 1000.0);
    }
    syn::CANopenNode::unlock_OD();
    if(++set_pid_throttle > 128)
    {
      set_pid_throttle = 0;
      motor_set_pid();
    }
  }
  else
  {
    _foc_angle_sense.update();
    int32_t angle;
    int32_t veloc;
    if(_pfoc_motor)
    {
      angle = _pfoc_motor->shaftAngle() * 1000.0;
      veloc = _pfoc_motor->shaftVelocity() * 1000.0;
    }
    else
    {
      angle = _foc_angle_sense.getAngle() * 1000.0;
      veloc = _foc_angle_sense.getVelocity() * 1000.0;
    }
    syn::CANopenNode::lock_OD();
    _motor_state.update(OD_RAM.x6040_controlWord, OD_RAM.x6060_modesOfOperation);
    OD_RAM.x6064_positionActualValue = angle;
    OD_RAM.x606C_velocityActualValue = veloc;
    OD_RAM.x6077_torqueActualValue = 0;
    OD_RAM.x2500_coreTemperature = temp8;
    syn::CANopenNode::unlock_OD();
  }
}

void MotorTask::set_nfault(bool yesglow)
{
  if(yesglow)
  {
    _led_nfault.mode(syn::Gpio::out_open_drain);
    _led_nfault.clear();
  }
  else
  {
    _led_nfault.mode(syn::Gpio::in_pullup);
    _led_nfault.set();
  }
}

bool MotorTask::nfault_low()
{
  return !_led_nfault.read();
}


void MotorTask::set_motor_sensor_offset()
{
  static int32_t offset = 0;

  if(OD_RAM.x6098_homingMethod == 0 && OD_RAM.x3082_motorSensorOffset != offset)
  {
    offset = OD_RAM.x3082_motorSensorOffset;
    _pfoc_motor->sensor_offset = float(offset) / 1000.0;
    printf("Sensor offset %d\n", offset);
  }
}

bool MotorTask::home_motor()
{
  if(OD_RAM.x6098_homingMethod == 0)
  {
    set_motor_sensor_offset();
    _actmode = State402::No_Mode;
    while(_motor_state.is_enabled() && State402::Homing == _setmode)
    {
      _pfoc_motor->loopFOC();
      _pfoc_motor->move(0.0);
      usleep(50);
    }
    return true;
  }
  bool ret = false;
  float pid_i = _pfoc_motor->PID_velocity.I;
  if(OD_RAM.x6098_homingMethod == 1)
  {
    // homing using velocity mode
    _motor_state.set_target_reached(false);
    _motor_state.set_target_attained(false);
    sleep(100);
    // set reached to notify start of home prepare
    _motor_state.set_target_reached(true);
    sleep(100);
    // set attained to notify preparation done
    _motor_state.set_target_attained(true);
    // clear target reached to notify start of movement
    _motor_state.set_target_reached(false);
    sleep(100);
    int counter = 5000; // ~500ms minimum run time
    
    _pfoc_motor->PID_velocity.I = OD_RAM.x2083_home_vel_pid_i / 1000.0;
    float target = OD_RAM.x2080_home_speed / 1000.0;
    uint16_t torque_limit_counter = 0;
    while(_motor_state.is_enabled() && _actmode == _setmode)
    {
      _pfoc_motor->loopFOC();
      _pfoc_motor->move(target);
      usleep(50);
      if(--counter == 0)
      {
        // check every so and so millisecond
        counter = 200;
        if(abs(OD_RAM.x6077_torqueActualValue) > OD_RAM.x2081_home_torque_limit)
        {
          if(++torque_limit_counter > OD_RAM.x2082_home_limit_count)
          {
            printf("Home done %d\n", OD_RAM.x6077_torqueActualValue);
            _pfoc_motor->loopFOC();
            _pfoc_motor->move(0.0);
            float off = OD_RAM.x607C_homeOffset / 1000.0;
            float old_offset = _pfoc_motor->sensor_offset;
            _pfoc_motor->sensor_offset = 0.0;
            _pfoc_motor->sensor_offset = -(off - _pfoc_motor->shaftAngle());
            printf("offset %d -> %d\n", int(old_offset *1000.0), int(_pfoc_motor->sensor_offset *1000.0));
            // set reached to notify end of movement
            _motor_state.set_target_reached(true);
            ret = true;
            break;
          }
        }
        else
        {
          torque_limit_counter = 0;
        }
      }
    }
    while(_motor_state.is_enabled() && _actmode == _setmode)
    {
      _pfoc_motor->loopFOC();
      _pfoc_motor->move(0.0);
      usleep(50);
    }
  }
  // leaving these bits set causes the ros driver to never send new commands
  _pfoc_motor->PID_velocity.I = pid_i;
  _motor_state.set_target_reached(false);
  _motor_state.set_target_attained(false);
  return ret;
}

void MotorTask::run()
{
  _led_nfault.init('a', 3);
  set_nfault(true);
  DEBUG_ONCE("MOT_run\n");
  SimpleFOCDebug::enable(&serial_out);
  hard_init();
  sleep(1000);
  while(true)
  {
    while(true)
    {
      while(_setmode == State402::No_Mode)
      {
        DEBUG_ONCE("MOT_no_mode\n");
        sleep(10);
      }

      DEBUG_ONCE("MOT_init\n");
      if(motor_init())
        break;
    }
    DEBUG_ONCE("MOT_mode\n");
    set_nfault(false);
    while(!_motor_state.is_enabled())
    {
      DEBUG_ONCE("MOT_wait_enable\n");
      sleep(5);
    }

    DEBUG_ONCE("MOT_enable\n");
    if(!enable_motor())
    {
      DEBUG_ONCE("MOT_enable_failed\n");
      continue;
    }

    // {
    //   int32_t angle = _foc_angle_sense.getAngle() * 1000.0;
    //   int32_t target = _target * 1000.0;
    //   printf("MOT A %d T %d\n", angle, target);
    // }
    if(_actmode == State402::OperationMode::Homing)
    {
      DEBUG_ONCE("MOT_home\n");
      home_motor();
    }
    else
    {
      DEBUG_ONCE("MOT_loop\n");
      set_motor_sensor_offset();
      while(_motor_state.is_enabled() && _actmode == _setmode)
      {
        _pfoc_motor->loopFOC();
        _pfoc_motor->move(_target);
        usleep(50);
      }
    }
    if(!_motor_state.is_enabled())
    {
      DEBUG_ONCE("MOT_disable\n");
      _pfoc_motor->disable();
      set_nfault(true);
    }
  }
}