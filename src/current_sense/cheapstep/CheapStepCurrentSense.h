#pragma once

#if defined(STM32G0xx)

#include <SimpleFOC.h>

#define CS_mVpA 293.333f // Current sense nominal millivolts per amp for 2.2k resistors

// Connections between CPU and driver
#define EN_DRV PB4
#define FAULT_PIN PC14
#define HFS_PIN PA15

// Stepstick enable and home pins
#define EN_PIN PC15
#define HOME_PIN PA12 // ADC_IN16

// Stepstick step and direction pins
#define STEP_PIN PB3 // TIM1_CH2
#define DIR_PIN PA8 // TIM1_CH1

// Encoder connector
#define SPI1_NSS PA4 // ADC_IN4
#define SPI1_SCK PA5 // ADC_IN5
#define SPI1_MISO PA6 // ADC_IN6
#define SPI1_MOSI PA7 // ADC_IN7

// Stepstick SPI pins
#define SPI2_NSS PA11 // GPIO (not hardware NSS) ADC_IN15
#define SPI2_SCK PB8
#define SPI2_MISO PB6
#define SPI2_MOSI PB7

// UART shares pins with SPI2
#define UART_TX SPI2_MISO
#define UART_RX SPI2_MOSI

// I2C
#define I2C2_SDA HOME_PIN
#define I2C2_SCL SPI2_NSS

// Current sense
#define CS1_PIN PA3 // ADC_IN3
#define CS2_PIN PA2 // ADC_IN2
#define CS3_PIN PA1 // ADC_IN1
#define CS4_PIN PA0 // ADC_IN0


// Current sense class for STM32G031G8U6 controlling MAX22213, with 4 unidirectional lowside channels
// It is split into per-instance members and a static management section, but in reality 
// only one instance can exist due to the way the IRQ handler works.
class CheapStepCurrentSense: public CurrentSense {
  public:  
    CheapStepCurrentSense(float mVpA, int pinA, int pinB, int pinC, int pinD);

    // CurrentSense interface implementing functions 
    int init() override;
    PhaseCurrent_s getPhaseCurrents() override;
    int driverAlign(float, bool) override { return skip_align; } // Auto-alignment not supported (fail if skip_align is false)
    void linkMotor(FOCMotor *_motor) { motor = _motor; }

    FOCMotor *motor = NULL;
    int pinD;
    float gain_d; //!< phase D gain
    float volts_to_amps_ratio; //!< Volts to amps ratio
    float last_known_lag = 0; // Angle of current vector (atan2 of AB current) minus applied electrical angle, wrapped to -pi,+pi range
    float low_speed_threshold = _PI; // motor.shaft_velocity where last_known_lag should be set to 0 even if it's not measurable
    int raw_min = 10; // Minimum ADC reading to be considered valid (after subtracting zero offset)



  // --- ADC management section (can be used without a class instance) ---

    enum Channel { 
      nss = 0, // PA4/A4
      sck,     // PA5/A5
      miso,    // PA6/A6
      mosi,    // PA7/A7
      nss2,    // PA11/A15
      home,    // PA12/A16

      num
    };

    static void initADC(); // Can be called at startup, but loop() will do it automatically if needed.
    void irq();

    static bool setChannelEnabled(Channel channel, bool enable);

    // This will automatically enable the requested channel and wait for result if not already enabled. Results are 0-16383 range.
    static int getResult(Channel channel); // Enables channel if not already enabled, and averages both samples if <4 channels enabled
    static inline int getResultFast(Channel channel) { return *result[channel]; } // Skip enable check
    static inline int getResultFast2(Channel channel) { return result[channel][0] + result[channel][6] >> 1; } // Use this if you know there are <4 channels enabled
    static int getTemperature(); // °C
    static Channel pinToChannel(int pin); // Takes pin name like PA4

    // These should only be modified internally, but can be read by user code
    static CheapStepCurrentSense *instance; // Only one instance allowed for now
    static bool adc_initialized;
    static uint8_t stage; // Toggles between 0 and 0xf when each pair of currents is sampled
    static uint8_t enabled_flags; // Which user channels are enabled (one bit per Channel enum value)
    static uint8_t enabled_num; // Number of user channels enabled
    static uint32_t chselr[2]; // CHSELR register values for user channels (CHSELRMOD format)
    static volatile uint16_t *result[Channel::num]; // Location in dma_buffer for each channel
    static volatile uint16_t dma_buffer[12]; // c3,c2,temp, u0,u1,u2, c1,c0,temp, u3,u4,u5
};

#endif






/*
void SerialComm() {
  // Update realtime printing
  static long nextPrintTime = 0;
  static char variableToPrint = 0; // Select which variable to print to serial monitor every printInterval
  static int printInterval = 50; // milliseconds
  if (variableToPrint != 0) {
    long time = millis();
    if (time - nextPrintTime > 0) {
      nextPrintTime = time + printInterval;
      PrintVariable(variableToPrint);
    }
  }

  // Once a command byte is received, wait 5ms for additional data
  static uint32_t timestamp = 0;
  static char command = 0;
  if(command == 0 && Serial.available())
    command = Serial.read(), timestamp = millis();
  bool set = Serial.available();
  if(!set && (u32)(millis() - timestamp) < 5)
    return; // Continue waiting

  // Either got a value or timed out on waiting. Process the command.
  char buffer[256] = {"Set "}, *str = set?buffer+4:buffer;
  switch(command) {
  default: command = 0; return;

  // Realtime printing
  case '`': if(set) PrintVariable(Serial.read()); break; // One-shot
  case '~': variableToPrint = set ? Serial.read() : 0; break;
  case '@': if(set) printInterval = Serial.parseInt();
    sprintf(str, "printInterval ", Serial.println(printInterval)); break;
    
  // Motor settings
  case 'N': if(set) motor.updateMotionControlType((MotionControlType)Serial.parseInt());
    sprintf(str, "controller %i", motor.controller); break;
  case 'U': if(set) motor.foc_modulation = (FOCModulationType)Serial.parseInt();
    sprintf(str, "foc_modulation ", motor.foc_modulation); break;
  case 'Q': if(set) motor.updateTorqueControlType((TorqueControlType)Serial.parseInt());
    sprintf(str, "torque_controller ", motor.torque_controller); break;
  case 'K': if(set) motor.KV_rating = Serial.parseFloat();
    sprintf(str, "KV_rating ", (int)(motor.KV_rating*1000)); break;
  case 'R': if(set) motor.phase_resistance = Serial.parseFloat();
    sprintf(str, "phase_resistance ", (int)(motor.phase_resistance*1000)); break;
  case 'L': if(set) motor.phase_inductance = Serial.parseFloat();
    sprintf(str, "phase_inductance ", (int)(motor.phase_inductance*1000)); break;
  case 'Z': if(set) motor.zero_electric_angle = Serial.parseFloat();
    sprintf(str, "zero_electric_angle ", (int)(motor.zero_electric_angle*1000)); break;
  case 'T': if(set) target = Serial.parseFloat();
    sprintf(str, "target ", (int)(target*1000)); break;

  // Limits
  case 'V': if(set) motor.updateVoltageLimit(Serial.parseFloat());
    sprintf(str, "voltage_limit ", (int)(motor.voltage_limit*1000)); break;
  case 'C': if(set) motor.updateCurrentLimit(Serial.parseFloat());
    sprintf(str, "current_limit ", (int)(motor.current_limit*1000)); break;
  case 'S': if(set) motor.updateVelocityLimit(Serial.parseFloat());
    sprintf(str, "velocity_limit ", (int)(motor.velocity_limit*1000)); break;

  // Velocity PID
  case 'O': if(set) motor.PID_velocity.output_ramp = Serial.parseFloat();
    sprintf(str, "PID_velocity.output_ramp ", (int)(motor.PID_velocity.output_ramp*1000)); break;
  case 'F': if(set) motor.LPF_velocity.Tf = Serial.parseFloat();
    sprintf(str, "LPF_velocity.Tf ", (int)(motor.LPF_velocity.Tf*1000)); break;
  case 'E': if(set) motor.LPF_angle.Tf = Serial.parseFloat();
    sprintf(str, "LPF_angle.Tf ", (int)(motor.LPF_angle.Tf*1000)); break;
  case 'P': if(set) motor.PID_velocity.P = Serial.parseFloat();
    sprintf(str, "PID_velocity.P ", (int)(motor.PID_velocity.P*1000)); break;
  case 'I': if(set) motor.PID_velocity.I = Serial.parseFloat();
    sprintf(str, "PID_velocity.I ", (int)(motor.PID_velocity.I*1000)); break;
  case 'D': if(set) motor.PID_velocity.D = Serial.parseFloat();
    sprintf(str, "PID_velocity.D ", (int)(motor.PID_velocity.D*1000)); break;

  // Angle PID
  case 'W': if(set) motor.P_angle.P = Serial.parseFloat();
    sprintf(str, "P_angle.P ", (int)(motor.P_angle.P*1000)); break;
  case 'X': if(set) motor.P_angle.I = Serial.parseFloat();
    sprintf(str, "P_angle.I ", (int)(motor.P_angle.I*1000)); break;
  case 'Y': if(set) motor.P_angle.D = Serial.parseFloat();
    sprintf(str, "P_angle.D ", (int)(motor.P_angle.D*1000)); break;

  // Custom
  case 'd': if(set) motor.deadtime_compensation = Serial.parseFloat();
    sprintf(str, "deadtime_compensation "); (int)(Serial.println(motor.deadtime_compensation*1000)) break;
  case 'w': if(set) weakening.factor = Serial.parseFloat()/(POWER_SUPPLY_VOLTAGE*0.5)/motor.pole_pairs;
    sprintf(str, "Set weakening %i", (int)(weakening.factor*(POWER_SUPPLY_VOLTAGE*0.5)*motor.pole_pairs*1000)); break;
  case '*': { char c = 0; Serial.readBytes(&c, 1); switch(c) {
    case 'e': CalibrateEncoder(); break;
    case 's': SaveSettings(); break;
    case 'l': if(LoadSettings()) { calibrated.init(200,lut); calibrated.printCalibration(); } break;
    }} break;
  }
  Serial.println(buffer);
  command = 0;
}






void SerialComm() {
  // Update realtime printing
  static long nextPrintTime = 0;
  static char variableToPrint = 0; // Select which variable to print to serial monitor every printInterval
  static int printInterval = 50; // milliseconds
  if (variableToPrint != 0) {
    long time = millis();
    if (time - nextPrintTime > 0) {
      nextPrintTime = time + printInterval;
      PrintVariable(variableToPrint);
    }
  }

  // Once a command byte is received, wait 5ms for value to set, otherwise print current value
  static uint32_t timestamp = 0;
  static char command = 0;
  if(command == 0 && Serial.available())
    command = Serial.read(), timestamp = millis();
  const char SET = 1<<7;
  char set = Serial.available() ? SET : 0;
  if(set)
    Serial.print("Set ");
  else if((u32)(millis() - timestamp) < 5)
    return; // Continue waiting

  // Either got a value or timed out on waiting. Process the command.
  switch(command|set) {
  default: Serial.println("invalid variable"); command = 0; return;

  // Realtime printing
  case '`'|SET: PrintVariable(Serial.read()); break; // One-shot
  case '~'|SET: variableToPrint = Serial.read(); break;
  case '~': variableToPrint = 0; break;
  case '@'|SET: printInterval = Serial.parseInt();
  case '@': Serial.print("printInterval "); Serial.println(printInterval); break;

  // Motor settings
  case 'N'|SET: motor.updateMotionControlType((MotionControlType)Serial.parseInt());
  case 'N': Serial.print("controller %i"); Serial.println(motor.controller); break;
  case 'U'|SET: motor.foc_modulation = (FOCModulationType)Serial.parseInt();
  case 'U': Serial.print("foc_modulation "); Serial.println(motor.foc_modulation); break;
  case 'Q'|SET: motor.updateTorqueControlType((TorqueControlType)Serial.parseInt());
  case 'Q': Serial.print("torque_controller "); Serial.println(motor.torque_controller); break;
  case 'K'|SET: motor.KV_rating = Serial.parseFloat();
  case 'K': Serial.print("KV_rating "); Serial.println(motor.KV_rating); break;
  case 'R'|SET: motor.phase_resistance = Serial.parseFloat();
  case 'R': Serial.print("phase_resistance "); Serial.println(motor.phase_resistance); break;
  case 'L'|SET: motor.phase_inductance = Serial.parseFloat();
  case 'L': Serial.print("phase_inductance "); Serial.println(motor.phase_inductance); break;
  case 'Z'|SET: motor.zero_electric_angle = Serial.parseFloat();
  case 'Z': Serial.print("zero_electric_angle "); Serial.println(motor.zero_electric_angle); break;
  case 'T'|SET: target = Serial.parseFloat();
  case 'T': Serial.print("target "); Serial.println(target); break;

  // Limits
  case 'V'|SET: motor.updateVoltageLimit(Serial.parseFloat());
  case 'V': Serial.print("voltage_limit "); Serial.println(motor.voltage_limit); break;
  case 'C'|SET: motor.updateCurrentLimit(Serial.parseFloat());
  case 'C': Serial.print("current_limit "); Serial.println(motor.current_limit); break;
  case 'S'|SET: motor.updateVelocityLimit(Serial.parseFloat());
  case 'S': Serial.print("velocity_limit "); Serial.println(motor.velocity_limit); break;

  // Velocity PID
  case 'O'|SET: motor.PID_velocity.output_ramp = Serial.parseFloat();
  case 'O': Serial.print("PID_velocity.output_ramp "); Serial.println(motor.PID_velocity.output_ramp); break;
  case 'F'|SET: motor.LPF_velocity.Tf = Serial.parseFloat();
  case 'F': Serial.print("LPF_velocity.Tf "); Serial.println(motor.LPF_velocity.Tf); break;
  case 'E'|SET: motor.LPF_angle.Tf = Serial.parseFloat();
  case 'E': Serial.print("LPF_angle.Tf "); Serial.println(motor.LPF_angle.Tf); break;
  case 'P'|SET: motor.PID_velocity.P = Serial.parseFloat();
  case 'P': Serial.print("PID_velocity.P "); Serial.println(motor.PID_velocity.P); break;
  case 'I'|SET: motor.PID_velocity.I = Serial.parseFloat();
  case 'I': Serial.print("PID_velocity.I "); Serial.println(motor.PID_velocity.I); break;
  case 'D'|SET: motor.PID_velocity.D = Serial.parseFloat();
  case 'D': Serial.print("PID_velocity.D "); Serial.println(motor.PID_velocity.D); break;

  // Angle PID
  case 'W'|SET: motor.P_angle.P = Serial.parseFloat();
  case 'W': Serial.print("P_angle.P "); Serial.println(motor.P_angle.P); break;
  case 'X'|SET: motor.P_angle.I = Serial.parseFloat();
  case 'X': Serial.print("P_angle.I "); Serial.println(motor.P_angle.I); break;
  case 'Y'|SET: motor.P_angle.D = Serial.parseFloat();
  case 'Y': Serial.print("P_angle.D "); Serial.println(motor.P_angle.D); break;

  // Custom
  //case 'd'|SET: motor.deadtime_compensation = Serial.parseFloat();
  //case 'd': Serial.print("deadtime_compensation "); Serial.println(motor.deadtime_compensation); break;
  case 'w'|SET: weakening.factor = Serial.parseFloat()/(POWER_SUPPLY_VOLTAGE*0.5)/motor.pole_pairs;
  case 'w': Serial.print("Set weakening %i"); Serial.println(weakening.factor*(POWER_SUPPLY_VOLTAGE*0.5)*motor.pole_pairs); break;
  case '*'|SET: switch(Serial.read()) {
    case 'e': CalibrateEncoder(); break;
    case 's': SaveSettings(); break;
    case 'l': if(LoadSettings()) { calibrated.init(200,lut); calibrated.printCalibration(); } break;
    } break;
  }
  command = 0;
}






void SerialComm() {
  // Update realtime printing
  static long nextPrintTime = 0;
  static char variableToPrint = 0; // Select which variable to print to serial monitor every printInterval
  static int printInterval = 50; // milliseconds
  if (variableToPrint != 0) {
    long time = millis();
    if (time - nextPrintTime > 0) {
      nextPrintTime = time + printInterval;
      PrintVariable(variableToPrint);
    }
  }

  // Check if waiting on additional bytes to arrive
  if(printVariableTimestamp != 0) {
    if (Serial.available()) {
      if (printOnce)
        PrintVariable(Serial.read());
      else
        variableToPrint = Serial.read();
      printVariableTimestamp = 0;
    }
    else if (millis() - printVariableTimestamp >= 5) { // Timeout after 5ms
      if (!printOnce)
        variableToPrint = 0;
      printVariableTimestamp = 0;
    }
  }

  // Uppercase letters set variables, lowercase only prints the current value
  char command = Serial.read();
  if(command >= 'A' && command <= 'Z')
    Serial.print("Set ");

  switch(command) {
  case '`': printVariableTimestamp = millis(), printOnce = true; break; // Wait for next character
  case '~': printVariableTimestamp = millis(), printOnce = false; break; // Wait for next character
  case '@': printInterval = Serial.parseInt(); Serial.print("Set printInterval "); Serial.println(printInterval); break;
  case '*': { char c = 0; Serial.readBytes(&c, 1); switch(c) {
    case 'e': CalibrateEncoder(); break;
    case 's': SaveSettings(); break;
    case 'l': if(LoadSettings()) { calibrated.init(200,lut); calibrated.printCalibration(); } break;
    }} break;
  //case '^': motor.deadtime_compensation = Serial.parseFloat(); Serial.print("Set deadtime_compensation "); Serial.println(motor.deadtime_compensation)break;
  case '&': {
    float f = Serial.parseFloat();
    weakening.factor = f/(POWER_SUPPLY_VOLTAGE*0.5)/motor.pole_pairs;
    Serial.print("Set weakening "); Serial.println(f);
    } break;
  case 'N': motor.controller = (MotionControlType)Serial.parseInt();
  case 'n': Serial.print("controller "); Serial.println(motor.controller); break;
  case 'U': motor.foc_modulation = (FOCModulationType)Serial.parseInt();
  case 'u': Serial.print("foc_modulation "); Serial.println(motor.foc_modulation); break;
  case 'Q': motor.torque_controller = (TorqueControlType)Serial.parseInt();
  case 'q': Serial.print("torque_controller "); Serial.println(motor.torque_controller); break;
  case 'K': motor.KV_rating = Serial.parseFloat();
  case 'k': Serial.print("KV_rating "); Serial.println(motor.KV_rating); break;
  case 'R': motor.phase_resistance = Serial.parseFloat();
  case 'r': Serial.print("phase_resistance "); Serial.println(motor.phase_resistance); break;
  case 'L': motor.phase_inductance = Serial.parseFloat();
  case 'l': Serial.print("phase_inductance "); Serial.println(motor.phase_inductance); break;
  case 'Z': motor.zero_electric_angle = Serial.parseFloat();
  case 'z': Serial.print("zero_electric_angle "); Serial.println(motor.zero_electric_angle); break;
  case 'T': target = Serial.parseFloat();
  case 't': Serial.print("target "); Serial.println(target); break;

  case 'V': motor.voltage_limit = motor.P_angle.limit = motor.PID_current_q.limit = motor.PID_current_d.limit = Serial.parseFloat();
  case 'v': Serial.print("voltage_limit "); Serial.println(motor.voltage_limit); break;
  case 'C': motor.current_limit = motor.PID_velocity.limit = Serial.parseFloat();
  case 'c': Serial.print("current_limit "); Serial.println(motor.current_limit); break;

  case 'O': motor.PID_velocity.output_ramp = Serial.parseFloat();
  case 'o': Serial.print("PID_velocity.output_ramp "); Serial.println(motor.PID_velocity.output_ramp); break;
  case 'F': motor.LPF_velocity.Tf = Serial.parseFloat();
  case 'f': Serial.print("LPF_velocity.Tf "); Serial.println(motor.LPF_velocity.Tf); break;
  case 'E': motor.LPF_angle.Tf = Serial.parseFloat();
  case 'e': Serial.print("LPF_angle.Tf "); Serial.println(motor.LPF_angle.Tf); break;
  case 'P': motor.PID_velocity.P = Serial.parseFloat();
  case 'p': Serial.print("PID_velocity.P "); Serial.println(motor.PID_velocity.P); break;
  case 'I': motor.PID_velocity.I = Serial.parseFloat();
  case 'i': Serial.print("PID_velocity.I "); Serial.println(motor.PID_velocity.I); break;
  case 'D': motor.PID_velocity.D = Serial.parseFloat();
  case 'd': Serial.print("PID_velocity.D "); Serial.println(motor.PID_velocity.D); break;

  case 'W': motor.P_angle.P = Serial.parseFloat();
  case 'w': Serial.print("P_angle.P "); Serial.println(motor.P_angle.P); break;
  case 'X': motor.P_angle.I = Serial.parseFloat();
  case 'x': Serial.print("P_angle.I "); Serial.println(motor.P_angle.I); break;
  case 'Y': motor.P_angle.D = Serial.parseFloat();
  case 'y': Serial.print("P_angle.D "); Serial.println(motor.P_angle.D); break;
  }
}
*/