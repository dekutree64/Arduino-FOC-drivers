#if defined(STM32G0xx)

#include <SimpleFOC.h>
#include <current_sense\hardware_specific\stm32\stm32_mcu.h>
#include "CheapStepCurrentSense.h"

#define ADC_VOLTAGE 3.0f


// --- CheapStepCurrentSense static variables ---

// ADC channel for each Channel enum value
static const uint32_t dChannel[CheapStepCurrentSense::Channel::num] = { 4, 5, 6, 7, 15, 16 };

// 12.5 cycle conversion time + sample time, multiplied by 4x hardware oversampling.
// Sample times from RM0444: 0=1.5, 1=3.5, 2=7.5, 3=12.5, 4=19.5, 5=39.5, 6=79.5, 7=160.5
static const uint16_t time_table[] = { 14*4, 16*4, 20*4, 25*4, 32*4, 52*4, 92*4, 173*4 };

CheapStepCurrentSense *CheapStepCurrentSense::instance = NULL;
bool CheapStepCurrentSense::adc_initialized = false;
uint8_t CheapStepCurrentSense::stage = 0xf;
uint8_t CheapStepCurrentSense::enabled_flags = 0;
uint8_t CheapStepCurrentSense::enabled_num = 0;
uint32_t CheapStepCurrentSense::chselr[2] = {0};
volatile uint16_t *CheapStepCurrentSense::result[Channel::num] = {NULL};
volatile uint16_t CheapStepCurrentSense::dma_buffer[12] = {0};

extern "C" void ADC1_IRQHandler() { CheapStepCurrentSense::instance->irq(); }


// --- CheapStepCurrentSense static functions ---

void CheapStepCurrentSense::initADC() {
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  RCC->APBENR2 |= RCC_APBENR2_ADCEN;
  RCC->CCIPR |= RCC_CCIPR_ADCSEL_1; // ADC use SYSCLK
  ADC1->CR |= ADC_CR_ADVREGEN;
  delayMicroseconds(20); // Regulator startup time from STM32G031 datasheet
  ADC1->CR |= ADC_CR_ADCAL; while(ADC1->CR & ADC_CR_ADCAL); // Must be done before ADC_CR_ADEN
  ADC1->CR |= ADC_CR_ADEN; while(!(ADC1->ISR & ADC_ISR_ADRDY)){} // Wait for ADC startup
  ADC->CCR = ADC_CCR_TSEN; // Enable temperature sensor
  ADC1->IER |= ADC_IER_EOSIE; // Reconfigure in irq() after each sequence finishes
  ADC1->SMPR = (3<<ADC_SMPR_SMP1_Pos) | (7<<ADC_SMPR_SMP2_Pos) | ADC_SMPR_SMPSEL12; // 160.5/32MHz=5µs for temperature sense, 12.5 cycles for others

  DMAMUX1_Channel0->CCR = 5; // ADC, from Table 52 on page 300 of reference manual rm0444
  DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
  DMA1_Channel1->CMAR = (uint32_t)dma_buffer;
  DMA1_Channel1->CNDTR = 12;
  // 16-bit memory, 16-bit peripheral, increment dest address, circular
  DMA1_Channel1->CCR = DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;

  HAL_NVIC_SetPriority(ADC1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC1_IRQn);

  adc_initialized = true;
  // Conversions aren't actually started until the non-static init() is called
}
int a1=0,a2=0;
void CheapStepCurrentSense::irq() {
  if(ADC1->CHSELR>>12) { // Finished a pair of current sense channels
a1++;
    ADC1->CR |= ADC_CR_ADSTP;
    while(ADC1->CR & ADC_CR_ADSTP){}
    ADC1->CHSELR = chselr[stage>>3];
    ADC1->CFGR1 = ADC_CFGR1_DMAEN | ADC_CFGR1_DMACFG;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0 | ADC_CFGR2_OVSE | ADC_CFGR2_OVSR_1; // 16x oversampling
    while(!(ADC1->ISR & ADC_ISR_CCRDY)){}
    ADC1->ISR |= ADC_ISR_CCRDY | ADC_ISR_EOS;
    ADC1->CR |= ADC_CR_ADSTART;
  } else { // Finished a set of user channels (ADC should already be stopped)
a2++;
    ADC1->CR |= ADC_CR_ADSTP;
    while(ADC1->CR & ADC_CR_ADSTP){}
    stage ^= 0xf;
    ADC1->CHSELR = 0x1003^stage; // Sample current and temperature
    ADC1->CFGR1 = ADC_CFGR1_DMAEN | ADC_CFGR1_DMACFG | (3<<ADC_CFGR1_EXTSEL_Pos) | ADC_CFGR1_EXTEN_0;
    ADC1->CFGR2 = ADC_CFGR2_CKMODE_0;
    while(!(ADC1->ISR & ADC_ISR_CCRDY)){}
    ADC1->ISR |= ADC_ISR_CCRDY | ADC_ISR_EOS;
    ADC1->CR |= ADC_CR_ADSTART;
  }
}

bool CheapStepCurrentSense::setChannelEnabled(Channel channel, bool enable) {
  int flag = 1<<channel;
  if (((enabled_flags & flag) && enable) || (!(enabled_flags & flag) && !enable))
    return false; // Already in the requested state

  // Flip flag
  enabled_flags ^= flag;
  enable ? enabled_num++ : enabled_num--;

  // Rebuild result index list
  // chselr registers begin with 0 to 3 dummy reads of cs channels so all dma_buffer entries are filled
  static const uint8_t tab0[] = {7,3,1,0,0,0,0}, tab1[] = {7,7,7,3,1,0,0};
  chselr[0] = tab0[enabled_num], chselr[1] = tab1[enabled_num];
  int idx = enabled_num < 3 ? 6 - enabled_num : 3; // Start after dummy reads
  for(int i = 0; i < Channel::num; i++) {
    if(enabled_flags & (1<<i)) {
      result[i] = &dma_buffer[idx];
      chselr[idx < 6 ? 0 : 1] |= 1<<dChannel[i];
      if(++idx == 6)
        idx = enabled_num < 6 ? 12 - enabled_num : 9; // Jump past second set dummy reads
    }
  }
  if(enabled_num < 3) // If possible, average two samples of each channel for lower noise
    chselr[1] = chselr[0];
  return true;
}

int CheapStepCurrentSense::getResult(Channel channel) {
  if (!(enabled_flags & (1<<channel))) {
    setChannelEnabled(channel, true);
    delayMicroseconds(120); // 3 PWM cycles, enough to be sure dma_buffer has fully cycled
  }
  volatile uint16_t *buf = &result[channel];
  return enabled_num<3 ? (buf[0]+buf[6])>>1 : buf[0];
}

int CheapStepCurrentSense::getTemperature() {
  static const uint16_t CAL1_TEMP = 30, CAL2_TEMP = 130, TS_CAL1 = *(uint16_t*)0x1FFF75A8, TS_CAL2 = *(uint16_t*)0x1FFF75CA;
  static const int temp_factor = (((int)(CAL2_TEMP - CAL1_TEMP)) << 16) / (TS_CAL2 - TS_CAL1);
  return (((int)dma_buffer[2] - TS_CAL1) * temp_factor >> 16) + CAL1_TEMP;
}

CheapStepCurrentSense::Channel CheapStepCurrentSense::pinToChannel(int pin) {
  switch(pin) {
  default:
  case SPI1_NSS:  return Channel::nss;
  case SPI1_SCK:  return Channel::sck;
  case SPI1_MISO: return Channel::miso;
  case SPI1_MOSI: return Channel::mosi;
  case SPI2_NSS:  return Channel::nss2;
  case HOME_PIN:  return Channel::home;
  }
}


// --- CheapStepCurrentSense member functions ---

CheapStepCurrentSense::CheapStepCurrentSense(float _mVpA, int _pinA, int _pinB, int _pinC, int _pinD) {
  pinA = _pinA, pinB = _pinB, pinC = _pinC, pinD = _pinD;
  volts_to_amps_ratio = 1000.0f / _mVpA;
  gain_a = gain_b = gain_c = gain_d = volts_to_amps_ratio*(ADC_VOLTAGE/4096.0f);
}

int CheapStepCurrentSense::init() {
  if (driver==nullptr) {
    SIMPLEFOC_DEBUG("CUR: Driver not linked!");
    return 0;
  }
  if (motor==nullptr) {
    SIMPLEFOC_DEBUG("CUR: Motor not linked!");
    return 0;
  }

  // This is similar to _driverSyncLowSide.
  // Initially the ADC would trigger on highside center, so jump past one timer update event to get it triggering on lowside.
  TIM3->CR1 &= ~TIM_CR1_CEN; // Pause timer
  TIM3->CNT = (TIM3->CR1 & TIM_CR1_DIR) ? 0 : TIM3->ARR; // Set counter to end value of whichever direction it's going, to skip udpate event
  MODIFY_REG(TIM3->CR2, TIM_CR2_MMS, LL_TIM_TRGO_UPDATE); // Trigger on update event
  TIM3->CR1 |= TIM_CR1_CEN; // Restart timer

  instance = this; // Set global pointer to call this->irq() from ADC_IRQHandler
  initialized = true;
  irq(); // Start ADC cycle
  return 1; // Success
}

PhaseCurrent_s CheapStepCurrentSense::getPhaseCurrents() {
  int current_a = dma_buffer[7], current_b = dma_buffer[6],
    current_c = dma_buffer[1], current_d = dma_buffer[0];
  switch(driver_type) {
  case DriverType::Stepper: {
    ABCurrent_s current;
    // Pin order is very confusing here.
    // Timer channels 1,2,3,4 and sense channels a,b,c,d correspond to stepstick pins 2B,2A,1A,1B.
    // c,d is first coil (alpha current), b,a is second coil (beta current).
    // StepperDriver4PWM outputs positive voltage on 1B if Ualpha is positive, and positive on 2B if Ubeta is positive.
    // At low speed (no phase lag), positive Ualpha gives valid current on sense channel c.
    if(current_c > current_d) current.alpha = current_c*gain_c;
    else current.alpha = -current_d*gain_d;
    if(current_b > current_a) current.beta = current_b*gain_b;
    else current.beta = -current_a*gain_a;
    return (PhaseCurrent_s){current.alpha,current.beta,0};
  }
  case DriverType::DC: {
    PhaseCurrent_s current = {0,0,0};
    // Sense channels a,b,c,d correspond to stepstick pins 2B,2A,1A,1B.
    // c,d is motor
    // DCDriver sets 1A positive if motor voltage is positive
    current.a = (current_c > current_d) ? current_c*gain_c : -current_d*gain_d;
    return current;
  }
  case DriverType::BLDC: {
    PhaseCurrent_s current = {current_a*gain_a, current_b*gain_b, current_c*gain_c};
    // If two phases are valid, full current is known
    if     (current.a&&current.b) current.c = -current.a-current.b;
    else if(current.a&&current.c) current.b = -current.a-current.c;
    else if(current.b&&current.c) current.a = -current.b-current.c;
    else { // Reconstruct all three currents from one known, on the assumption that they are all sinusoidal and spaced 120 degrees
      if(motor->shaft_velocity < low_speed_threshold) last_known_lag = 0;
      float magnitude, angle = _normalizeAngle(motor->electrical_angle + last_known_lag);
      const float sa = _sin(angle), sb = _sin(angle-_2PI/3), sc = _sin(angle-_2PI*2/3); // Each phase's sine wave at current angle
      if     (current.a) magnitude = current.a/sa;
      else if(current.b) magnitude = current.b/sb;
      else if(current.c) magnitude = current.c/sc;
      return (PhaseCurrent_s){sa*magnitude, sb*magnitude, sc*magnitude};
    }
    // Update current vector angle
    ABCurrent_s ab = getABCurrents(current);
    last_known_lag = fmod(_atan2(-ab.alpha, ab.beta) - motor->electrical_angle, _2PI);
    if(last_known_lag >= _PI) last_known_lag -= _2PI;
    else if(last_known_lag <= -_PI) last_known_lag += _2PI;
    return current; }
  default: return (PhaseCurrent_s){0,0,0};
  }
}

#endif