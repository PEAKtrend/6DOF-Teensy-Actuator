// Teensy_DualActuators_Board1_AB.ino
// Teensy 4.x | 2 actuators | IBT-2 | Encoders+NC endstops
// Homing: MIN -> (MAX if needed) -> MID (base point)
// EEPROM persists learned max travel counts so future boots skip the MAX walk
// Serial (SMC3-like): [Axx] [Bxx], plus [ena], [ver]

/*** BOARD LETTERS ***/
#define AXIS1_LETTER 'A'
#define AXIS2_LETTER 'B'

/*** SERIAL & LOOP ***/
#define SERIAL_BAUD        500000
#define LOOP_US            250     // ~4 kHz update cadence
#define PWM_FREQ_HZ        20000   // ~20 kHz quiet PWM
#define PWM_RES_BITS       12      // 0..4095 duty

/*** HOMING & SAFETY ***/
#define HOMING_PWM         400     // ~10% duty
#define HOMING_SLOW_PWM    250
#define HOMING_TIMEOUT_MS  8000
#define SETPOINT_MAX_STEP  6       // ADC counts per tick (0..1023)
#define FOLLOW_ERR_THRESH  80
#define FOLLOW_ERR_LIMIT   200

/*** PID (x100 scaling like SMC3) ***/
int32_t Kp1_x100=300, Ki1_x100=30, Kd1_x100=60;
int32_t Kp2_x100=300, Ki2_x100=30, Kd2_x100=60;

/*** PWM limits (12-bit domain) ***/
int PWMoffset1 = 100, PWMmax1 = 2200;
int PWMoffset2 = 100, PWMmax2 = 2200;

/*** PINS (adjust if you like) ***/
const int RPWM1=5,  LPWM1=9;    // PWM-capable
const int RPWM2=6,  LPWM2=10;   // PWM-capable
const int ENC1_A=2, ENC1_B=3;
const int ENC2_A=20, ENC2_B=21;
const int MIN1=22, MAX1=23;     // NC endstops (LOW = hit)
const int MIN2=24, MAX2=25;

#include <Encoder.h>
#include <EEPROM.h>

Encoder enc1(ENC1_A, ENC1_B);
Encoder enc2(ENC2_A, ENC2_B);

/*** EEPROM persistence ***/
const uint32_t EE_MAGIC = 0x534D4331; // "SMC1"
struct EEData {
  uint32_t magic;
  long enc1_max;   // learned max for actuator 1
  long enc2_max;   // learned max for actuator 2
};
EEData ee;

bool haveMax1 = false;
bool haveMax2 = false;

// Optional: hold this pin LOW at boot to force relearn (ignore EEPROM)
#define HOLD_RELEARN_PIN  -1  // set to a real pin (e.g., 15) if you want this feature

volatile long enc1_zero=0, enc2_zero=0;
long enc1_min=0, enc1_max=10000;
long enc2_min=0, enc2_max=10000;

int Target1=512, Target2=512;
int Target1_f=512, Target2_f=512;
int Feedback1=512, Feedback2=512;

bool Disable1=true, Disable2=true;
bool HOMED=false;
uint16_t fe1=0, fe2=0;
elapsedMicros tLoop;

/*** Utils ***/
inline int clampi(int v,int lo,int hi){ return v<lo?lo:(v>hi?hi:v); }
inline bool hitLow(int pin){ return digitalRead(pin)==LOW; }
inline int slew(int cur,int tgt,int step){
  if(tgt>cur+step) return cur+step;
  if(tgt<cur-step) return cur-step;
  return tgt;
}
inline int encToAdc(long c, long cmin, long cmax){
  if(c<=cmin) return 0; if(c>=cmax) return 1023;
  return (int)(( (c - cmin) * 1023L ) / (cmax - cmin));
}
void stopAll(){ analogWrite(RPWM1,0); analogWrite(LPWM1,0); analogWrite(RPWM2,0); analogWrite(LPWM2,0); }

void driveIBT2(int rpwm, int lpwm, int dutySigned, int PWMoffset, int PWMmax){
  int d = clampi(dutySigned, -PWMmax, PWMmax);
  if(d==0){ analogWrite(rpwm,0); analogWrite(lpwm,0); return; }
  int mag = abs(d) + PWMoffset;
  mag = clampi(mag, 0, PWMmax);
  if(d>0){ analogWrite(rpwm, mag); analogWrite(lpwm, 0); }
  else   { analogWrite(rpwm, 0);   analogWrite(lpwm, mag); }
}
void setOpenLoop(int m, int pwmSigned){
  if(m==1) driveIBT2(RPWM1, LPWM1, pwmSigned, PWMoffset1, PWMmax1);
  else     driveIBT2(RPWM2, LPWM2, pwmSigned, PWMoffset2, PWMmax2);
}

int runPID(int targetADC, int fbADC, int32_t Kp100, int32_t Ki100, int32_t Kd100,
           int &i_accum, int &last_fb){
  int err = targetADC - fbADC;
  i_accum += err;
  i_accum = clampi(i_accum, -2048, 2048);
  int32_t p = (int32_t)err * Kp100;
  int32_t i = (int32_t)i_accum * Ki100;
  int dmeas = fbADC - last_fb; last_fb = fbADC;
  int32_t d = (int32_t)dmeas * Kd100;
  int32_t u_x100 = p + i - d;
  int u = (int)(u_x100 >> 7); // ~ /128
  return clampi(u, -4095, 4095);
}

/*** Homing — with optional skip of MAX using EEPROM ***/
bool homeOne(int m, int minPin, int maxPin, Encoder &enc,
             long &zero, long &minC, long &maxC, bool haveMaxAlready)
{
  uint32_t t0 = millis();

  // 1) Approach MIN
  while(!hitLow(minPin)){
    if(millis()-t0>HOMING_TIMEOUT_MS){ stopAll(); return false; }
    setOpenLoop(m, -HOMING_PWM);
  }
  // Back off, then slow re-approach for repeatability
  setOpenLoop(m, +HOMING_PWM); delay(150);
  setOpenLoop(m, 0);
  while(!hitLow(minPin)){ setOpenLoop(m, -HOMING_SLOW_PWM); }
  setOpenLoop(m, 0);

  // Zero encoder at MIN
  enc.write(0); zero=0; minC=0;

  // 2) Learn MAX if we don't already have a valid one
  if (!haveMaxAlready) {
    t0 = millis();
    while(!hitLow(maxPin)){
      if(millis()-t0>HOMING_TIMEOUT_MS){ stopAll(); return false; }
      setOpenLoop(m, +HOMING_PWM);
    }
    setOpenLoop(m, 0);
    long travel = enc.read();
    if (travel < 200) travel = 200; // sanity floor
    maxC = travel;
  }

  // 3) Move to MID (half travel) as base
  long mid = maxC / 2;
  const long tol = 30; // counts tolerance
  t0 = millis();
  while (labs(enc.read() - mid) > tol){
    if(millis()-t0>HOMING_TIMEOUT_MS){ stopAll(); return false; }
    long err = mid - enc.read();
    int pwm = (int)constrain((err / 6), -HOMING_PWM, HOMING_PWM); // proportional-ish
    if (abs(pwm) < (int)HOMING_SLOW_PWM) pwm = (pwm<0) ? -HOMING_SLOW_PWM : HOMING_SLOW_PWM;
    setOpenLoop(m, pwm);
  }
  setOpenLoop(m, 0);

  return true;
}

void doHoming(){
  Disable1=true; Disable2=true; stopAll();

  bool ok1 = homeOne(1, MIN1, MAX1, enc1, enc1_zero, enc1_min, enc1_max, haveMax1);
  bool ok2 = homeOne(2, MIN2, MAX2, enc2, enc2_zero, enc2_min, enc2_max, haveMax2);
  HOMED = ok1 && ok2;

  // Persist if we just learned any max values
  if (!haveMax1 || !haveMax2) {
    ee.magic   = EE_MAGIC;
    ee.enc1_max = enc1_max;
    ee.enc2_max = enc2_max;
    EEPROM.put(0, ee);
    haveMax1 = haveMax2 = true;
  }

  // Center setpoints at mid
  Target1=Target2=512; Target1_f=Target2_f=512;

  // Soft-start: ramp PWMmax up
  for(int s=200; s<=PWMmax1; s+=80){ PWMmax1=s; PWMmax2=s; delay(20); }

  Disable1=false; Disable2=false;
}

/*** Serial parser: [Axx] [Bxx] [ena] [ver] ***/
const char START='[', END=']';
uint8_t rx[4]; int idx=-1;

void parsePacket(){
  char cmd=rx[0];
  int val = (rx[1]<<8) | rx[2]; // 0..1023
  if(cmd==AXIS1_LETTER)      Target1 = clampi(val, 0, 1023);
  else if(cmd==AXIS2_LETTER) Target2 = clampi(val, 0, 1023);
  else if(cmd=='e' && rx[1]=='n' && rx[2]=='a'){ Disable1=false; Disable2=false; }
  else if(cmd=='v' && rx[1]=='e' && rx[2]=='r'){
    Serial.write(START); Serial.write('v');
    Serial.write((uint8_t)0); Serial.write((uint8_t)70); // 0.70
    Serial.write(END);
  }
}
void pollSerial(){
  while(Serial.available()){
    uint8_t b=Serial.read();
    if(idx<0){ if(b==START) idx=0; }
    else{
      rx[idx++]=b;
      if(idx==4){ if(rx[3]==END) parsePacket(); idx=-1; }
    }
  }
}

void setup(){
  Serial.begin(SERIAL_BAUD);

  pinMode(RPWM1,OUTPUT); pinMode(LPWM1,OUTPUT);
  pinMode(RPWM2,OUTPUT); pinMode(LPWM2,OUTPUT);
  analogWriteResolution(PWM_RES_BITS);
  analogWriteFrequency(RPWM1, PWM_FREQ_HZ);
  analogWriteFrequency(LPWM1, PWM_FREQ_HZ);
  analogWriteFrequency(RPWM2, PWM_FREQ_HZ);
  analogWriteFrequency(LPWM2, PWM_FREQ_HZ);

  pinMode(MIN1,INPUT_PULLUP); pinMode(MAX1,INPUT_PULLUP);
  pinMode(MIN2,INPUT_PULLUP); pinMode(MAX2,INPUT_PULLUP);

#if (HOLD_RELEARN_PIN >= 0)
  pinMode(HOLD_RELEARN_PIN, INPUT_PULLUP);
#endif

  // Load EEPROM (if present)
  EEPROM.get(0, ee);
  if (ee.magic == EE_MAGIC && ee.enc1_max > 200 && ee.enc1_max < 2000000) { enc1_max = ee.enc1_max; haveMax1 = true; }
  if (ee.magic == EE_MAGIC && ee.enc2_max > 200 && ee.enc2_max < 2000000) { enc2_max = ee.enc2_max; haveMax2 = true; }

#if (HOLD_RELEARN_PIN >= 0)
  if (digitalRead(HOLD_RELEARN_PIN) == LOW) { haveMax1 = haveMax2 = false; }
#endif

  stopAll();
  doHoming();  // MIN -> (MAX if needed) -> MID
  tLoop = 0;
}

int i1=0, i2=0, lastfb1=512, lastfb2=512;

void loop(){
  if(tLoop < LOOP_US){ pollSerial(); return; }
  tLoop -= LOOP_US;

  // encoders → ADC domain
  long c1 = enc1.read();
  long c2 = enc2.read();
  Feedback1 = encToAdc(c1, enc1_min, enc1_max);
  Feedback2 = encToAdc(c2, enc2_min, enc2_max);

  // endstop hard cut
  if(hitLow(MIN1) || hitLow(MAX1)) Disable1=true;
  if(hitLow(MIN2) || hitLow(MAX2)) Disable2=true;

  // target slew + clamp
  Target1_f = clampi(slew(Target1_f, Target1, SETPOINT_MAX_STEP), 0, 1023);
  Target2_f = clampi(slew(Target2_f, Target2, SETPOINT_MAX_STEP), 0, 1023);

  // PID
  int u1 = runPID(Target1_f, Feedback1, Kp1_x100, Ki1_x100, Kd1_x100, i1, lastfb1);
  int u2 = runPID(Target2_f, Feedback2, Kp2_x100, Ki2_x100, Kd2_x100, i2, lastfb2);

  // following error watchdog
  fe1 = (abs(Target1_f-Feedback1) > FOLLOW_ERR_THRESH) ? (fe1+1) : 0;
  fe2 = (abs(Target2_f-Feedback2) > FOLLOW_ERR_THRESH) ? (fe2+1) : 0;
  if(fe1>FOLLOW_ERR_LIMIT) Disable1=true;
  if(fe2>FOLLOW_ERR_LIMIT) Disable2=true;

  // apply or brake
  if(!Disable1) driveIBT2(RPWM1, LPWM1, u1, PWMoffset1, PWMmax1); else { analogWrite(RPWM1,0); analogWrite(LPWM1,0); }
  if(!Disable2) driveIBT2(RPWM2, LPWM2, u2, PWMoffset2, PWMmax2); else { analogWrite(RPWM2,0); analogWrite(LPWM2,0); }
}
