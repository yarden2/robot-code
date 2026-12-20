#include <avr/interrupt.h>
#include <Wire.h>
// =====================================================
// PINS
// =====================================================

const int PWMA = 5;
const int PWMB = 11;

const double rad = 0.01745329;
const double K2 = 0.01364177671*1.2375555*0.7142;
const float L = 14.25;
volatile unsigned long lastM1EdgeMicros = 0;
volatile unsigned long lastM2EdgeMicros = 0;
volatile unsigned long lastM1Period = 0;

bool print = 1;
//gyro stuff



const int MPU = 0x68;  // MPU6050 I2C address

int16_t AcX, AcY, AcZ;
int16_t GyX, GyY, GyZ;

volatile long rejectedEdges1 = 0;
volatile long rejectedEdges2 = 0;
volatile bool m1NewPeriod = false;
const int filter = 5000;
const unsigned long SPEED_WINDOW_MS = 200;
const int AIN1 = 8;
const int AIN2 = 12;
const float maxSpeed = 80;
char rxBuffer[32];
byte rxIndex = 0;
int lastM1Ticks = 0;
int lastM2Ticks = 0;
const int BIN1 = 9;
const int BIN2 = 7;
double angularVel = 0;
double velocity =0;
double angle = 0;

const int STBY = 4;

const int M1_TICK_PIN = 3;
const int M2_TICK_PIN = 2;



// =====================================================
// ENCODER
// =====================================================

const float TICKS_PER_REV = 40.0;
const float WHEEL_DIAMETER = 6.5;

const float DISTANCE_PER_TICK =
    (3.14159265 * WHEEL_DIAMETER)
    / TICKS_PER_REV;

volatile long m1Ticks = 0;
volatile long m2Ticks = 0;

volatile bool prevM1State = HIGH;
volatile bool prevM2State = HIGH;

// =====================================================
// SPEED
// =====================================================

float m1Speed = 0;
float m2Speed = 0;

long prevM1Ticks = 0;
long prevM2Ticks = 0;

unsigned long lastSpeedUpdate = 0;

// =====================================================
// PID
// =====================================================

float wantedSpeedR = 0;
float wantedSpeedL= 0;
double m1Power = 0;
double m2Power = 0;

double m1Integral = 0;
double m2Integral = 0;

double m1PrevError = 0;
double m2PrevError = 0;

const double Kp = 1.5;
const double Ki = 0;
const double Kd = 0;

unsigned long lastControlTime = 0;

const float SPEED_RESOLUTION =
    DISTANCE_PER_TICK * (1000.0 / SPEED_WINDOW_MS);
// =====================================================
// SETUP
// =====================================================

void setup()
{
    byte reason = MCUSR;
    Serial.begin(9600);

    pinMode(STBY, OUTPUT);

    pinMode(PWMA, OUTPUT);
    pinMode(PWMB, OUTPUT);

    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);

    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);

    pinMode(M1_TICK_PIN, INPUT_PULLUP);
    pinMode(M2_TICK_PIN, INPUT_PULLUP);

    digitalWrite(STBY, HIGH);

    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);

    prevM1State = digitalRead(M1_TICK_PIN);
    prevM2State = digitalRead(M2_TICK_PIN);

   PCICR |= (1 << PCIE2);

PCMSK2 |= (1 << PCINT19); // D3
PCMSK2 |= (1 << PCINT18); // D2

    sei();

    lastControlTime = millis();
    lastSpeedUpdate = millis();
     
    
   

Serial.print("RESET CAUSE=");
Serial.println(reason);


Wire.begin();

  // Wake up MPU6050
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);  // Power management register
  Wire.write(0);     // Wake up sensor
  Wire.endTransmission(true);

  Serial.println("MPU6050 Ready");
    Serial.println("READY");

   // DriveAngle(20,30);
}

// =====================================================
// LOOP
// =====================================================

void loop()
{
    wantedSpeedR = round(wantedSpeedR / SPEED_RESOLUTION) * SPEED_RESOLUTION;
    wantedSpeedL = round(wantedSpeedL / SPEED_RESOLUTION) * SPEED_RESOLUTION;
    if(millis() % SPEED_WINDOW_MS==0){
        ReadMPU();
    }
    if(wantedSpeedR ==0 && wantedSpeedL == 0){
        Stop();
    }
    GetSpeed();

    if (millis() - lastControlTime >= SPEED_WINDOW_MS)
    {
        UpdateMotors();
    }

    static unsigned long lastPrint = 0;

    if (millis() - lastPrint >= SPEED_WINDOW_MS && print)
    {
        lastPrint = millis();

        Serial.print("m1Ticks:");
        Serial.print(m1Ticks-lastM1Ticks);

        Serial.print(",");

        Serial.print("m2Ticks:");
        Serial.print(m2Ticks-lastM2Ticks);

        Serial.print(",");
        
        Serial.print("m1Ticks total:");
        Serial.print(m1Ticks);

        Serial.print(",");

        Serial.print("m2Ticks total:");
        Serial.print(m2Ticks);
        lastM1Ticks = m1Ticks;
        lastM2Ticks = m2Ticks;

        Serial.print(",");

        Serial.print("speed1:");
        Serial.print(m1Speed);

        Serial.print(",");

         Serial.print("speed2:");
        Serial.print(m2Speed);

        Serial.print(",");

        Serial.print("pwm1:");
        Serial.print(m1Power);

        Serial.print(",");

         Serial.print("angular velocity: ");
        Serial.print(angularVel);
        //angle+=angularVel*(SPEED_WINDOW_MS/1000.0);

        Serial.print(",");

        Serial.print("angle: ");
        Serial.print(angle);

        Serial.print(",");

        Serial.print("pwm2:");
        Serial.print(m2Power);

        Serial.print(", rej1:");
Serial.print(rejectedEdges1);

Serial.print(", rej2:");
Serial.print(rejectedEdges2);


        Serial.print(",");

         Serial.print("targetL:");
        Serial.print(wantedSpeedL);
        Serial.print(",");

        Serial.print("targetR:");
        Serial.println(wantedSpeedR);

        rejectedEdges1 = 0;
        rejectedEdges2 = 0;
        

        
    }

  

while (Serial.available())
{
    char c = Serial.read();

    if (c == '\n' || c == '\r')
    {
        if (rxIndex > 0)
        {
            rxBuffer[rxIndex] = '\0';

            // Check for "(speed,angle)" format
            float speed, angle;
           // Serial.println(rxBuffer);
            char* comma = strchr(rxBuffer, ',');

if (rxBuffer[0] == '(' && comma)
{
    *comma = '\0';

    float speed = atof(rxBuffer + 1);
    float angle = atof(comma + 1);

    DriveAngle(speed*maxSpeed, angle);

   // Serial.print("DriveAngle(");
   // Serial.print(speed);
    //Serial.print(",");
    //Serial.print(angle);
    //Serial.println(")");
    
}
            else
            {
                // Treat input as a single speed value
                float speed = (atof(rxBuffer)/10.0)*60;
                if(speed >0){
                   wantedSpeedR = 30.63;
                   wantedSpeedL = 35.74;
                }
                else{

                
                wantedSpeedR = speed;
                wantedSpeedL = speed;
                }

                //Serial.print("Target=");
                //Serial.println(speed);
            }

            rxIndex = 0;
        }
    }
    else if (rxIndex < sizeof(rxBuffer) - 1)
{
    rxBuffer[rxIndex++] = c;
}
else
{
    rxIndex = 0;
}
}



static unsigned long lastPrintPeriod = 0;

if (m1NewPeriod)
{
    noInterrupts();

    unsigned long period = lastM1Period;

    m1NewPeriod = false;

    interrupts();

    //Serial.print("edge_us=");
    //Serial.println(period);
}
}

// =====================================================
// SPEED
// =====================================================

void GetSpeed()
{
    if (millis() - lastSpeedUpdate < SPEED_WINDOW_MS)
        return;

    long currentM1;
    long currentM2;

    noInterrupts();

    currentM1 = m1Ticks;
    currentM2 = m2Ticks;

    interrupts();

    long deltaM1 = currentM1 - prevM1Ticks;
    long deltaM2 = currentM2 - prevM2Ticks;

    prevM1Ticks = currentM1;
    prevM2Ticks = currentM2;

    const float scale = 1000.0 / SPEED_WINDOW_MS;

    m1Speed = deltaM1 * DISTANCE_PER_TICK * scale;
    m2Speed = deltaM2 * DISTANCE_PER_TICK * scale;

    float linearSpeed = (m1Speed + m2Speed) / 2.0;

    // Convert wheel speeds to RPM
    float rightRPM = (m1Speed / (PI * WHEEL_DIAMETER)) * 60.0;
    float leftRPM = (m2Speed / (PI * WHEEL_DIAMETER)) * 60.0;

    // Empirical angular velocity model
    float angularVelocity = K2 * (rightRPM - leftRPM);

    // Convert radians/sec to degrees/sec
    angularVel = angularVelocity * 57.2957795;

    // Integrate angular velocity to calculate angle
    float dt = SPEED_WINDOW_MS / 1000.0;

    angle += angularVel * dt;

    lastSpeedUpdate = millis();
}

// =====================================================
// PID
// =====================================================

void UpdateMotors()
{
    unsigned long now =
        millis();

    double dt =
        (now - lastControlTime)
        / 1000.0;

    SetMotorLDirection(wantedSpeedR>0);
    SetMotorRDirection(wantedSpeedL>0);

    //SetMotorLDirection(1);
    //SetMotorRDirection(1);
    double wantedSpeedL2 = abs(wantedSpeedL);
    double wantedSpeedR2 = abs(wantedSpeedR);
    if (dt <= 0)
        return;

    lastControlTime =
        now;

    double error1 =
        wantedSpeedR2 - m1Speed;

    double error2 =
        wantedSpeedL2 - m2Speed;

    m1Integral += error1 * dt;
    m2Integral += error2 * dt;

    double derivative1 =
        (error1 - m1PrevError) / dt;

    double derivative2 =
        (error2 - m2PrevError) / dt;

    m1PrevError = error1;
    m2PrevError = error2;

    double output1 =
        Kp * error1 +
        Ki * m1Integral +
        Kd * derivative1;

    double output2 =
        Kp * error2 +
        Ki * m2Integral +
        Kd * derivative2;

    // Your preferred architecture:
    m1Power += output1;
    m2Power += output2;

    m1Power =
        constrain(m1Power, 0, 255);

    m2Power =
        constrain(m2Power, 0, 255);

    analogWrite(
        PWMA,
       (int) m1Power);

    analogWrite(
        PWMB,
        (int)m2Power);
}

// =====================================================
// STOP
// =====================================================

void Stop()
{
    
    m1Power = 0;
    m2Power = 0;

    m1Integral = 0;
    m2Integral = 0;

    m1PrevError = 0;
    m2PrevError = 0;

    analogWrite(PWMA, 0);
    analogWrite(PWMB, 0);
}
void SetMotorLDirection(bool dir){
     digitalWrite(AIN1, dir);
    digitalWrite(AIN2, !dir);

   
}
void SetMotorRDirection(bool dir){
     digitalWrite(BIN1, dir);
    digitalWrite(BIN2, !dir);  
}


// =====================================================
// ENCODER ISR
// =====================================================
void DriveAngle(double speed,double angle){
    
    wantedSpeedR=speed+0.5*angle*rad*L;
    wantedSpeedL = speed-0.5*angle*rad*L;
}


ISR(PCINT2_vect)
{
   bool m1State = (PIND & (1 << PD3)); // D3
    bool m2State = (PIND & (1 << PD2)); // D2

    
  if (m1State != prevM1State )
{
    unsigned long now = micros();

    if ((now - lastM1EdgeMicros) > filter )//&& m1State == HIGH)
    {
        m1Ticks++;
        lastM1EdgeMicros = now;
    }
    else{
        rejectedEdges1++;
    }

    prevM1State = m1State;
}

   if (m2State != prevM2State)
{
    unsigned long now = micros();

    if ((now - lastM2EdgeMicros) > filter)//&&m2State == HIGH)
    {
        m2Ticks++;
        lastM2EdgeMicros = now;
    }
    else
    {
        rejectedEdges2++;
    }

    prevM2State = m2State;
}

}


void ReadMPU(){
    Wire.beginTransmission(MPU);
  Wire.write(0x3B);  // Start reading at ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);

  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();
  AcZ = Wire.read() << 8 | Wire.read();


  float ax = AcX / 16384.0;
  float ay = AcY / 16384.0;
  float az = AcZ / 16384.0;

  float gx = GyX / 131.0;
  float gy = GyY / 131.0;
  float gz = GyZ / 131.0;

  Wire.read(); // temperature high byte
  Wire.read(); // temperature low byte

  GyX = Wire.read() << 8 | Wire.read();
  GyY = Wire.read() << 8 | Wire.read();
  GyZ = Wire.read() << 8 | Wire.read();

  Serial.print("Accel (g): ");
Serial.print(ax);
Serial.print(", ");
Serial.print(ay);
Serial.print(", ");
Serial.println(az);

Serial.print("Gyro (deg/s): ");
Serial.print(gx);
Serial.print(", ");
Serial.print(gy);
Serial.print(", ");
Serial.println(gz);
Serial.println();
  //delay(1000);
}