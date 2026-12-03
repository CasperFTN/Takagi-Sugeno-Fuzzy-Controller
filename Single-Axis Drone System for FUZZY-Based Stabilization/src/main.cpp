#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Servo.h>

Servo motorLeft, motorRight;
Adafruit_MPU6050 mpu;

float setpoint = 0;
float throttle = 1300;  // Bazni gas na kom motori sigurno vrte

unsigned long lastTime = 0;

const int numReadings = 30;      // Broj uzoraka za prosek za filtriranje
float readingsX[numReadings];    // Niz za X osu
float readingsZ[numReadings];    // Niz za Z osu
int readIndex = 0;               // Trenutni indeks u nizu
float totalX = 0, totalZ = 0;    // Suma uzoraka

float lastAngle = 0; // Globalna varijabla na vrhu koda
float currentAngle = 0; // Globalna varijabla

// SIGURNOSNA ZASTAVICA - volatile jer se menja unutar prekida
volatile bool emergencyStop = false; 

// ============================================================================
// POMOĆNE FUNKCIJE I REGULATOR FAZI LOGIKE
// ============================================================================

// Leva ramena funkcija pripadnosti (koristi se za veliko negativno / Negative Big)
float mfLeft(float x, float a, float b) {
  if (x <= a) return 1.0;
  if (x >= b) return 0.0;
  return (b - x) / (b - a);
}

// Trougaona funkcija pripadnosti (koristi se za malo negativno, nulu i malo pozitivno / Negative Small, Zero, Positive Small)
float mfTri(float x, float a, float b, float c) {
  if (x <= a || x >= c) return 0.0;
  if (x < b) return (x - a) / (b - a);
  return (c - x) / (c - b);
}

// Desna ramena funkcija pripadnosti (koristi se za veliko pozitivno / Positive Big)
float mfRight(float x, float a, float b) {
  if (x <= a) return 0.0;
  if (x >= b) return 1.0;
  return (x - a) / (a - b); // Note: returns 0 at a, 1 at b
}

// Glavni fazi regulator (Takagi Sugeno sistem zaključivanja)
float computeFuzzyOutput(float error, float dError) {
// 1. FAZIFIKACIJA: Mapiranje brojnih ulaza u stepene pripadnosti [0.0, 1.0]
  
  // ŠIRA ZONA NULE ZA GREŠKU
  float e_NB = mfLeft(error, -20.0, -10.0);
  float e_NS = mfTri(error, -20.0, -10.0, 0.0);
  float e_ZE = mfTri(error, -12.0, 0.0, 12.0); // Proširena sa 7.5 na 12
  float e_PS = mfTri(error, 0.0, 10.0, 20.0);
  float e_PB = mfRight(error, 10.0, 20.0);


  float de_NB = mfLeft(dError, -15.0, -7.5);
  float de_NS = mfTri(dError, -15.0, -7.5, 0.0);
  float de_ZE = mfTri(dError, -7.5, 0.0, 7.5);
  float de_PS = mfTri(dError, 0.0, 7.5, 15.0);
  float de_PB = mfRight(dError, 7.5, 15.0);

  // Grupisanje funkcija pripadnosti u nizove
  float e_mf[5]  = {e_NB, e_NS, e_ZE, e_PS, e_PB};
  float de_mf[5] = {de_NB, de_NS, de_ZE, de_PS, de_PB};

  // 2. IZLAZI BAZE PRAVILA (singltoni)
  // Indeks: 0=NB, 1=NS, 2=ZE, 3=PS, 4=PB
  float outVal[5] = {-80.0, -40.0, 0.0, 40.0, 80.0};

  // 3. MATRICA BAZE PRAVILA (5x5)
  // Redovi: Greška (NB..PB), Kolone: Promena greške (NB..PB)
  int ruleTable[5][5] = {
    {0, 0, 0, 1, 2}, // e = NB
    {0, 0, 1, 2, 3}, // e = NS
    {0, 1, 2, 3, 4}, // e = ZE
    {1, 2, 3, 4, 4}, // e = PS
    {2, 3, 4, 4, 4}  // e = PB
  };

// 4. ZAKLJUČIVANJE I DEFUZIFIKACIJA (Težinski prosek)
  float totalWeight = 0.0;
  float weightedSum = 0.0;

  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 5; j++) {
      // Izračunavanje snage aktiviranja pravila (AND operacija -> MIN)
      float weight = min(e_mf[i], de_mf[j]);
      
      int outputClass = ruleTable[i][j];
      
      weightedSum += weight * outVal[outputClass];
      totalWeight += weight;
    }
  }

  // Zaštita od deljenja sa nulom
  if (totalWeight == 0.0) return 0.0;

  // Izračunavanje Takagi Sugeno izlaza preko težinskog proseka
  return weightedSum / totalWeight;
}

void setup() {
  Serial.begin(38400);
    
  // 1. Dodeli pinove objektima sa kojima se kontrolišu motori
  motorLeft.attach(9);   // PB1
  motorRight.attach(10); // PB2

  // 2. Inicijalizacija ESC drajvera motora
  motorLeft.writeMicroseconds(1000);
  motorRight.writeMicroseconds(1000);
  delay(3000); 

  // Postavi I2C na 400kHz
  Wire.setClock(400000);

  // 3. Inicijalizacija senzora
  if (!mpu.begin()) {
    //Serial.println("MPU6050 Error!");
    while(1); 
  }
  
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setFilterBandwidth(MPU6050_BAND_10_HZ); // Hardverski filter za vibracije (na samom MPU6050)

  for (int i = 0; i < numReadings; i++) {
    readingsX[i] = 0;
    readingsZ[i] = 0;
  }

  // 4. START/STOP INICIJALIZACIJA (PD3 / PCINT19)
  DDRD &= ~(1 << DDD3);     // Postavljamo PD3 kao ulazni pin
  PORTD |= (1 << PORTD3);   // Uključi interni pull-up otpornik

  // Kratka pauza za stabilizaciju napona na pinu pre čitanja
  delay(5); 

  // Provera stanja pri paljenju (ako je taster već pritisnut ili je kabl otkačen)
  emergencyStop = (PIND & (1 << PIND3)); 

  // Konfiguracija Pin Change Interrupt-a za Port D
  PCICR |= (1 << PCIE2);     // Omogući prekidnu grupu 2 (Port D)
  PCMSK2 |= (1 << PCINT19);  // Aktivira prekid specifično za pin PD3
}

void loop() {

  // --- MERENJE FREKVENCIJE UPRAVLJAČKE PETLJE ---
  static unsigned long lastPrintTime = 0;
  static unsigned long loopCounter = 0;
  static unsigned long lastLoopMicros = 0;

  unsigned long nowMicros = micros();
  unsigned long cycleTimeUs = nowMicros - lastLoopMicros; // Vreme za jednu iteraciju upravljačke petlje
  lastLoopMicros = nowMicros;
  
  loopCounter++;

  // Ispiši zaključak na svakih 1000ms
  if (millis() - lastPrintTime >= 1000) {
    float actualHz = (float)loopCounter * 1000.0 / (millis() - lastPrintTime);
    
   // Odkomentariši Serial.begin(38400) u setup() za prikaz (blok ispod je debug blok)
    Serial.print("Cycle Time: ");
    Serial.print(cycleTimeUs);
    Serial.print(" us | Rate: ");
    Serial.print(actualHz);
    Serial.println(" Hz");

    loopCounter = 0;
    lastPrintTime = millis();
  }


  // --- START/STOP PROVERA ---
  if (emergencyStop) {
    motorLeft.writeMicroseconds(1000);
    motorRight.writeMicroseconds(1000);
    
    // Resetujemo uglove da se robot ne bi divlje cimnuo kada se taster otpusti
    currentAngle = 0; 
    lastAngle = 0;
    
    delay(20); // Mala pauza da rasteretimo procesor dok čeka
    return;    // Preskače ostatak loop-a i ide na sledeći krug provere
  }
  // --------------------------

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp); // Čitamo SAMO JEDNOM

  // 1. Ugao iz akcelerometra
  float angleAcc = atan2(-a.acceleration.x, a.acceleration.z) * 57.29578;

  // 2. Brzina sa žiroskopa
  float gyroRate = g.gyro.y * 57.29578; 

  // 3. KOMPLEMENTARNI FILTER
  currentAngle = 0.99 * (currentAngle + gyroRate * 0.004) + 0.01 * angleAcc;

  // Izračunaj brzinu promene ugaonog otklona
  float dTerm = (currentAngle - lastAngle) / 0.004; 
  lastAngle = currentAngle;

  // --- FAZI LOGIČKI REGULATOR LOGIKA ---
  float error = setpoint - currentAngle; 
  float dError = -dTerm; // Promena greške u vremenu (dError/dt)

  // Poziv fazi regulatora da izračuna upravljački signal
  float output = computeFuzzyOutput(error, dError);

  if (abs(error) < 1) { 
    output = 0; 
  }

  // Dodavanje izlaznog signala fazi regulatora na bazni signal PWM-a
  float speedLeft = throttle + output + 30; 
  float speedRight = throttle - output;

  // Zasićenje PWM-a
  speedLeft = constrain(speedLeft, 1000, 1400);
  speedRight = constrain(speedRight, 1000, 1400);

  // Slanje PWM signala na ESC
  motorLeft.writeMicroseconds((int)speedLeft);
  motorRight.writeMicroseconds((int)speedRight);

  //delay(20); // 50Hz osvežavanje
}

// Prekidna rutina za Port D (PCINT16 - PCINT23)
ISR(PCINT2_vect) {
  // Ako je pin PD3 na HIGH (logička 1) -> taster pritisnut ili je kabl presečen
  if (PIND & (1 << PIND3)) {
    emergencyStop = true;
    
    // Trenutno hardversko gašenje motora bez čekanja da se loop() završi
    motorLeft.writeMicroseconds(1000);
    motorRight.writeMicroseconds(1000);
  } else {
    // Taster je ponovo zatvorio strujno kolo ka masi (LOW) -> nastavi rad
    emergencyStop = false; 
  }
}