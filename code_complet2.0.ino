#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <esp_now.h>
#include <WiFi.h>
#include <EEPROM.h>

// --- EEPROM MEMORY MAP ---
#define EEPROM_SIZE     25    // 1 octet signature + 6 floats * 4 octets
#define EEPROM_SIGNATURE 0xA5 // Marqueur de validité des données sauvegardées
const int addr_signature    = 0;
const int addr_calRateRoll  = 1;
const int addr_calRatePitch = 5;
const int addr_calRateYaw   = 9;
const int addr_calAccX      = 13;
const int addr_calAccY      = 17;
const int addr_calAccZ      = 21;

// --- CONFIGURATION DES BROCHES ESC ---
const int PIN_M1 = 13; // ESC 1 : Avant-Gauche
const int PIN_M2 = 12; // ESC 2 : Avant-Droit
const int PIN_M3 = 14; // ESC 3 : Arrière-Droit
const int PIN_M4 = 27; // ESC 4 : Arrière-Gauche

// PWM 50Hz / 11 bits — compatible avec les ESCs analogiques standard (A2212 30A)
const int FREQ_PWM = 50;
const int RES_PWM  = 11; // 0 à 2047
const int CH_M1 = 0; const int CH_M2 = 1; const int CH_M3 = 2; const int CH_M4 = 3;

// --- GAINS PID ---
float kp_roll = 1.0;  float ki_roll = 0.00; float kd_roll = 0.0;
float kp_pitch = 1.0; float ki_pitch = 0.00; float kd_pitch = 0.0;
float kp_yaw = 1.0;   float ki_yaw = 0.00;  float kd_yaw = 0.0;

float erreurRoll, erreurPrecedenteRoll, pid_P_roll, pid_I_roll, pid_D_roll, correctionRoll;
float erreurPitch, erreurPrecedentePitch, pid_P_pitch, pid_I_pitch, pid_D_pitch, correctionPitch;
float erreurYaw, vitesseYawPrecedente, pid_P_yaw, pid_I_yaw, pid_D_yaw, correctionYaw;

// --- VARIABLES IMU ---
int16_t AccXLSB, AccYLSB, AccZLSB, GyroX, GyroY, GyroZ;
float RawRateRoll, RawRatePitch, RawRateYaw, RawAccX, RawAccY, RawAccZ;
float RateRoll, RatePitch, RateYaw, AccX, AccY, AccZ;
float calRateRoll, calRatePitch, calRateYaw, calAccX, calAccY, calAccZ;
float AngleRoll, AnglePitch, AccAngleRoll, AccAnglePitch;

// Boucle 250 Hz (4000 µs) — dt calculé dynamiquement
unsigned long TempsPrecedentLoop;
const unsigned long TEMPS_BOUCLE_CIBLE = 4000;

// --- STRUCTURE RADIO ESP-NOW ---
typedef struct __attribute__((packed)) {
    float roll;
    float pitch;
    float yaw;
    float thrust;
} PaquetPilotage;

volatile bool nouvelleDonneeRadio = false;
PaquetPilotage commandesRecuesBuffer;
PaquetPilotage commandesRecues;

// Watchdog radio — coupe les moteurs si signal perdu plus de 800 ms
unsigned long dernierSignalRadio = 0;
const unsigned long TIMEOUT_RADIO_MS = 800;

void auMessageRecu(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (len == sizeof(commandesRecuesBuffer)) {
    memcpy(&commandesRecuesBuffer, incomingData, sizeof(commandesRecuesBuffer));
    nouvelleDonneeRadio = true;
  }
}

unsigned long dernierAffichage = 0;
const unsigned long intervalleAffichage = 100;

void configurerMPU6050();
void ecrireRegistre(uint8_t reg, uint8_t val);
void lire_donnees_mpu();
void effectuerCalibration();
void moteursCoupes();

int usToPWM(int us) {
  return (int)((us * 2047) / 20000);
}

void sauvegarderCalibrageEEPROM() {
  EEPROM.write(addr_signature, EEPROM_SIGNATURE);
  EEPROM.put(addr_calRateRoll,  calRateRoll);
  EEPROM.put(addr_calRatePitch, calRatePitch);
  EEPROM.put(addr_calRateYaw,   calRateYaw);
  EEPROM.put(addr_calAccX,      calAccX);
  EEPROM.put(addr_calAccY,      calAccY);
  EEPROM.put(addr_calAccZ,      calAccZ);
  EEPROM.commit();
  Serial.println(">> SUCCESS : Calibrage enregistre de maniere permanente !");
}

void chargerCalibrageEEPROM() {
  if (EEPROM.read(addr_signature) != EEPROM_SIGNATURE) {
    // Première utilisation — mémoire vierge ou corrompue
    Serial.println(">> EEPROM vierge detectee. Envoyez 'C' pour calibrer.");
    calRateRoll = calRatePitch = calRateYaw = 0.0f;
    calAccX = calAccY = calAccZ = 0.0f;
    return;
  }
  EEPROM.get(addr_calRateRoll,  calRateRoll);
  EEPROM.get(addr_calRatePitch, calRatePitch);
  EEPROM.get(addr_calRateYaw,   calRateYaw);
  EEPROM.get(addr_calAccX,      calAccX);
  EEPROM.get(addr_calAccY,      calAccY);
  EEPROM.get(addr_calAccZ,      calAccZ);

  Serial.println(">> Offsets charges depuis la memoire EEPROM :");
  Serial.print("   GyroX Offset: "); Serial.println(calRateRoll);
  Serial.print("   GyroY Offset: "); Serial.println(calRatePitch);
  Serial.print("   AccX Offset : "); Serial.println(calAccX);
  Serial.print("   AccY Offset : "); Serial.println(calAccY);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  if (!EEPROM.begin(EEPROM_SIZE)) {
    Serial.println("Erreur critique d'initialisation EEPROM");
  }

  ledcAttachChannel(PIN_M1, FREQ_PWM, RES_PWM, CH_M1);
  ledcAttachChannel(PIN_M2, FREQ_PWM, RES_PWM, CH_M2);
  ledcAttachChannel(PIN_M3, FREQ_PWM, RES_PWM, CH_M3);
  ledcAttachChannel(PIN_M4, FREQ_PWM, RES_PWM, CH_M4);
  moteursCoupes();
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(200);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Erreur ESP-NOW");
    return;
  }
  esp_now_register_recv_cb(auMessageRecu);

  Wire.begin();
  Wire.setClock(400000);
  configurerMPU6050();
  delay(500);

  Serial.println("=================================================");
  Serial.println("Lecture des donnees de calibrage en memoire...");
  chargerCalibrageEEPROM();
  Serial.println("-> Pour recalibrer a plat : envoyez 'C' par le Moniteur.");
  Serial.println("=================================================");

  lire_donnees_mpu();
  AngleRoll  = atan2(RawAccY - calAccY, RawAccZ) * 57.2958;
  AnglePitch = atan2(-(RawAccX - calAccX), sqrt((RawAccY - calAccY) * (RawAccY - calAccY) + RawAccZ * RawAccZ)) * 57.2958;

  TempsPrecedentLoop = micros();
  dernierSignalRadio  = millis();
}

void loop() {
  // Attente active jusqu'à 4000 µs écoulés depuis la dernière itération
  while (micros() - TempsPrecedentLoop < TEMPS_BOUCLE_CIBLE);

  // dt calculé depuis le temps réel écoulé (inclut les délais Serial.print etc.)
  unsigned long maintenant = micros();
  float dt = (maintenant - TempsPrecedentLoop) / 1000000.0f;
  TempsPrecedentLoop = maintenant;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.004f;

  // Recalibrage via Serial Monitor
  if (Serial.available() > 0) {
    char commande = Serial.read();
    if (commande == 'C' || commande == 'c') {
      Serial.println("\n[!] DEBUT DU RE-CALIBRAGE. NE TOUCHEZ PLUS AU DRONE...");
      moteursCoupes();
      delay(500);
      effectuerCalibration();
      sauvegarderCalibrageEEPROM();

      // Réinitialisation des angles après recalibrage
      lire_donnees_mpu();
      AngleRoll  = atan2(RawAccY - calAccY, RawAccZ) * 57.2958;
      AnglePitch = atan2(-(RawAccX - calAccX), sqrt((RawAccY - calAccY) * (RawAccY - calAccY) + RawAccZ * RawAccZ)) * 57.2958;

      // Remise à zéro des intégrales et termes dérivés PID
      pid_I_roll = 0; pid_I_pitch = 0; pid_I_yaw = 0;
      erreurPrecedenteRoll = 0; erreurPrecedentePitch = 0; vitesseYawPrecedente = 0;

      TempsPrecedentLoop = micros();
      dernierSignalRadio = millis(); // Evite un faux déclenchement du watchdog
    }
  }

  // Mise à jour des commandes radio
  if (nouvelleDonneeRadio) {
    noInterrupts();
    commandesRecues = commandesRecuesBuffer;
    nouvelleDonneeRadio = false;
    interrupts();
    dernierSignalRadio = millis();
  }

  // Watchdog radio — sécurité en cas de perte du signal
  if (millis() - dernierSignalRadio > TIMEOUT_RADIO_MS) {
    moteursCoupes();
    pid_I_roll = 0; pid_I_pitch = 0; pid_I_yaw = 0;
    erreurPrecedenteRoll = 0; erreurPrecedentePitch = 0;
    vitesseYawPrecedente = 0;
    return;
  }

  // --- Lecture IMU ---
  lire_donnees_mpu();
  RateRoll  = RawRateRoll  - calRateRoll;
  RatePitch = RawRatePitch - calRatePitch;
  RateYaw   = RawRateYaw   - calRateYaw;
  AccX = RawAccX - calAccX;
  AccY = RawAccY - calAccY;
  AccZ = RawAccZ;

  // --- Filtre complémentaire ---
  AccAngleRoll  = atan2(AccY, AccZ) * 57.2958;
  AccAnglePitch = atan2(-AccX, sqrt(AccY * AccY + AccZ * AccZ)) * 57.2958;

  AngleRoll  = 0.98f * (AngleRoll  + RateRoll  * dt) + 0.02f * AccAngleRoll;
  AnglePitch = 0.98f * (AnglePitch + RatePitch * dt) + 0.02f * AccAnglePitch;

  AngleRoll  = AngleRoll  - 0.01f;
  AnglePitch = AnglePitch - (-0.01f);

  // --- PID Roll ---
  erreurRoll = commandesRecues.roll - AngleRoll;
  pid_P_roll = kp_roll * erreurRoll;
  pid_I_roll += ki_roll * erreurRoll * dt;
  pid_I_roll = constrain(pid_I_roll, -400, 400);
  pid_D_roll = kd_roll * ((erreurRoll - erreurPrecedenteRoll) / dt);
  correctionRoll = pid_P_roll + pid_I_roll + pid_D_roll;
  erreurPrecedenteRoll = erreurRoll;

  // --- PID Pitch ---
  erreurPitch = commandesRecues.pitch - AnglePitch;
  pid_P_pitch = kp_pitch * erreurPitch;
  pid_I_pitch += ki_pitch * erreurPitch * dt;
  pid_I_pitch = constrain(pid_I_pitch, -400, 400);
  pid_D_pitch = kd_pitch * ((erreurPitch - erreurPrecedentePitch) / dt);
  correctionPitch = pid_P_pitch + pid_I_pitch + pid_D_pitch;
  erreurPrecedentePitch = erreurPitch;

  // --- PID Yaw ---
  erreurYaw = commandesRecues.yaw - RateYaw;
  pid_P_yaw = kp_yaw * erreurYaw;
  pid_I_yaw += ki_yaw * erreurYaw * dt;
  pid_I_yaw = constrain(pid_I_yaw, -400, 400);
  pid_D_yaw = kd_yaw * ((RateYaw - vitesseYawPrecedente) / dt);
  correctionYaw = pid_P_yaw + pid_I_yaw + pid_D_yaw;
  vitesseYawPrecedente = RateYaw;

  // --- Mixage ESC ---
  float thrustBase = commandesRecues.thrust;
  float thrustMicrosecondes = map(thrustBase, 0, 90, 1150, 1900);

  int esc_M1 = 1000, esc_M2 = 1000, esc_M3 = 1000, esc_M4 = 1000;

  if (thrustBase > 10) {
    esc_M1 = thrustMicrosecondes + correctionRoll + correctionPitch + correctionYaw;
    esc_M2 = thrustMicrosecondes - correctionRoll + correctionPitch - correctionYaw;
    esc_M3 = thrustMicrosecondes - correctionRoll - correctionPitch + correctionYaw;
    esc_M4 = thrustMicrosecondes + correctionRoll - correctionPitch - correctionYaw;

    esc_M1 = constrain(esc_M1, 1000, 2000);
    esc_M2 = constrain(esc_M2, 1000, 2000);
    esc_M3 = constrain(esc_M3, 1000, 2000);
    esc_M4 = constrain(esc_M4, 1000, 2000);
  }

  ledcWrite(PIN_M1, usToPWM(esc_M1));
  ledcWrite(PIN_M2, usToPWM(esc_M2));
  ledcWrite(PIN_M3, usToPWM(esc_M3));
  ledcWrite(PIN_M4, usToPWM(esc_M4));

  if (millis() - dernierAffichage >= intervalleAffichage) {
    dernierAffichage = millis();
    Serial.print("Thrust:"); Serial.print(commandesRecues.thrust);
    Serial.print(" | ESC_M1_us:"); Serial.print(esc_M1);
    Serial.print(" | Roll:"); Serial.print(AngleRoll);
    Serial.print(" | Pitch:"); Serial.print(AnglePitch);
    Serial.print(" | Yaw:"); Serial.println(RateYaw);
  }
}

// ══════════════════════════════════════════════════════════════
//  FONCTIONS UTILITAIRES
// ══════════════════════════════════════════════════════════════

void moteursCoupes() {
  ledcWrite(PIN_M1, usToPWM(1000));
  ledcWrite(PIN_M2, usToPWM(1000));
  ledcWrite(PIN_M3, usToPWM(1000));
  ledcWrite(PIN_M4, usToPWM(1000));
}

void configurerMPU6050() {
  ecrireRegistre(0x6B, 0x00); // Réveil
  ecrireRegistre(0x1A, 0x05); // DLPF 10 Hz
  ecrireRegistre(0x1B, 0x08); // Gyro ±500°/s
  ecrireRegistre(0x1C, 0x10); // Accel ±8g
}

void ecrireRegistre(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

void lire_donnees_mpu() {
  Wire.beginTransmission(0x68); Wire.write(0x3B); Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  if (Wire.available() == 6) {
    AccXLSB = Wire.read() << 8 | Wire.read();
    AccYLSB = Wire.read() << 8 | Wire.read();
    AccZLSB = Wire.read() << 8 | Wire.read();
  }
  RawAccX = AccXLSB / 4096.0f;
  RawAccY = AccYLSB / 4096.0f;
  RawAccZ = AccZLSB / 4096.0f;

  Wire.beginTransmission(0x68); Wire.write(0x43); Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  if (Wire.available() == 6) {
    GyroX = Wire.read() << 8 | Wire.read();
    GyroY = Wire.read() << 8 | Wire.read();
    GyroZ = Wire.read() << 8 | Wire.read();
  }
  RawRateRoll  = GyroX / 65.5f;
  RawRatePitch = GyroY / 65.5f;
  RawRateYaw   = GyroZ / 65.5f;
}

void effectuerCalibration() {
  long sommeAccX = 0, sommeAccY = 0, sommeAccZ = 0;
  long sommeGyroX = 0, sommeGyroY = 0, sommeGyroZ = 0;
  const int echantillons = 2000;

  for (int i = 0; i < echantillons; i++) {
    lire_donnees_mpu();
    sommeAccX  += AccXLSB;  sommeAccY  += AccYLSB;  sommeAccZ  += AccZLSB;
    sommeGyroX += GyroX;    sommeGyroY += GyroY;    sommeGyroZ += GyroZ;
    delayMicroseconds(2000);
  }

  calAccX = (sommeAccX / (float)echantillons) / 4096.0f;
  calAccY = (sommeAccY / (float)echantillons) / 4096.0f;
  calAccZ = (sommeAccZ / (float)echantillons) / 4096.0f;

  calRateRoll  = (sommeGyroX / (float)echantillons) / 65.5f;
  calRatePitch = (sommeGyroY / (float)echantillons) / 65.5f;
  calRateYaw   = (sommeGyroZ / (float)echantillons) / 65.5f;
}
