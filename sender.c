#include "LoRaWan_APP.h"
#include "Arduino.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"
#include "DHT.h"
#include <Adafruit_BMP280.h>
#include "ESP32Servo.h"
#include "HT_TinyGPS++.h"
#include "driver/adc.h"

// Frequência LoRa
#define RF_FREQUENCY 915000000 // Hz
#define TX_OUTPUT_POWER 14
#define LORA_BANDWIDTH 0 // 125 kHz
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 8
#define LORA_SYMBOL_TIMEOUT 0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

#define DHTPIN 2 // Pino do sensor DHT
#define DHTTYPE DHT11

#define servoPin 7 // Pino do servo motor

#define sdaPin 41
#define sclPin 42
#define ledPinVermelho 19
#define ledPinVerde 20
#define VBAT_Read 1   // Pino de leitura do ADC da bateria
#define ADC_Ctrl 37   // Pino de controle do ADC da bateria

#define TX_INTERVAL 5000 // Intervalo de envio em ms
#define BUFFER_SIZE 256

extern TwoWire Wire1;

Servo ServoParaq; // Servo motor
DHT dht(DHTPIN, DHTTYPE);
Adafruit_BMP280 bmp(&Wire1); // Sensor BME280
TinyGPSPlus gps;

char txpacket[BUFFER_SIZE];

static RadioEvents_t RadioEvents;

bool lora_idle = true;
unsigned long lastSendTime = 0;

unsigned long previousMillis = 0;
const long ledInterval = 500; // Intervalo de piscar o LED
bool ledState = true;

// Display OLED
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);

float temperature, humidity;
float ax_g, ay_g, az_g;
float gx_dps, gy_dps, gz_dps;
float pressure, altitude;
float headingDegrees = 0.0;
String cardinalDirection = "";
float batteryVoltage = 0.0;

// Offsets de calibração para o QMC5883L
float x_offset = 758.0;
float y_offset = -656.0;

// Liga alimentação do OLED
void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

// Callback quando o envio termina
void OnTxDone(void) {
  Serial.println("Transmission completed");
  Radio.Sleep();
  lora_idle = true;
  Radio.Rx(0); // Volta para modo de recepção
}

// Callback quando um pacote é recebido
void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  String received = String((char *)payload).substring(0, size);
  Serial.print("Received command: ");
  Serial.println(received);

  if (received == "open") {
    Serial.println("Opening parachute...");
    ServoParaq.write(90);
    delay(5000);
    ServoParaq.write(45);
  }

  Radio.Sleep();
  lora_idle = true;
  Radio.Rx(0); // Continua ouvindo
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1,46,45);  // RX, TX
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  VextON();
  delay(1000);

  // Inicializa o display
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // Inicializa o sensor, o servo e o MPU
  dht.begin();

  ServoParaq.attach(servoPin);

  Wire1.begin(sdaPin, sclPin, 400000);

  pinMode(ledPinVermelho, OUTPUT);
  pinMode(ledPinVerde, OUTPUT);

  digitalWrite(ledPinVermelho, LOW);
  digitalWrite(ledPinVerde, HIGH);
  
  pinMode(ADC_Ctrl, OUTPUT);
  
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(ADC1_CHANNEL_0, ADC_ATTEN_DB_11);

  if (!bmp.begin(0x76)) {
    Serial.println("BME280 connection failed");
  }

  Wire1.beginTransmission(0x68);
  Wire1.write(0x6B);
  Wire1.write(0x00);
  Wire1.endTransmission();

  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X2,
                  Adafruit_BMP280::SAMPLING_X16,
                  Adafruit_BMP280::FILTER_X16,
                  Adafruit_BMP280::STANDBY_MS_500);


  // Configura QMC5883L - versão melhorada
  Wire1.beginTransmission(0x0D);
  Wire1.write(0x0B); // Registro de configuração 2
  Wire1.write(0x01); // Soft reset
  Wire1.endTransmission();

  delay(50); // Pequeno delay após reset

  Wire1.beginTransmission(0x0D);
  Wire1.write(0x09); // Control Register 1
  // Configuração: Modo contínuo, OSR=512, Range=8G, ODR=200Hz
  Wire1.write(0b00011101); 
  Wire1.endTransmission();

  delay(50); // Pequeno delay após configuração

  // Inicializa LoRa
  RadioEvents.TxDone = OnTxDone;
  RadioEvents.RxDone = OnRxDone;
  Radio.Init(&RadioEvents);

  Radio.SetChannel(RF_FREQUENCY);

  // Configura transmissão
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);

  // Configura recepção
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);

  // Começa no modo de recepção
  Radio.Rx(0);

  Serial.println("LoRa Transceiver ready");
}

bool readDHT() {
  temperature = dht.readTemperature();
  humidity = dht.readHumidity();
  return !(isnan(temperature) || isnan(humidity));
}

void readMPU6050() {
  Wire1.beginTransmission(0x68); // Endereço do MPU6050
  Wire1.write(0x3B); // Início dos dados do acelerômetro
  Wire1.endTransmission(false);
  Wire1.requestFrom(0x68, 14, true);

  int16_t AcX = Wire1.read() << 8 | Wire1.read();
  int16_t AcY = Wire1.read() << 8 | Wire1.read();
  int16_t AcZ = Wire1.read() << 8 | Wire1.read();
  Wire1.read(); Wire1.read(); // Temperatura ignorada
  int16_t GyX = Wire1.read() << 8 | Wire1.read();
  int16_t GyY = Wire1.read() << 8 | Wire1.read();
  int16_t GyZ = Wire1.read() << 8 | Wire1.read();

  ax_g = AcX / 16384.0;
  ay_g = AcY / 16384.0;
  az_g = AcZ / 16384.0;
  gx_dps = GyX / 131.0;
  gy_dps = GyY / 131.0;
  gz_dps = GyZ / 131.0;
}

void readBMP() {
  pressure = bmp.readPressure() / 100.0F;
  altitude = bmp.readAltitude(1013.25);
}

void readGPS() {
  while (Serial2.available()) {
    gps.encode(Serial2.read());
  }
}


void readQMC5883L() {
  int16_t x, y, z;

  Wire1.beginTransmission(0x0D);
  Wire1.write(0x00);
  Wire1.endTransmission(false);

  uint8_t bytesRead = Wire1.requestFrom(0x0D, 6, true);
  if (bytesRead != 6) {
    Serial.println("Erro na leitura do QMC5883L");
    return;
  }

  x = (int16_t)(Wire1.read() | (Wire1.read() << 8));
  y = (int16_t)(Wire1.read() | (Wire1.read() << 8));
  z = (int16_t)(Wire1.read() | (Wire1.read() << 8));

  // Aplica a calibração de offset
  float calibrated_x = (float)x - x_offset;
  float calibrated_y = (float)y - y_offset;

  headingDegrees = atan2(calibrated_y, calibrated_x) * 180.0 / PI;
  if (headingDegrees < 0) headingDegrees += 360.0;

  if (headingDegrees >= 315 || headingDegrees < 45) {
    cardinalDirection = "N";
  } else if (headingDegrees >= 45 && headingDegrees < 135) {
    cardinalDirection = "L";
  } else if (headingDegrees >= 135 && headingDegrees < 225) {
    cardinalDirection = "S";
  } else { // headingDegrees >= 225 && headingDegrees < 315
    cardinalDirection = "O";
  }
}

String composeMessage() {
  String msg = String("Temp:") + temperature + "C, Hum:" + humidity + "%" +
               " | AcX:" + ax_g + " AcY:" + ay_g + " AcZ:" + az_g +
               " | GyX:" + gx_dps + " GyY:" + gy_dps + " GyZ:" + gz_dps + 
               " | P:" + pressure + " A:" + altitude +
               " | Dir:" + cardinalDirection +
               " | Bat:" + String(batteryVoltage, 2);

  if (gps.location.isValid()) {
    msg += " | Lat:" + String(gps.location.lat(), 6);
    msg += " Lng:" + String(gps.location.lng(), 6);
  } else {
    msg += " | GPS:No Fix";
  }

  return msg;
}

void updateBatteryVoltage() {
  const int NUM_READINGS = 20;
  
  const int resolution = 12;
  const int adcMax = (1 << resolution) - 1;
  const float adcMaxVoltage = 3.3;
  const int R1 = 390; // Resistor values for Heltec board
  const int R2 = 100;
  const float measuredVoltage = 4.2;
  const float reportedVoltage = 4.095;
  const float factor = (adcMaxVoltage / adcMax) * ((R1 + R2)/(float)R2) * (measuredVoltage / reportedVoltage);

  digitalWrite(ADC_Ctrl, LOW);
  delay(10);
  
  long totalAnalogValue = 0;
  for(int i = 0; i < NUM_READINGS; i++) {
    totalAnalogValue += adc1_get_raw(ADC1_CHANNEL_0);
    delay(1);
  }
  
  digitalWrite(ADC_Ctrl, HIGH);
  
  int analogValue = totalAnalogValue / NUM_READINGS;

  batteryVoltage = factor * analogValue;
}

void loop() {
  Radio.IrqProcess(); // Processa interrupções da LoRa

  unsigned long currentMillis = millis();

  if (lora_idle && currentMillis - lastSendTime >= TX_INTERVAL) {
    lastSendTime = currentMillis;

    if (!readDHT()) {
      Serial.println("Failed to read from DHT sensor!");
      return;
    }

    readMPU6050();
    readBMP();
    readGPS();
    readQMC5883L();
    updateBatteryVoltage(); // --- LEITURA DA BATERIA ---


    String msg = composeMessage();
    sendMessage(msg);
  }

  // Pisca o LED 
  unsigned long currentMillisLed = millis();

  if (currentMillisLed - previousMillis >= ledInterval) {
    previousMillis = currentMillisLed;

    if (ledState) {
      digitalWrite(ledPinVermelho, LOW);
      digitalWrite(ledPinVerde, HIGH);
    } else {
      digitalWrite(ledPinVermelho, HIGH);
      digitalWrite(ledPinVerde, LOW);
    }
    ledState = !ledState;
  }

  display.clear();
  display.drawString(0, 0, "LoRa Transceiver/Sender");
  display.drawString(0, 20, "Last Msg:");
  display.drawStringMaxWidth(0, 35, 128, String(txpacket));
  display.display();
}

// Envia mensagem via LoRa
void sendMessage(String msg) {
  msg.toCharArray(txpacket, BUFFER_SIZE);
  Serial.printf("Sending packet: \"%s\"\r\n", txpacket);
  lora_idle = false;
  Radio.Send((uint8_t *)txpacket, strlen(txpacket));
}

