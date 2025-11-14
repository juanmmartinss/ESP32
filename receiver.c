#include "LoRaWan_APP.h"
#include "Arduino.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"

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

#define RX_TIMEOUT_VALUE 1000
#define BUFFER_SIZE 128

char rxpacket[BUFFER_SIZE];
char txpacket[BUFFER_SIZE];

static RadioEvents_t RadioEvents;

int16_t rssi, rxSize;
bool lora_idle = true;
String lastMessage = "";  // Última mensagem recebida
unsigned long lastSendTime = 0; // Controle de envio de pacotes

unsigned long packetCounter = 0; // --- NOVO CONTADOR DE PACOTES ---

// Display OLED
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);

void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

void OnTxDone(void) {
  Serial.println("Transmission completed");
  Radio.Sleep();
  lora_idle = true;
  Radio.Rx(0); // Volta para modo de recepção
}

void setup() {
  Serial.begin(115200);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // Configura LoRa
  RadioEvents.RxDone = OnRxDone;
  RadioEvents.TxDone = OnTxDone; // Registra o callback para quando a transmissão for concluída
  Radio.Init(&RadioEvents);

  Radio.SetChannel(RF_FREQUENCY);
  
  // Configura transmissão e recepção
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);

  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);

  // Inicia recepção
  lora_idle = false;
  Serial.println("into RX mode");
  Radio.Rx(0);
}

void loop() {
  Radio.IrqProcess();  // Processa as interrupções do LoRa

  // Exibe no OLED a última mensagem recebida
  display.clear();
  display.drawString(0, 0, "LoRa Transceiver/Receiver");
  display.drawString(0, 15, "Message:");
  display.drawStringMaxWidth(0, 30, 128, lastMessage);  // Quebra se passar de largura
  display.display();
  delay(100);  // Atualiza a tela suavemente

  // Verifica comandos do monitor serial
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();  // Remove espaços em branco

    if (command.length() > 0) {
      Serial.println(command);
      sendCommand(command);  // Envia o comando
      display.clear();
      display.drawString(0, 0, "LoRa Transceiver");
      display.drawString(0, 15, "Command sent:");
      display.drawString(0, 30, command);
      display.display();
      delay(2000);  // Mostra por 2 segundos
    }
  }
}

void sendCommand(String command) {
  // Envia o comando para o outro transceiver
  command.toCharArray(txpacket, BUFFER_SIZE);
  Radio.Send((uint8_t *)txpacket, command.length());
  lora_idle = false;
  Serial.printf("Sending command: \"%s\"\r\n", command.c_str());
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssiVal, int8_t snr) {
  packetCounter++;
  
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  lastMessage = String(rxpacket);
  rssi = rssiVal;
  rxSize = size;

  Serial.printf("Cnt:%lu | Pkt:\"%s\" | RSSI:%d\r\n", packetCounter, rxpacket, rssi);
  Radio.Sleep();
  lora_idle = true;

  // Volta para modo RX para receber mais pacotes
  Radio.Rx(0);
}

