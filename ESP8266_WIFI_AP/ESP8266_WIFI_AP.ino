/*
 * ESP8266_WIFI_AP.ino - El ESP crea su propia red y reenvía por UDP lo que llega del STM
 * Placa: NodeMCU 1.0 (ESP-12E Module)
 *
 * Red:     "Auto", clave "12345678"
 * Destino: broadcast 192.168.4.255, puerto 5005 (Hercules UDP o Micros_Control.py)
 *
 * Conexiones (con Serial.swap()):
 *   ESP D7 (GPIO13, RX) <- PC6 del STM (USART6 TX)
 *   ESP D8 (GPIO15, TX) -> PC7 del STM (opcional)
 *   GND                 -- GND del STM
 * Desconectar D8 para programar el ESP.
 */

#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

// ============================
// CONFIGURACION
// ============================

const char* ssid     = "ESP_LiDAR";
const char* password = "12345678";          // mínimo 8 caracteres

IPAddress destino(192, 168, 4, 255);        // broadcast: le llega a cualquier PC conectada
const uint16_t puerto = 5005;

#define UART_BAUD 230400                    // igual que USART6 del STM
#define LED_PIN   2                         // LED azul del módulo ESP-12 (activo en bajo)
#define PRUEBA    0                         // 1 = manda "hola" cada 1 s; 0 para usar con el STM

// ============================
// VARIABLES
// ============================

WiFiUDP udp;

uint8_t buffer[256];
size_t indice = 0;

unsigned long ultimoEnvio = 0;

// ============================
// ENVIAR BUFFER POR UDP
// ============================

void enviarUDP()
{
    if (indice == 0)
        return;

    udp.beginPacket(destino, puerto);
    udp.write(buffer, indice);
    udp.endPacket();

    indice = 0;
}

// ============================
// SETUP
// ============================

void setup()
{
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);             // LED encendido: arrancando

    // UART desde el STM32
    Serial.setRxBufferSize(4096);
    Serial.begin(UART_BAUD);
    Serial.swap();                          // UART en D7 (RX) / D8 (TX)

    // El ESP crea su propia red
    WiFi.persistent(false);
    WiFi.disconnect(true);                  // olvida la red del iPhone si quedó guardada
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, password, 1);         // nombre, clave, canal 1

    udp.begin(puerto);

    digitalWrite(LED_PIN, HIGH);            // LED apagado: red creada
    ultimoEnvio = millis();
}

// ============================
// LOOP
// ============================

void loop()
{
    // Leer bytes recibidos por UART
    while (Serial.available() > 0 && indice < sizeof(buffer))
    {
        buffer[indice++] = (uint8_t)Serial.read();
    }

    // Buffer lleno: transmitir
    if (indice == sizeof(buffer))
    {
        enviarUDP();
        ultimoEnvio = millis();
    }

    // Enviar lo acumulado cada 10 ms
    if (millis() - ultimoEnvio >= 10)
    {
        enviarUDP();
        ultimoEnvio = millis();
    }

#if PRUEBA
    // Mensaje de prueba cada 1 s + parpadeo del LED
    static unsigned long tPrueba = 0;
    if (millis() - tPrueba >= 1000)
    {
        tPrueba = millis();
        digitalWrite(LED_PIN, LOW);
        udp.beginPacket(destino, puerto);
        udp.print("hola desde ESP, clientes conectados: ");
        udp.println(WiFi.softAPgetStationNum());
        udp.endPacket();
        delay(20);
        digitalWrite(LED_PIN, HIGH);
    }
#endif

    yield();
}
