<p align="center">
  <img src="docs/logo_itba.png" alt="ITBA" width="220">
</p>

<h1 align="center">Proyecto Final Micros y Control</h1>

<p align="center">
  <b>22.57 Microprocesadores y Control</b><br>
  Instituto Tecnológico de Buenos Aires (ITBA)
</p>

---

## Equipo

**Profesores**

* Maximiliano Vega
* Sebastián Carlos Colombo

**Alumnos**

| Nombre | Legajo |
| --- | --- |
| Juan Agustín Martínez Haarth | 63773 |
| Mateus Costa de Carvalho | 62313 |
| Martiniano Federico Leguizamon | 63601 |

---

## Resumen

Auto a control remoto con un **LiDAR 360°** que mapea su entorno en tiempo real.

El auto se maneja con un **joystick** conectado a un **Arduino Nano**, que manda los comandos por radio (**NRF24L01**) a una **STM32 Nucleo F401RE** montada en el chasis. La STM32 mueve los dos motores DC a través de un puente H **L9110S**, y al mismo tiempo lee el **LiDAR YDLIDAR T-mini Plus**, arma cada vuelta de 360 mediciones y la envía por UART a un **ESP8266**. El ESP crea una red WiFi propia y reenvía los datos por **UDP** a la PC, donde un programa en **Python** los muestra como un radar.

```mermaid
flowchart LR
    J[Joystick KY-023] --> N[Arduino Nano]
    N -- NRF24L01<br>2.4 GHz --> S[STM32 F401RE]
    S -- PWM --> H[L9110S] --> M[Motores DC]
    L[LiDAR T-mini Plus] -- UART 230400 --> S
    S -- UART 230400 --> E[ESP8266]
    E -- WiFi / UDP --> P[PC - Python]
```

---

## Qué se implementó

### STM32 Nucleo F401RE (firmware en C, STM32CubeIDE + HAL)

* **Máquina de estados** con `switch-case` en el lazo principal: `INICIO`, `SIN_SEÑAL`, `MANUAL` y `FRENO`.
* **Base de tiempo por interrupción**: TIM4 interrumpe cada 1 ms y maneja los contadores del programa (bandera de 1 s y *failsafe*).
* **Recepción NRF24L01 por SPI**: driver propio con acceso directo a los registros del módulo.
* **Control de motores**: PWM de 10 kHz en TIM2 y TIM3, mezcla diferencial (avance y giro), zona muerta del joystick y freno activo.
* **Failsafe**: si no llegan comandos durante 250 ms, el auto frena.
* **LiDAR por UART con DMA circular**: decodificación del protocolo YDLIDAR (verificación de checksum y cálculo de ángulo y distancia por muestra) y armado de una vuelta de 360 puntos.
* **Envío al ESP8266** por UART con DMA, en tramas binarias con encabezado y suma de control.
* **Debug** por el puerto COM del ST-Link (USART2).

### ESP8266 (NodeMCU, Arduino)

* Punto de acceso WiFi propio (red `Auto`).
* Puente UART → UDP: reenvía por *broadcast* todo lo que recibe del STM32.

### Arduino Nano (Arduino)

* Lectura del joystick KY-023 (ejes X/Y y botón) con calibración del centro al arrancar.
* Transmisión de los comandos por NRF24L01 a 50 paquetes por segundo.

### PC (Python)

* Recepción de las tramas por UDP y verificación de su integridad.
* Visualización tipo **radar** con alcance de 1 m: color según distancia, estela de las vueltas anteriores y marcador del obstáculo más cercano.
* Modo de **calibración** con una caja de medidas conocidas para corregir el error de distancia.

---

## Hardware

| Componente | Función |
| --- | --- |
| STM32 Nucleo F401RE | Controlador principal del auto |
| Arduino Nano + joystick KY-023 | Control remoto |
| 2 × NRF24L01 | Enlace de radio entre control y auto |
| L9110S | Puente H para los motores |
| 2 × motor DC 6 V / 200 RPM | Tracción |
| YDLIDAR T-mini Plus | Sensor de distancia 360° |
| NodeMCU ESP8266 | Enlace WiFi con la PC |

### Conexiones de la STM32

| Función | Pin MCU | Pin Nucleo | Periférico |
| --- | --- | --- | --- |
| LiDAR TX → STM | PA10 | D2 | USART1_RX |
| STM → LiDAR RX | PA9 | D8 | USART1_TX |
| STM → ESP8266 (D7) | PC6 | CN10 pin 4 | USART6_TX |
| NRF SCK / MISO / MOSI | PA5 / PA6 / PA7 | D13 / D12 / D11 | SPI1 |
| NRF CSN / CE | PB6 / PA8 | D10 / D7 | GPIO |
| Motor A (IA / IB) | PB3 / PB10 | D3 / D6 | TIM2 CH2 / CH3 |
| Motor B (IA / IB) | PB4 / PB5 | D5 / D4 | TIM3 CH1 / CH2 |
| Debug | PA2 / PA3 | USB ST-Link | USART2 |

---

## Estructura del repositorio

```
├── STM32/          Proyecto de STM32CubeIDE (main.c, main.h, stm32f4xx_it.c, .ioc)
├── ESP8266/        ESP8266_WIFI_AP.ino
├── Nano/           transmisor_nano.ino
├── PC/             Micros_Control.py
└── docs/           Imágenes y documentación
```

---

## Cómo usarlo

1. Cargar el firmware en la STM32, el sketch del ESP8266 y el del Arduino Nano.
2. Encender el auto y el control. No tocar el joystick al encender el Nano: en ese momento se calibra el centro.
3. Conectar la PC a la red WiFi **Auto** (clave `12345678`).
4. Instalar las dependencias y ejecutar el visor:
   ```bash
   pip install numpy matplotlib
   python Micros_Control.py
   ```
