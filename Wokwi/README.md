# Simulación en Wokwi

Copia del código para simular el proyecto en [Wokwi](https://wokwi.com). **No es el código de entrega**: el del Arduino real está en `../ConfortTermico/ConfortTermico.ino`.

## Diferencias con el montaje real

| Componente real | En Wokwi |
|---|---|
| Lector RFID RC522 | No existe en Wokwi. La tarjeta se "acerca" escribiendo su UID en el monitor serie y pulsando Enter |
| DHT11 | DHT22 |
| LM35 | Potenciómetro en A0 |
| Sensor Hall + imán | Interruptor deslizante en el pin 22 |
| Ventilador | LED blanco conectado al relé |

## Cómo usarlo

1. En Wokwi, crear un proyecto nuevo con **Arduino Mega**.
2. Pegar `sketch.ino` y `diagram.json` en sus pestañas.
3. Agregar con **New file** los archivos `libraries.txt`, `StateMachineLib.h` y `StateMachineLib.cpp`.
4. Pulsar **▶**.

`StateMachineLib.h` y `StateMachineLib.cpp` son una copia de StateMachineLib 1.0.0 (Luis Llamas) con una sola corrección: `#include "arduino.h"` → `#include "Arduino.h"`. Wokwi distingue mayúsculas y no compila la versión original.

## Usuarios de prueba

| Tarjeta (escribir en el monitor serie) | Perfil | Clave |
|---|---|---|
| `F3AF2B27` | Administrador | 1234 |
| `5CF8D773` | Operario | 5678 |
| `A1B2C3D4` | Gerente | 2468 |

Después de escribir la clave en el teclado, pulsar `#`. La tecla `D` cierra la sesión.
