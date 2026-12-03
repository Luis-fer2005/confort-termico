<div align="center">

# 🌡️ Sistema de Confort Térmico con Control de Acceso

![Arduino](https://img.shields.io/badge/Arduino-Mega%202560-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![StateMachineLib](https://img.shields.io/badge/StateMachineLib-1.0.0-orange?style=for-the-badge)
![AsyncTaskLib](https://img.shields.io/badge/AsyncTaskLib-1.0.0-yellow?style=for-the-badge)

**Arquitectura Computacional · Universidad del Cauca**

</div>

## 📖 Sobre el proyecto

Sistema hecho con un **Arduino Mega 2560** que controla el acceso a un recinto y mantiene un ambiente cómodo para cada usuario.

- 💳 El usuario entra con su **tarjeta RFID** y su **clave**. Después de 3 claves erradas, el sistema se bloquea 30 s.
- 🌡️ Mide temperatura, humedad y luz, y calcula el **PMV** según el perfil del usuario.
- 🌀 Si hace calor enciende el **ventilador**, y si hace frío mueve el **servomotor**.
- 🚨 Si la temperatura pasa de 30 °C, suena una **alarma**.

La lógica está hecha con una **máquina de estados** (StateMachineLib) y **tareas asíncronas** (AsyncTaskLib).

## 👥 Integrantes

- José David Gómez Cifuentes
- Luis Miguel Solís Bolaños
- Luis Fernando Becerra Fernández

## 🧰 Componentes

Arduino Mega 2560 · LCD 16x2 · lector RFID RC522 · teclado 4x4 · DHT11 · LM35 · LDR · sensor Hall · LED RGB · buzzer · relé con ventilador · servomotor SG90

## 🚀 Cómo usarlo

1. Instale en el Arduino IDE las librerías **StateMachineLib**, **AsyncTaskLib**, **Keypad**, **MFRC522** y **DHT sensor library**.
2. Abra `ConfortTermico/ConfortTermico.ino`.
3. Seleccione la placa **Arduino Mega or Mega 2560** y pulse **Subir**.
4. Abra el monitor serie a **9600 baudios** y acerque una tarjeta.
## Video de evidencia de funcionamiento
Video con las pruebas de funcionamiento del sistema:
[Ver video en YouTube] https://youtube.com/shorts/VTMCd_02YSI?si=Xki24NSJAVyFOAvW

