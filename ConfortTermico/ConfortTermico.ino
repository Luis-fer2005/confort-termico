/**
 * @file ConfortTermico.ino
 * @brief Sistema de confort térmico con Arduino Mega usando máquina de estados.
 *
 * Basado en el código del compañero, organizado con:
 * - StateMachineLib (Luis Llamas): estados, transiciones (funciones de
 *   entrada) y funciones de salida (SetOnEntering / SetOnLeaving).
 * - AsyncTaskLib (Luis Llamas): tiempos sin bloquear (lectura de sensores,
 *   parpadeo, mensajes, 6 s de actuadores y 30 s de bloqueo).
 *
 * Funcionamiento: tarjeta RFID -> clave del usuario -> monitoreo del PMV ->
 * ventilador (PMV alto), servo (PMV bajo) o alarma (T > 30 °C).
 *
 * @details
 * En cada vuelta de loop() se hacen tres cosas:
 * 1. Se actualizan las 5 tareas asíncronas (AsyncTask::Update()).
 * 2. readInput() lee la tarjeta, el teclado o los sensores según el estado
 *    actual y devuelve una entrada (::Input).
 * 3. StateMachine::Update() revisa las 14 transiciones y, si alguna se cumple,
 *    ejecuta la función de salida del estado anterior y la de entrada del nuevo.
 *
 * La máquina tiene 7 estados (::State). Los diagramas de estados y de flujo
 * están en la página @ref diagramas.
 *
 * @author José David Gómez Cifuentes
 * @author Luis Miguel Solís Bolaños
 * @author Luis Fernando Becerra Fernández
 * @date 2026
 * @version 1.0
 */

#include <Keypad.h>
#include <LiquidCrystal.h>
#include <SPI.h>
#include <MFRC522.h>
#include <EEPROM.h>
#include "DHT.h"
#include <Servo.h>
#include "StateMachineLib.h"
#include "AsyncTaskLib.h"

// ================= PINES =================
/**
 * @defgroup pines Pines y configuración
 * @brief Conexiones de cada componente al Arduino Mega.
 * @{
 */
#define LED_RED 24       ///< LED RGB: pata roja (R)
#define LED_GREEN 26      ///< LED RGB: pata verde (G), acceso permitido
#define LED_BLUE 28       ///< LED RGB: pata azul (B)
// LED RGB de cátodo común (pata larga a GND). Si es de ánodo común
// (pata larga a 5V), cambie a: LED_ON LOW y LED_OFF HIGH.
#define LED_ON HIGH       ///< Valor que enciende un color del LED RGB
#define LED_OFF LOW       ///< Valor que apaga un color del LED RGB
#define BUZZER 23         ///< Buzzer
#define HALL_PIN 22       ///< Sensor de efecto Hall de la puerta
#define RELAY_PIN 25      ///< Relé del ventilador
#define SERVOMOTOR_PIN 8  ///< Servomotor
#define DHTPIN 6          ///< DHT11
#define DHTTYPE DHT11         ///< Tipo de sensor de la librería DHT
#define LM35_PIN A0       ///< LM35: sensor analógico de temperatura (respaldo del DHT11)
#define LDR_PIN A1        ///< Fotorresistencia
#define SDA_PIN 53        ///< RFID SDA
#define RST_PIN 49        ///< RFID RST
/** @} */

// ================= OBJETOS =================
/**
 * @defgroup objetos Objetos de los periféricos
 * @brief Instancias de las librerías de sensores, actuadores e interfaz.
 * @{
 */
DHT dht(DHTPIN, DHTTYPE);               ///< Sensor DHT11 (temperatura y humedad)
MFRC522 mfrc522(SDA_PIN, RST_PIN);      ///< Lector RFID RC522 (bus SPI)
Servo servomotor;                       ///< Servomotor SG90 (acción para frío)
LiquidCrystal lcd(12, 11, 5, 4, 3, 2);  ///< LCD 16x2: RS, E, D4, D5, D6, D7

const byte ROWS = 4;  ///< Filas del teclado
const byte COLS = 4;  ///< Columnas del teclado
/** @brief Distribución de las teclas del teclado 4x4. */
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte rowPins[ROWS] = {30, 32, 34, 36};  ///< Pines de las filas del teclado
byte colPins[COLS] = {38, 40, 42, 44};  ///< Pines de las columnas del teclado
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);  ///< Teclado matricial 4x4
/** @} */

// ================= USUARIOS (guardados en EEPROM) =================
/**
 * @defgroup usuarios Usuarios y EEPROM
 * @brief Perfiles de usuario guardados en la memoria EEPROM.
 *
 * Distribución de la EEPROM: byte 0 = marca ::EEPROM_MARCA; desde el byte 1,
 * los 3 usuarios seguidos (sizeof(Usuario) bytes cada uno).
 * @{
 */

/** @brief Datos de un usuario: tarjeta, clave, perfil y sus límites de PMV. */
struct Usuario {
  char uid[9];      ///< UID de la tarjeta en hexadecimal
  char clave[5];    ///< Clave de 4 dígitos
  char perfil[14];  ///< Nombre del perfil
  float pmvBajo;    ///< Por debajo se activa el servo (frío)
  float pmvAlto;    ///< Por encima se activa el ventilador (calor)
};

/**
 * @brief Usuarios que se escriben en la EEPROM la primera vez.
 *
 * Cada perfil tiene sus propios límites de PMV, así que la misma temperatura
 * puede encender el ventilador para un usuario y no para otro.
 *
 * @warning Si se cambia un UID o una clave, también hay que cambiar
 * ::EEPROM_MARCA; si no, el Arduino sigue usando los datos viejos de la EEPROM.
 */
const Usuario USUARIOS[3] = {
  {"F3AF2B27", "1234", "Administrador", -0.7, 0.5},
  {"5CF8D773", "5678", "Operario",      -1.0, 0.3},
  {"A1B2C3D4", "2468", "Gerente",       -0.5, 0.7},  // cambie por el UID de su 3.a tarjeta
};
#define EEPROM_MARCA 0x42  ///< Indica que la EEPROM ya tiene los usuarios

Usuario usuario;          ///< Usuario de la tarjeta leída
String claveIngresada = "";  ///< Dígitos escritos hasta ahora (máximo 4)
int intentosFallidos = 0;    ///< Claves erradas seguidas; con 3 se pasa a BLOQUEO
/** @} */

// ================= VARIABLES DE SENSORES =================
/**
 * @defgroup confort Sensores y cálculo del PMV
 * @brief Lecturas del ambiente y estimación del confort térmico.
 *
 * El PMV (Predicted Mean Vote) va de -3 (mucho frío) a +3 (mucho calor);
 * 0 es confort. Se obtiene de una tabla por interpolación bilineal.
 * @{
 */
float temperatura = 0;   ///< °C
float humedad = 0;       ///< %
int luz = 0;             ///< Lectura de la LDR
float pmv = 0;           ///< PMV calculado
int lecturasAltas = 0;   ///< Lecturas seguidas con T > 30 °C
bool lecturaNueva = false;    ///< true cuando hay una lectura que leerCondiciones() aún no revisó
bool tiempoCumplido = false;  ///< true cuando terminó el tiempo del estado (lo pone finTiempo())

// Tabla de PMV [temperatura][humedad] (la misma del código base)
const float tempLUT[] = {20, 22, 24, 26, 28};  ///< Temperaturas de la tabla (°C)
const float humLUT[]  = {40, 50, 60, 70};      ///< Humedades de la tabla (%)
/** @brief Valores de PMV para cada par [temperatura][humedad] de la tabla. */
const float pmvLUT[5][4] = {
  {-1.94, -1.88, -1.81, -1.75},
  {-1.22, -1.17, -1.10, -1.03},
  {-0.58, -0.50, -0.42, -0.34},
  { 0.10,  0.19,  0.28,  0.37},
  { 0.78,  0.88,  0.98,  1.08}
};
/** @} */

// ================= MÁQUINA DE ESTADOS =================
/**
 * @defgroup fsm Máquina de estados (StateMachineLib)
 * @brief Estados, entradas y transiciones del sistema.
 *
 * 7 estados y 14 transiciones. Ver el diagrama en la página @ref diagramas.
 * @{
 */

/** @brief Estados del sistema. */
enum State {
  ESPERA_TARJETA = 0,  ///< Esperando tarjeta RFID (estado inicial)
  ESPERA_CLAVE   = 1,  ///< Tarjeta válida: esperando la clave del usuario
  BLOQUEO        = 2,  ///< 3 claves erradas: LED rojo, sonido y espera de 30 s
  MONITOR        = 3,  ///< Lectura de sensores y cálculo del PMV
  ALARMA         = 4,  ///< Temperatura > 30 °C en 3 lecturas
  PMV_ALTO       = 5,  ///< PMV alto: ventilador 6 s
  PMV_BAJO       = 6   ///< PMV bajo: servomotor 6 s
};

/** @brief Entradas que provocan las transiciones. */
enum Input {
  Ninguna = 0,       ///< No pasó nada en esta vuelta
  TarjetaValida,    ///< Tarjeta registrada en EEPROM
  TarjetaInvalida,   ///< Tarjeta no registrada
  ClaveCorrecta,     ///< '#' con la clave del usuario
  ClaveIncorrecta,   ///< '#' con clave errada (intentos < 3)
  TercerIntento,     ///< '#' con clave errada por tercera vez
  TempCritica,       ///< 3 lecturas seguidas con T > 30 °C
  PmvAlto,           ///< PMV > pmvAlto del usuario
  PmvBajo,           ///< PMV < pmvBajo del usuario
  TiempoCumplido,    ///< Terminó el tiempo del estado (6 s o 30 s)
  TeclaNumeral,      ///< '#' en alarma
  TeclaD             ///< 'D' para cerrar la sesión
};

StateMachine stateMachine(7, 14);  ///< 7 estados, 14 transiciones
Input input;                       ///< Entrada leída en esta vuelta
/** @} */

// ================= TAREAS ASÍNCRONAS =================
/**
 * @defgroup tareas Tareas asíncronas (AsyncTaskLib)
 * @brief Temporizaciones sin delay(): el programa nunca se bloquea.
 * @{
 */
void leerSensores();
void parpadear();
void finMensaje();
void finTiempo();
void moverServo();

AsyncTask tareaSensores(2000, true, leerSensores);  ///< Lee sensores cada 2 s
AsyncTask tareaParpadeo(500, true, parpadear);      ///< Parpadeo del LED del estado
AsyncTask tareaMensaje(2000, false, finMensaje);    ///< Duración de mensajes en el LCD
AsyncTask tareaTiempo(6000, false, finTiempo);      ///< Tiempo del estado (6 s o 30 s)
AsyncTask tareaServo(500, false, moverServo);       ///< Servo a 180° tras 500 ms

int ledParpadeo = LED_RED;  ///< LED que parpadea en el estado actual
/** @} */

// ================= FUNCIONES AUXILIARES =================
/**
 * @defgroup auxiliares Funciones auxiliares
 * @brief Utilidades para LCD, LED, temporizadores, EEPROM y PMV.
 * @{
 */

/** @brief Apaga el LED RGB, buzzer, relé y parpadeo. */
void apagarTodo() {
  digitalWrite(LED_RED, LED_OFF);
  digitalWrite(LED_GREEN, LED_OFF);
  digitalWrite(LED_BLUE, LED_OFF);
  noTone(BUZZER);
  digitalWrite(RELAY_PIN, LOW);
  tareaParpadeo.Stop();
}

/**
 * @brief Muestra dos líneas en el LCD.
 * @param linea1 Texto de la primera línea (máximo 16 caracteres).
 * @param linea2 Texto de la segunda línea (máximo 16 caracteres).
 */
void mostrar(String linea1, String linea2) {
  lcd.clear();
  lcd.print(linea1);
  lcd.setCursor(0, 1);
  lcd.print(linea2);
}

/**
 * @brief Muestra un mensaje temporal; al terminar se llama finMensaje().
 *
 * Mientras el mensaje está activo, readInput() devuelve ::Ninguna para que
 * alcance a leerse.
 * @param linea1 Texto de la primera línea.
 * @param linea2 Texto de la segunda línea.
 * @param ms Duración del mensaje en milisegundos.
 */
void mostrarMensaje(String linea1, String linea2, unsigned long ms) {
  mostrar(linea1, linea2);
  tareaMensaje.SetIntervalMillis(ms);
  tareaMensaje.Start();
}

/**
 * @brief Inicia el parpadeo de un LED.
 * @param led Pin del color que parpadea (::LED_RED, ::LED_GREEN o ::LED_BLUE).
 * @param ms Tiempo entre cambios, en milisegundos.
 */
void iniciarParpadeo(int led, unsigned long ms) {
  ledParpadeo = led;
  tareaParpadeo.SetIntervalMillis(ms);
  tareaParpadeo.Start();
}

/**
 * @brief Inicia el temporizador del estado.
 *
 * Al terminar, finTiempo() pone ::tiempoCumplido en true y readInput()
 * devuelve ::TiempoCumplido.
 * @param ms Duración en milisegundos (6000 para actuadores, 30000 para bloqueo).
 */
void iniciarTiempo(unsigned long ms) {
  tiempoCumplido = false;
  tareaTiempo.SetIntervalMillis(ms);
  tareaTiempo.Start();
}

/**
 * @brief Escribe los usuarios en la EEPROM si todavía no están.
 *
 * Si el byte 0 ya vale ::EEPROM_MARCA no hace nada; si no, graba ::USUARIOS
 * desde el byte 1 y luego escribe la marca.
 */
void iniciarEEPROM() {
  if (EEPROM.read(0) == EEPROM_MARCA) return;
  for (int i = 0; i < 3; i++) EEPROM.put(1 + i * sizeof(Usuario), USUARIOS[i]);
  EEPROM.write(0, EEPROM_MARCA);
}

/**
 * @brief Busca la tarjeta en la EEPROM; si la encuentra la deja en ::usuario.
 * @param uid UID de la tarjeta en hexadecimal y mayúsculas (por ejemplo "F3AF2B27").
 * @return true si la tarjeta está registrada; false si no.
 */
bool buscarUsuario(String uid) {
  for (int i = 0; i < 3; i++) {
    Usuario u;
    EEPROM.get(1 + i * sizeof(Usuario), u);
    if (uid == u.uid) { usuario = u; return true; }
  }
  return false;
}

/**
 * @brief Indica si la puerta está abierta, según el sensor de efecto Hall.
 *
 * Con el imán cerca (puerta cerrada) el sensor pone su salida en LOW; sin
 * imán, el INPUT_PULLUP la deja en HIGH.
 * @return true si el imán no está cerca del sensor (puerta abierta).
 */
bool puertaAbierta() {
  return digitalRead(HALL_PIN) == HIGH;
}

/**
 * @brief PMV por interpolación bilineal en la tabla (igual que el código base).
 *
 * Busca los 4 puntos de ::pmvLUT más cercanos y calcula un promedio ponderado.
 * Fuera de la tabla (20–28 °C, 40–70 %) usa el valor del borde.
 * @param temp Temperatura en °C.
 * @param hum Humedad relativa en %.
 * @return PMV estimado (negativo = frío, positivo = calor).
 */
float calcularPMV(float temp, float hum) {
  if (temp < 20) temp = 20;
  if (temp > 28) temp = 28;
  if (hum < 40) hum = 40;
  if (hum > 70) hum = 70;

  int i = 0;
  while (i < 3 && temp >= tempLUT[i + 1]) i++;
  int j = 0;
  while (j < 2 && hum >= humLUT[j + 1]) j++;

  float t1 = tempLUT[i], t2 = tempLUT[i + 1];
  float h1 = humLUT[j],  h2 = humLUT[j + 1];
  float pmv1 = pmvLUT[i][j]     + (pmvLUT[i + 1][j]     - pmvLUT[i][j])     * (temp - t1) / (t2 - t1);
  float pmv2 = pmvLUT[i][j + 1] + (pmvLUT[i + 1][j + 1] - pmvLUT[i][j + 1]) * (temp - t1) / (t2 - t1);
  return pmv1 + (pmv2 - pmv1) * (hum - h1) / (h2 - h1);
}
/** @} */

// ================= CALLBACKS DE LAS TAREAS =================
/**
 * @addtogroup tareas
 * @{
 */

/**
 * @brief Lee DHT11 (o LM35 si falla), humedad y luz, y calcula el PMV.
 *
 * La ejecuta ::tareaSensores cada 2 s en MONITOR, PMV_ALTO y PMV_BAJO.
 * También cuenta las lecturas seguidas por encima de 30 °C (::lecturasAltas)
 * y actualiza el LCD según el estado.
 */
void leerSensores() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t)) t = analogRead(LM35_PIN) * 5.0 / 1023.0 * 100.0;
  if (isnan(h)) h = 50.0;
  temperatura = t;
  humedad = h;
  luz = analogRead(LDR_PIN);
  pmv = calcularPMV(temperatura, humedad);
  lecturasAltas = (temperatura > 30) ? lecturasAltas + 1 : 0;
  lecturaNueva = true;

  Serial.println("T:" + String(temperatura, 1) + " H:" + String(humedad, 0) +
                 " PMV:" + String(pmv, 2) + " Luz:" + String(luz));

  if (tareaMensaje.IsActive()) return;  // no tapar un mensaje
  int estado = stateMachine.GetState();
  if (estado == MONITOR && puertaAbierta()) {
    mostrar("PUERTA ABIERTA", "Cierre la puerta");
  } else if (estado == MONITOR) {
    mostrar("PMV:" + String(pmv, 2) + " T:" + String(temperatura, 1),
            "H:" + String(humedad, 0) + "% L:" + String(luz));
  } else if (estado == PMV_ALTO) {
    mostrar("PMV ALTO!", "PMV:" + String(pmv, 2) + " FAN ON");
  } else if (estado == PMV_BAJO) {
    mostrar("PMV BAJO!", "PMV:" + String(pmv, 2) + " SERVO");
  }
}

/** @brief Hace parpadear el LED del estado (en bloqueo también pita). */
void parpadear() {
  digitalWrite(ledParpadeo, !digitalRead(ledParpadeo));
  if (stateMachine.GetState() == BLOQUEO && digitalRead(ledParpadeo) == LED_ON) {
    tone(BUZZER, 800, 200);
  }
}

/** @brief Fin de un mensaje temporal: vuelve a la pantalla del estado. */
void finMensaje() {
  digitalWrite(LED_GREEN, LED_OFF);
  digitalWrite(LED_RED, LED_OFF);
  digitalWrite(LED_BLUE, LED_OFF);
  int estado = stateMachine.GetState();
  if (estado == ESPERA_TARJETA) mostrar("Acerque su", "tarjeta RFID");
  if (estado == ESPERA_CLAVE)   mostrar("Hola " + String(usuario.perfil), "Clave:");
}

/** @brief Terminó el tiempo del estado actual. */
void finTiempo() {
  tiempoCumplido = true;
}

/** @brief Mueve el servo a 180° (500 ms después de entrar a PMV_BAJO). */
void moverServo() {
  servomotor.write(180);
}
/** @} */

// ================= FUNCIONES DE SALIDA (al entrar / salir de cada estado) =================
/**
 * @defgroup salidas Funciones de salida de la máquina
 * @brief Acciones que se ejecutan al entrar o salir de cada estado.
 *
 * Se registran con StateMachine::SetOnEntering() y StateMachine::SetOnLeaving()
 * en setupStateMachine(). No se usa la acción de transición (cuarto parámetro
 * de AddTransition) porque StateMachineLib 1.0.0 no la ejecuta.
 * @{
 */

/**
 * @brief Al entrar a ESPERA_TARJETA: apaga todo y pide la tarjeta.
 *
 * Si se llegó por una tarjeta no registrada (::TarjetaInvalida), enciende el
 * LED rojo y muestra "Tarjeta NO autorizada" durante 2 s.
 */
void entrarEsperaTarjeta() {
  apagarTodo();
  if (input == TarjetaInvalida) {
    digitalWrite(LED_RED, LED_ON);
    mostrarMensaje("Tarjeta NO", "autorizada", 2000);
  } else {
    mostrar("Acerque su", "tarjeta RFID");
  }
}

/**
 * @brief Al entrar a ESPERA_CLAVE: borra la clave escrita y la pide.
 *
 * Si se llegó por una clave errada (::ClaveIncorrecta), enciende el LED azul
 * y muestra "CLAVE INCORRECTA / Intento n/3" durante 2 s.
 */
void entrarEsperaClave() {
  claveIngresada = "";
  if (input == ClaveIncorrecta) {
    digitalWrite(LED_BLUE, LED_ON);
    mostrarMensaje("CLAVE INCORRECTA", "Intento " + String(intentosFallidos) + "/3", 2000);
  } else {
    mostrar("Hola " + String(usuario.perfil), "Clave:");
  }
}

/** @brief Al entrar a BLOQUEO: LED rojo parpadeando con pitidos durante 30 s. */
void entrarBloqueo() {
  apagarTodo();
  iniciarParpadeo(LED_RED, 500);  // LED rojo + pitido
  iniciarTiempo(30000);           // espera de 30 s
  mostrar("BLOQUEADO!", "Espere 30 s");
}

/** @brief Al salir de BLOQUEO: reinicia los intentos fallidos y detiene el temporizador. */
void salirBloqueo() {
  intentosFallidos = 0;
  tareaTiempo.Stop();
}

/**
 * @brief Al entrar a MONITOR: arranca la lectura de sensores cada 2 s.
 *
 * Si se llegó con la clave correcta (::ClaveCorrecta), es el acceso permitido:
 * LED verde, pitido de 2000 Hz y "ACCESO OK" con el perfil durante 2 s.
 */
void entrarMonitor() {
  apagarTodo();
  if (input == ClaveCorrecta) {   // acceso permitido: LED verde + buzzer
    intentosFallidos = 0;
    digitalWrite(LED_GREEN, LED_ON);
    tone(BUZZER, 2000, 500);
    mostrarMensaje("ACCESO OK", usuario.perfil, 2000);
  }
  lecturaNueva = false;
  tareaSensores.Start();
}

/** @brief Al salir de MONITOR: detiene la lectura de sensores. */
void salirMonitor() {
  tareaSensores.Stop();
}

/** @brief Al entrar a ALARMA: buzzer continuo a 1000 Hz y LED rojo parpadeando. */
void entrarAlarma() {
  apagarTodo();
  tone(BUZZER, 1000);
  iniciarParpadeo(LED_RED, 300);
  mostrar("!!! ALARMA !!!", "Temp muy alta!");
}

/** @brief Al salir de ALARMA: apaga el buzzer y reinicia el contador de lecturas altas. */
void salirAlarma() {
  noTone(BUZZER);
  lecturasAltas = 0;
}

/**
 * @brief Al entrar a PMV_ALTO (calor): enciende el ventilador durante 6 s.
 *
 * Activa el relé, hace parpadear el LED rojo y sigue leyendo sensores.
 */
void entrarPmvAlto() {
  apagarTodo();
  digitalWrite(RELAY_PIN, HIGH);  // ventilador encendido
  iniciarParpadeo(LED_RED, 300);
  mostrar("PMV ALTO!", "Ventilador ON");
  iniciarTiempo(6000);
  tareaSensores.Start();
}

/** @brief Al salir de PMV_ALTO: apaga el ventilador y detiene la lectura. */
void salirPmvAlto() {
  digitalWrite(RELAY_PIN, LOW);   // ventilador apagado
  tareaSensores.Stop();
}

/**
 * @brief Al entrar a PMV_BAJO (frío): mueve el servomotor durante 6 s.
 *
 * Lleva el servo a 0° y, 500 ms después (::tareaServo), a 180°. Hace
 * parpadear el LED azul y sigue leyendo sensores.
 */
void entrarPmvBajo() {
  apagarTodo();
  servomotor.attach(SERVOMOTOR_PIN);
  servomotor.write(0);
  tareaServo.Start();
  iniciarParpadeo(LED_BLUE, 250);
  mostrar("PMV BAJO!", "Servo ON");
  iniciarTiempo(6000);
  tareaSensores.Start();
}

/** @brief Al salir de PMV_BAJO: servo a 90° (posición neutral), lo libera y detiene la lectura. */
void salirPmvBajo() {
  servomotor.write(90);   // posición neutral
  servomotor.detach();
  tareaSensores.Stop();
}
/** @} */

// ================= CONFIGURACIÓN DE LA MÁQUINA =================
/**
 * @addtogroup fsm
 * @{
 */

/**
 * @brief Transiciones (condiciones de entrada) y funciones de salida.
 */
void setupStateMachine() {
  // Transiciones: origen, destino, condición de entrada
  stateMachine.AddTransition(ESPERA_TARJETA, ESPERA_CLAVE,   []() { return input == TarjetaValida; });
  stateMachine.AddTransition(ESPERA_TARJETA, ESPERA_TARJETA, []() { return input == TarjetaInvalida; });

  stateMachine.AddTransition(ESPERA_CLAVE, MONITOR,      []() { return input == ClaveCorrecta; });
  stateMachine.AddTransition(ESPERA_CLAVE, ESPERA_CLAVE, []() { return input == ClaveIncorrecta; });
  stateMachine.AddTransition(ESPERA_CLAVE, BLOQUEO,      []() { return input == TercerIntento; });

  stateMachine.AddTransition(BLOQUEO, ESPERA_TARJETA, []() { return input == TiempoCumplido; });

  stateMachine.AddTransition(MONITOR, ALARMA,         []() { return input == TempCritica; });
  stateMachine.AddTransition(MONITOR, PMV_ALTO,       []() { return input == PmvAlto; });
  stateMachine.AddTransition(MONITOR, PMV_BAJO,       []() { return input == PmvBajo; });
  stateMachine.AddTransition(MONITOR, ESPERA_TARJETA, []() { return input == TeclaD; });

  stateMachine.AddTransition(ALARMA, ESPERA_TARJETA, []() { return input == TeclaNumeral; });
  stateMachine.AddTransition(PMV_ALTO, MONITOR,      []() { return input == TiempoCumplido; });
  stateMachine.AddTransition(PMV_BAJO, MONITOR,      []() { return input == TiempoCumplido; });
  stateMachine.AddTransition(ESPERA_CLAVE, ESPERA_TARJETA, []() { return input == TeclaD; });

  // Funciones de salida
  stateMachine.SetOnEntering(ESPERA_TARJETA, entrarEsperaTarjeta);
  stateMachine.SetOnEntering(ESPERA_CLAVE, entrarEsperaClave);
  stateMachine.SetOnEntering(BLOQUEO, entrarBloqueo);
  stateMachine.SetOnEntering(MONITOR, entrarMonitor);
  stateMachine.SetOnEntering(ALARMA, entrarAlarma);
  stateMachine.SetOnEntering(PMV_ALTO, entrarPmvAlto);
  stateMachine.SetOnEntering(PMV_BAJO, entrarPmvBajo);

  stateMachine.SetOnLeaving(BLOQUEO, salirBloqueo);
  stateMachine.SetOnLeaving(MONITOR, salirMonitor);
  stateMachine.SetOnLeaving(ALARMA, salirAlarma);
  stateMachine.SetOnLeaving(PMV_ALTO, salirPmvAlto);
  stateMachine.SetOnLeaving(PMV_BAJO, salirPmvBajo);
}
/** @} */

// ================= LECTURA DE ENTRADAS =================
/**
 * @defgroup entradas Lectura de entradas
 * @brief Funciones que convierten la tarjeta, el teclado y los sensores en una ::Input.
 * @{
 */

/**
 * @brief Lector RFID: busca la tarjeta en la EEPROM.
 *
 * Arma el UID en hexadecimal y mayúsculas y lo imprime en el monitor serie
 * como "RFID: XXXXXXXX" (sirve para registrar tarjetas nuevas).
 * @return ::TarjetaValida, ::TarjetaInvalida o ::Ninguna si no hay tarjeta.
 */
Input leerTarjeta() {
  if (!mfrc522.PICC_IsNewCardPresent() || !mfrc522.PICC_ReadCardSerial()) return Ninguna;

  String uid = "";
  for (byte i = 0; i < mfrc522.uid.size; i++) {
    if (mfrc522.uid.uidByte[i] < 0x10) uid += "0";
    uid += String(mfrc522.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();
  mfrc522.PICC_HaltA();
  Serial.println("RFID: " + uid);

  return buscarUsuario(uid) ? TarjetaValida : TarjetaInvalida;
}

/**
 * @brief Teclado: arma la clave y la compara con la del usuario al pulsar '#'.
 *
 * Teclas: '0'–'9' agregan un dígito (máximo 4, se muestran como '*'),
 * '*' borra lo escrito, 'D' cancela y '#' compara la clave.
 * @return ::ClaveCorrecta, ::ClaveIncorrecta, ::TercerIntento, ::TeclaD o ::Ninguna.
 */
Input leerClave() {
  char tecla = keypad.getKey();
  if (!tecla) return Ninguna;

  if (tecla == 'D') return TeclaD;
  if (tecla == '*') {
    claveIngresada = "";
    mostrar("Hola " + String(usuario.perfil), "Clave:");
  } else if (tecla == '#') {
    if (claveIngresada == usuario.clave) return ClaveCorrecta;
    intentosFallidos++;
    return (intentosFallidos >= 3) ? TercerIntento : ClaveIncorrecta;
  } else if (tecla >= '0' && tecla <= '9' && claveIngresada.length() < 4) {
    claveIngresada += tecla;
    lcd.setCursor(6, 1);
    for (unsigned int i = 0; i < claveIngresada.length(); i++) lcd.print("*");
  }
  return Ninguna;
}

/**
 * @brief Clasifica la última lectura según los límites del usuario.
 *
 * Orden de revisión: tecla 'D', alarma (3 lecturas > 30 °C), puerta abierta
 * (no climatiza), PMV alto y PMV bajo.
 * @return ::TeclaD, ::TempCritica, ::PmvAlto, ::PmvBajo o ::Ninguna.
 */
Input leerCondiciones() {
  if (keypad.getKey() == 'D') return TeclaD;
  if (!lecturaNueva) return Ninguna;
  lecturaNueva = false;
  if (lecturasAltas >= 3) return TempCritica;
  if (puertaAbierta()) return Ninguna;  // con la puerta abierta no se climatiza
  if (pmv > usuario.pmvAlto) return PmvAlto;
  if (pmv < usuario.pmvBajo) return PmvBajo;
  return Ninguna;
}

/**
 * @brief Devuelve la entrada según el estado actual.
 *
 * Mientras se muestra un mensaje temporal devuelve ::Ninguna.
 * @return La entrada que revisan las transiciones en StateMachine::Update().
 */
Input readInput() {
  if (tareaMensaje.IsActive()) return Ninguna;  // esperando que termine un mensaje

  switch (stateMachine.GetState()) {
    case ESPERA_TARJETA: return leerTarjeta();
    case ESPERA_CLAVE:   return leerClave();
    case MONITOR:        return leerCondiciones();
    case ALARMA:         return (keypad.getKey() == '#') ? TeclaNumeral : Ninguna;
    case BLOQUEO:
    case PMV_ALTO:
    case PMV_BAJO:       return tiempoCumplido ? TiempoCumplido : Ninguna;
  }
  return Ninguna;
}
/** @} */

// ================= SETUP Y LOOP =================

/**
 * @brief Inicializa pines, monitor serie, RFID, DHT11, LCD, EEPROM y la máquina de estados.
 *
 * Termina dejando la máquina en el estado inicial ESPERA_TARJETA.
 */
void setup() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(HALL_PIN, INPUT_PULLUP);

  Serial.begin(9600);
  SPI.begin();
  mfrc522.PCD_Init();
  dht.begin();
  lcd.begin(16, 2);
  iniciarEEPROM();

  Serial.println("=== SISTEMA CONFORT TERMICO ===");
  setupStateMachine();
  stateMachine.SetState(ESPERA_TARJETA, false, true);  // estado inicial
}

/**
 * @brief Bucle principal: actualiza las tareas, lee una entrada y actualiza la máquina.
 *
 * No usa delay(), así que el sistema nunca se queda bloqueado.
 */
void loop() {
  // Tareas asíncronas
  tareaSensores.Update();
  tareaParpadeo.Update();
  tareaMensaje.Update();
  tareaTiempo.Update();
  tareaServo.Update();

  // Leer entrada y actualizar la máquina de estados
  input = readInput();
  stateMachine.Update();
}
