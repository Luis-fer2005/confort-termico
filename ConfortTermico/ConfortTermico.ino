/**
 * @file ConfortTermico.ino
 * @brief Sistema de confort térmico con Arduino Mega usando máquina de estados.
 *
 * Basado en el código del compañero, organizado con:
 * - StateMachineLib (Luis Llamas): estados, transiciones (funciones de
 *   entrada) y funciones de salida (SetOnEntering / SetOnLeaving).
 * - AsyncTaskLib (Luis Llamas): tiempos sin bloquear (lectura de sensores,
 *   parpadeo, mensajes, 6 s de actuadores, 30 s de bloqueo y tiempo límite
 *   para escribir la clave).
 *
 * Funcionamiento: tarjeta RFID -> clave del usuario -> monitoreo del PMV ->
 * ventilador (PMV alto), servo (PMV bajo) o alarma (T > 30 °C). La luz ajusta
 * el PMV con sol fuerte y activa un modo ahorro a oscuras; con la puerta
 * abierta no se climatiza.
 *
 * Varias personas: el sistema lleva la cuenta de quién está dentro. Con la
 * sala ocupada, una persona nueva pasa su tarjeta y escribe su clave sin que
 * se deje de regular; quien sale pasa su tarjeta otra vez. Los límites de PMV
 * son el promedio de los límites de las personas presentes. Cuando sale la
 * última persona, el sistema vuelve a esperar tarjeta y deja de climatizar.
 *
 * @details
 * En cada vuelta de loop() se hacen tres cosas:
 * 1. Se actualizan las 6 tareas asíncronas (AsyncTask::Update()).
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
#define HALL_PIN 22       ///< Sensor de efecto Hall de la puerta (salida DO)
/// Nivel que da el sensor Hall con el imán cerca (puerta cerrada).
/// KY-003 / A3144: LOW. Si su módulo funciona al revés (por ejemplo KY-024), cambie a HIGH.
#define HALL_IMAN HIGH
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
 * los ::NUM_USUARIOS usuarios seguidos (sizeof(Usuario) bytes cada uno).
 * @{
 */

#define NUM_USUARIOS 5  ///< Cantidad de usuarios registrados

/** @brief Datos de un usuario: tarjeta, clave, perfil y sus límites de PMV. */
struct Usuario {
  char uid[15];     ///< UID de la tarjeta en hexadecimal (4 bytes = 8 caracteres, 7 bytes = 14)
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
 * Perfiles (la tabla de PMV va de -1.94 a 1.08):
 * - Supervisor y Gerente: rangos amplios; con el salón a 22–28 °C no activan nada.
 * - Operario: pmvAlto muy bajo (trabajo físico, siente calor); enciende el
 *   ventilador por encima de unos 22 °C.
 * - Vigilante: -3 a 3, fuera de la tabla; nunca activa ventilador ni servo.
 * - Secretaria: pmvBajo muy alto (siente frío); mueve el servo siempre.
 *
 * @warning Si se cambia un UID o una clave, también hay que cambiar
 * ::EEPROM_MARCA; si no, el Arduino sigue usando los datos viejos de la EEPROM.
 */
const Usuario USUARIOS[NUM_USUARIOS] = {
  {"04B8389A853280", "1111", "Supervisor", -1.0,  1.0},
  {"04AAFFA2853280", "2222", "Operario",   -3.0, -1.0},
  {"3BCACC05",       "3333", "Vigilante",  -3.0,  3.0},
  {"81AAE026",       "4444", "Secretaria",  2.0,  3.0},
  {"8C810FE3",       "5555", "Gerente",    -1.2,  0.9},
};
#define EEPROM_MARCA 0x4A ///< Indica que la EEPROM ya tiene los usuarios (cámbiela al editar USUARIOS)

Usuario usuario;             ///< Usuario de la tarjeta leída en ESPERA_TARJETA (primera persona)
int idxUsuario = -1;         ///< Posición de ::usuario en la EEPROM
String claveIngresada = "";  ///< Dígitos escritos hasta ahora (máximo 4)
int intentosFallidos = 0;    ///< Claves erradas seguidas; con 3 se pasa a BLOQUEO
/** @} */

// ================= OCUPACIÓN DE LA SALA =================
/**
 * @defgroup ocupacion Ocupación de la sala (varias personas)
 * @brief Quién está dentro y con qué límites de PMV se regula.
 *
 * - La primera persona entra por ESPERA_TARJETA -> ESPERA_CLAVE -> MONITOR.
 * - Con la sala ocupada, quien llega pasa su tarjeta en MONITOR, PMV_ALTO o
 *   PMV_BAJO y escribe su clave allí mismo: la regulación no se detiene.
 *   Si la cancela ('D'), se equivoca 3 veces o pasan 20 s, solo se rechaza a
 *   esa persona; los que ya están dentro siguen igual.
 * - Quien está dentro y pasa su tarjeta, sale (sin clave).
 * - La tecla 'D' (sin nadie escribiendo clave) desocupa la sala.
 * - Al atender la alarma con '#' se considera la sala evacuada.
 *
 * Los límites de regulación (::limiteBajo, ::limiteAlto) son el promedio de
 * los límites de las personas presentes. Así no se agregan estados ni
 * transiciones a la máquina.
 * @{
 */
bool presente[NUM_USUARIOS] = {false};  ///< true si el usuario i está dentro
int personasDentro = 0;                 ///< Cantidad de personas dentro
float limiteBajo = 0;                   ///< Promedio de pmvBajo de los presentes
float limiteAlto = 0;                   ///< Promedio de pmvAlto de los presentes
int idxNuevo = -1;                      ///< Persona que está escribiendo su clave con la sala ocupada (-1 = nadie)
Usuario nuevo;                          ///< Datos de esa persona
String claveNuevo = "";                 ///< Dígitos que lleva escritos
int intentosNuevo = 0;                  ///< Claves erradas de esa persona
String despedida = "";                  ///< Mensaje a mostrar al quedar la sala vacía
/** @} */

// ================= VARIABLES DE SENSORES =================
/**
 * @defgroup confort Sensores y cálculo del PMV
 * @brief Lecturas del ambiente y estimación del confort térmico.
 *
 * El PMV (Predicted Mean Vote) va de -3 (mucho frío) a +3 (mucho calor);
 * 0 es confort. Se obtiene de una tabla por interpolación bilineal.
 *
 * La luz (LDR) también participa en el control, sin estados extra:
 * - Luz fuerte (> ::LUZ_SOL): se supone sol directo, que hace sentir más
 *   calor; al PMV se le suma ::AJUSTE_SOL.
 * - Poca luz (< ::LUZ_OSCURO): salón a oscuras, nadie trabajando; modo
 *   ahorro, no se climatiza (como con la puerta abierta).
 *
 * Umbrales medidos en el laboratorio: tapada ≈ 110–130, lámparas del salón
 * ≈ 520–650, linterna directa ≈ 940.
 * @{
 */
#define LUZ_OSCURO 250   ///< Por debajo: modo ahorro (no climatiza)
#define LUZ_SOL 800      ///< Por encima: luz fuerte / sol directo
#define AJUSTE_SOL 0.2   ///< Valor que se suma al PMV con luz fuerte

float temperatura = 0;   ///< °C
float humedad = 0;       ///< %
int luz = 0;             ///< Lectura de la LDR
float pmv = 0;           ///< PMV calculado
int lecturasAltas = 0;   ///< Lecturas seguidas con T > 30 °C
bool lecturaNueva = false;    ///< true cuando hay una lectura que leerCondiciones() aún no revisó
bool tiempoCumplido = false;  ///< true cuando terminó el tiempo del estado (lo pone finTiempo())
bool salaVaciaPendiente = false;  ///< true si la sala quedó vacía con el ventilador o el servo activo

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
  PmvAlto,           ///< PMV > ::limiteAlto de los presentes
  PmvBajo,           ///< PMV < ::limiteBajo de los presentes
  TiempoCumplido,    ///< Terminó el tiempo del estado (6 s o 30 s)
  TeclaNumeral,      ///< '#' en alarma
  TeclaD             ///< 'D' (cancelar clave o desocupar la sala) o salió la última persona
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
void finIngreso();

AsyncTask tareaSensores(2000, true, leerSensores);  ///< Lee sensores cada 2 s
AsyncTask tareaParpadeo(500, true, parpadear);      ///< Parpadeo del LED del estado
AsyncTask tareaMensaje(2000, false, finMensaje);    ///< Duración de mensajes en el LCD
AsyncTask tareaTiempo(6000, false, finTiempo);      ///< Tiempo del estado (6 s o 30 s)
AsyncTask tareaServo(500, false, moverServo);       ///< Servo a 180° tras 500 ms
AsyncTask tareaIngreso(20000, false, finIngreso);   ///< Tiempo límite para que una persona nueva escriba su clave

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
  for (int i = 0; i < NUM_USUARIOS; i++) EEPROM.put(1 + i * sizeof(Usuario), USUARIOS[i]);
  EEPROM.write(0, EEPROM_MARCA);
}

/**
 * @brief Lee de la EEPROM el usuario de la posición indicada.
 * @param i Posición del usuario (0 a ::NUM_USUARIOS - 1).
 * @return Los datos del usuario.
 */
Usuario leerUsuario(int i) {
  Usuario u;
  EEPROM.get(1 + i * sizeof(Usuario), u);
  return u;
}

/**
 * @brief Busca la tarjeta en la EEPROM.
 * @param uid UID de la tarjeta en hexadecimal y mayúsculas (por ejemplo "3BCACC05").
 * @return Posición del usuario, o -1 si la tarjeta no está registrada.
 */
int buscarUsuario(String uid) {
  for (int i = 0; i < NUM_USUARIOS; i++) {
    if (uid == leerUsuario(i).uid) return i;
  }
  return -1;
}

/**
 * @brief Lee el UID de una tarjeta acercada al lector.
 *
 * Arma el UID en hexadecimal y mayúsculas y lo imprime en el monitor serie
 * como "RFID: XXXXXXXX" (sirve para registrar tarjetas nuevas).
 * @return El UID, o "" si no hay tarjeta nueva.
 */
String leerUID() {
  if (!mfrc522.PICC_IsNewCardPresent() || !mfrc522.PICC_ReadCardSerial()) return "";
  String uid = "";
  for (byte i = 0; i < mfrc522.uid.size; i++) {
    if (mfrc522.uid.uidByte[i] < 0x10) uid += "0";
    uid += String(mfrc522.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();
  mfrc522.PICC_HaltA();
  Serial.println("RFID: " + uid);
  return uid;
}
/** @} */

/**
 * @addtogroup ocupacion
 * @{
 */

/** @brief Recalcula ::limiteBajo y ::limiteAlto como el promedio de los presentes. */
void calcularLimites() {
  float sumaBajo = 0, sumaAlto = 0;
  for (int i = 0; i < NUM_USUARIOS; i++) {
    if (!presente[i]) continue;
    Usuario u = leerUsuario(i);
    sumaBajo += u.pmvBajo;
    sumaAlto += u.pmvAlto;
  }
  if (personasDentro > 0) {
    limiteBajo = sumaBajo / personasDentro;
    limiteAlto = sumaAlto / personasDentro;
  }
  Serial.println("Personas: " + String(personasDentro) + " Limites PMV: " +
                 String(limiteBajo, 2) + " a " + String(limiteAlto, 2));
}

/**
 * @brief Registra que una persona entró y recalcula los límites.
 * @param i Posición del usuario.
 */
void marcarEntrada(int i) {
  if (presente[i]) return;
  presente[i] = true;
  personasDentro++;
  calcularLimites();
}

/**
 * @brief Registra que una persona salió y recalcula los límites.
 * @param i Posición del usuario.
 */
void marcarSalida(int i) {
  if (!presente[i]) return;
  presente[i] = false;
  personasDentro--;
  calcularLimites();
}

/** @brief Deja la sala vacía (tecla 'D' o alarma atendida). */
void vaciarSala() {
  for (int i = 0; i < NUM_USUARIOS; i++) presente[i] = false;
  personasDentro = 0;
  Serial.println("Personas: 0 (sala vacia)");
}

/** @brief Muestra en el LCD la pantalla de clave de la persona que está entrando. */
void mostrarIngreso() {
  String asteriscos = "";
  for (unsigned int i = 0; i < claveNuevo.length(); i++) asteriscos += "*";
  mostrar("Hola " + String(nuevo.perfil), "Clave:" + asteriscos);
}

/** @brief Termina el ingreso de la persona nueva (aceptada o rechazada). */
void terminarIngreso() {
  idxNuevo = -1;
  claveNuevo = "";
  intentosNuevo = 0;
  tareaIngreso.Stop();
}

/**
 * @brief Atiende la tarjeta y el teclado mientras la sala está ocupada.
 *
 * Se llama en MONITOR, PMV_ALTO y PMV_BAJO, así la regulación continúa
 * mientras las personas entran y salen:
 * - Si alguien está escribiendo su clave: dígitos, '*' borra, 'D' cancela
 *   su ingreso y '#' la comprueba (3 errores = acceso denegado).
 * - Si no: una tarjeta de alguien que está dentro registra su salida; una
 *   tarjeta registrada de alguien que está fuera empieza su ingreso; una
 *   tarjeta no registrada se rechaza; la tecla 'D' desocupa la sala.
 * @return true si la sala quedó vacía (hay que volver a ESPERA_TARJETA).
 */
bool atenderSala() {
  char tecla = keypad.getKey();

  // --- Una persona nueva está escribiendo su clave ---
  if (idxNuevo >= 0) {
    if (tecla == 'D') {
      terminarIngreso();
      mostrarMensaje("Ingreso", "cancelado", 2000);
    } else if (tecla == '*') {
      claveNuevo = "";
      mostrarIngreso();
    } else if (tecla == '#') {
      if (claveNuevo == nuevo.clave) {
        marcarEntrada(idxNuevo);
        tone(BUZZER, 2000, 300);
        mostrarMensaje("Bienvenido", String(nuevo.perfil) + " P:" + String(personasDentro), 2000);
        terminarIngreso();
      } else if (++intentosNuevo >= 3) {
        tone(BUZZER, 400, 600);
        mostrarMensaje("Acceso denegado", String(nuevo.perfil), 2000);
        terminarIngreso();
      } else {
        claveNuevo = "";
        mostrarMensaje("CLAVE INCORRECTA", "Intento " + String(intentosNuevo) + "/3", 2000);
      }
    } else if (tecla >= '0' && tecla <= '9' && claveNuevo.length() < 4) {
      claveNuevo += tecla;
      mostrarIngreso();
    }
    return false;
  }

  // --- Nadie está escribiendo clave ---
  if (tecla == 'D') {
    vaciarSala();
    despedida = "Sala desocupada";
    return true;
  }

  String uid = leerUID();
  if (uid == "") return false;

  int i = buscarUsuario(uid);
  if (i < 0) {
    mostrarMensaje("Tarjeta NO", "autorizada", 2000);
  } else if (presente[i]) {                       // sale
    Usuario u = leerUsuario(i);
    marcarSalida(i);
    if (personasDentro == 0) {
      despedida = "Adios " + String(u.perfil);
      return true;
    }
    mostrarMensaje("Adios " + String(u.perfil), "Quedan P:" + String(personasDentro), 2000);
  } else {                                        // entra: pide su clave
    idxNuevo = i;
    nuevo = leerUsuario(i);
    claveNuevo = "";
    intentosNuevo = 0;
    tareaIngreso.Start();
    mostrarIngreso();
  }
  return false;
}
/** @} */

/**
 * @addtogroup auxiliares
 * @{
 */

/**
 * @brief Indica si la puerta está abierta, según el sensor de efecto Hall.
 *
 * Con el imán cerca (puerta cerrada) el sensor da el nivel ::HALL_IMAN;
 * sin imán da el nivel contrario.
 * @return true si el imán no está cerca del sensor (puerta abierta).
 */
bool puertaAbierta() {
  return digitalRead(HALL_PIN) != HALL_IMAN;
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
 * Con luz fuerte suma ::AJUSTE_SOL al PMV. También cuenta las lecturas
 * seguidas por encima de 30 °C (::lecturasAltas) y actualiza el LCD según
 * el estado (en MONITOR: puerta abierta, modo ahorro o medidas).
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
  if (luz > LUZ_SOL) pmv += AJUSTE_SOL;   // el sol hace sentir más calor
  lecturasAltas = (temperatura > 30) ? lecturasAltas + 1 : 0;
  lecturaNueva = true;

  String modo = (luz < LUZ_OSCURO) ? "AHORRO" : (luz > LUZ_SOL) ? "SOL" : "NORMAL";
  Serial.println("T:" + String(temperatura, 1) + " H:" + String(humedad, 0) +
                 " PMV:" + String(pmv, 2) + " Luz:" + String(luz) +
                 " Modo:" + modo +
                 " Puerta:" + String(puertaAbierta() ? "ABIERTA" : "CERRADA") +
                 " P:" + String(personasDentro));

  if (tareaMensaje.IsActive()) return;  // no tapar un mensaje
  if (idxNuevo >= 0) return;            // alguien está escribiendo su clave
  int estado = stateMachine.GetState();
  String p = " P:" + String(personasDentro);
  if (estado == MONITOR && puertaAbierta()) {
    mostrar("PUERTA ABIERTA", "Cierre la puerta");
  } else if (estado == MONITOR && luz < LUZ_OSCURO) {
    mostrar("MODO AHORRO" + p, "Poca luz L:" + String(luz));
  } else if (estado == MONITOR) {
    // '*' después de la luz = ajuste por sol activo
    mostrar("PMV:" + String(pmv, 2) + " T:" + String(temperatura, 1),
            "H:" + String(humedad, 0) + "% L:" + String(luz) + (luz > LUZ_SOL ? "*" : "") + p);
  } else if (estado == PMV_ALTO) {
    mostrar("PMV ALTO!" + p, "PMV:" + String(pmv, 2) + " FAN ON");
  } else if (estado == PMV_BAJO) {
    mostrar("PMV BAJO!" + p, "PMV:" + String(pmv, 2) + " SERVO");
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
  if (idxNuevo >= 0 && (estado == MONITOR || estado == PMV_ALTO || estado == PMV_BAJO)) {
    mostrarIngreso();  // la persona nueva sigue escribiendo su clave
  }
}

/** @brief Terminó el tiempo del estado actual. */
void finTiempo() {
  tiempoCumplido = true;
}

/** @brief Pasaron 20 s sin que la persona nueva terminara de escribir su clave. */
void finIngreso() {
  if (idxNuevo < 0) return;
  terminarIngreso();
  mostrarMensaje("Tiempo agotado", "Ingreso cancel.", 2000);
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
 * LED rojo y muestra "Tarjeta NO autorizada" durante 2 s. Si se llegó porque
 * la sala quedó vacía, muestra la despedida durante 2 s.
 */
void entrarEsperaTarjeta() {
  apagarTodo();
  salaVaciaPendiente = false;
  terminarIngreso();
  if (personasDentro > 0) vaciarSala();  // en este estado la sala siempre está vacía
  if (input == TarjetaInvalida) {
    digitalWrite(LED_RED, LED_ON);
    mostrarMensaje("Tarjeta NO", "autorizada", 2000);
  } else if (despedida != "") {
    mostrarMensaje(despedida, "Sala vacia", 2000);
    despedida = "";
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
 * Si se llegó con la clave correcta (::ClaveCorrecta), es el acceso permitido
 * de la primera persona: queda registrada dentro de la sala, LED verde,
 * pitido de 2000 Hz y "ACCESO OK" con el perfil durante 2 s.
 */
void entrarMonitor() {
  apagarTodo();
  if (input == ClaveCorrecta) {   // acceso permitido: LED verde + buzzer
    intentosFallidos = 0;
    marcarEntrada(idxUsuario);
    digitalWrite(LED_GREEN, LED_ON);
    tone(BUZZER, 2000, 500);
    mostrarMensaje("ACCESO OK", String(usuario.perfil) + " P:" + String(personasDentro), 2000);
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
  terminarIngreso();
  tone(BUZZER, 1000);
  iniciarParpadeo(LED_RED, 300);
  mostrar("!!! ALARMA !!!", "Temp muy alta!");
}

/**
 * @brief Al salir de ALARMA ('#'): apaga el buzzer, reinicia el contador de
 * lecturas altas y considera la sala evacuada.
 */
void salirAlarma() {
  noTone(BUZZER);
  lecturasAltas = 0;
  vaciarSala();
  despedida = "Alarma atendida";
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
  if (idxNuevo < 0) mostrar("PMV ALTO!", "Ventilador ON");  // no tapar la clave de quien entra
  iniciarTiempo(6000);
  tareaSensores.Start();
}

/** @brief Al salir de PMV_ALTO: apaga el ventilador y detiene la lectura y el temporizador. */
void salirPmvAlto() {
  digitalWrite(RELAY_PIN, LOW);   // ventilador apagado
  tareaSensores.Stop();
  tareaTiempo.Stop();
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
  if (idxNuevo < 0) mostrar("PMV BAJO!", "Servo ON");  // no tapar la clave de quien entra
  iniciarTiempo(6000);
  tareaSensores.Start();
}

/** @brief Al salir de PMV_BAJO: servo a 90° (posición neutral), lo libera y detiene la lectura y el temporizador. */
void salirPmvBajo() {
  tareaServo.Stop();
  servomotor.write(90);   // posición neutral
  servomotor.detach();
  tareaSensores.Stop();
  tareaTiempo.Stop();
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
 * @brief Lector RFID con la sala vacía: busca la tarjeta en la EEPROM.
 *
 * Si está registrada deja sus datos en ::usuario e ::idxUsuario.
 * @return ::TarjetaValida, ::TarjetaInvalida o ::Ninguna si no hay tarjeta.
 */
Input leerTarjeta() {
  String uid = leerUID();
  if (uid == "") return Ninguna;

  int i = buscarUsuario(uid);
  if (i < 0) return TarjetaInvalida;
  idxUsuario = i;
  usuario = leerUsuario(i);
  return TarjetaValida;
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
 * @brief Clasifica la última lectura según los límites de los presentes.
 *
 * Orden de revisión: sala vacía (pendiente de PMV_ALTO / PMV_BAJO, o por
 * atenderSala()), alarma (3 lecturas > 30 °C), puerta abierta (no climatiza),
 * modo ahorro por poca luz (no climatiza), PMV alto y PMV bajo. La alarma va
 * antes que la puerta y la luz para que la seguridad siempre se revise.
 * @return ::TeclaD, ::TempCritica, ::PmvAlto, ::PmvBajo o ::Ninguna.
 */
Input leerCondiciones() {
  if (salaVaciaPendiente) {
    salaVaciaPendiente = false;
    return TeclaD;
  }
  if (atenderSala()) return TeclaD;      // salió la última persona o se pulsó 'D'
  if (!lecturaNueva) return Ninguna;
  lecturaNueva = false;
  if (lecturasAltas >= 3) return TempCritica;
  if (puertaAbierta()) return Ninguna;  // con la puerta abierta no se climatiza
  if (luz < LUZ_OSCURO) return Ninguna; // modo ahorro: salón a oscuras
  if (pmv > limiteAlto) return PmvAlto;
  if (pmv < limiteBajo) return PmvBajo;
  return Ninguna;
}

/**
 * @brief Devuelve la entrada según el estado actual.
 *
 * Mientras se muestra un mensaje temporal devuelve ::Ninguna.
 *
 * En PMV_ALTO y PMV_BAJO también se atienden las entradas y salidas de
 * personas (atenderSala()). Si la sala queda vacía, el actuador termina de
 * inmediato (::TiempoCumplido) y ::salaVaciaPendiente queda en true; al
 * llegar a MONITOR, leerCondiciones() devuelve ::TeclaD y se vuelve a
 * ESPERA_TARJETA. Así se usan las mismas 14 transiciones del diagrama.
 * @return La entrada que revisan las transiciones en StateMachine::Update().
 */
Input readInput() {
  if (tareaMensaje.IsActive()) return Ninguna;  // esperando que termine un mensaje

  switch (stateMachine.GetState()) {
    case ESPERA_TARJETA: return leerTarjeta();
    case ESPERA_CLAVE:   return leerClave();
    case MONITOR:        return leerCondiciones();
    case ALARMA:         return (keypad.getKey() == '#') ? TeclaNumeral : Ninguna;
    case BLOQUEO:        return tiempoCumplido ? TiempoCumplido : Ninguna;
    case PMV_ALTO:
    case PMV_BAJO:
      if (atenderSala()) {            // sala vacía: termina el actuador ya
        salaVaciaPendiente = true;
        return TiempoCumplido;
      }
      return tiempoCumplido ? TiempoCumplido : Ninguna;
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
  tareaIngreso.Update();

  // Leer entrada y actualizar la máquina de estados
  input = readInput();
  stateMachine.Update();
}