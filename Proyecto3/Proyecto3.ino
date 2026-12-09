//     
//          PEC03 EXPOSITO JARAMILLO BENJAMIN
//          PROYECTO 3. APLICACIÓN INTERACTIVA
//          UOC - 2026
//
// Fuente del código utilizado:
// https://github.com/Kalasoiro/esp32s3-tinyusb-xinput/blob/main/esp32s3_tinyusb-xinput.ino
// https://github.com/lemmingDev/ESP32-BLE-Gamepad


////////////////////////////////////////////
//                                        //
//   Headers y definición de variables    //
//                                        //
////////////////////////////////////////////

// Librerias estandar.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

// Librerias necesarias para la comunicación USB.
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tusb.h"
#include "class/hid/hid_device.h"
#include "device/usbd_pvt.h"

// Libreria para emular un mando de xbox por bluetooth de lemmingDev.
#include <BleGamepad.h>

// Codigo obtenido de Kalasoiro para la emulación por USB de xinput en chip ESP32.
#include "xinput_descriptors.h"

// Pines digitales, dedicado a los botones. 
// El pin D13 tiene asociado un led en la placa y no se debe utilizar de forma intensiva. Se deja libre para posibles funciones futuras.
#define BUTTON_A_D0 D0        // A
#define BUTTON_B_D1 D1        // B
#define BUTTON_X_D2 D2        // X
#define BUTTON_Y_D3 D3        // Y
#define BUTTON_LB_D4 D4       // LB
#define BUTTON_RB_D5 D5       // RB
#define BUTTON_BACK_D6 D6     // BACK
#define BUTTON_START_D7 D7    // START
#define BUTTON_UP_D8 D8       // UP (D-pad)
#define BUTTON_DOWN_D9 D9     // DOWN (D-pad)
#define BUTTON_LEFT_D10 D10   // LEFT (D-pad)
#define BUTTON_RIGHT_D11 D11  // RIGHT (D-pad)
#define BUTTON_RS_D12 D12     // RS

// ADC1 para Joysticks TMR (EJES).
#define STICK_LX_ADC1 A0      // Stick Movimiento
#define STICK_LY_ADC1 A1      // Stick Movimiento
#define STICK_RX_ADC1 A2      // Stick Cámara
#define STICK_RY_ADC1 A3      // Stick Cámara

// ADC2 Gatillos y botones restantes (si se usa wifi o BT, los pines de ADC2 reciben interferencias).
#define TRIGGER_LT_ADC2 A4    // LT - Usado como entrada digital con bluetoth activado.
#define TRIGGER_RT_ADC2 A5    // RT - Usado como entrada digital con bluetoth activado.
#define BUTTON_GUIDE_ADC2 A6  // GUIA - Usado como entrada digital.
#define BUTTON_LS_ADC2 A7   // LS - Usado como entrada digital.

// LED RGB EN PLACA ARDUINO NANO ESP32.
#define PIN_LED_RED   LED_RED
#define PIN_LED_GREEN LED_GREEN
#define PIN_LED_BLUE  LED_BLUE


// Configuración de BleGamepad.
BleGamepadConfiguration bleGamepadConfig;
BleGamepad BleGamepadController("Xbox Wireless Controller", "Microsoft", 100); // Nombre y "Fabricante".

bool isBluetoothMode = false; // false -> conexión USB / true -> conexión bluetooth.
long ultimaVezAnalog = 0;

// LED indicador de estado.
// NOTA: Posible inclusión de un modo que emule un "Teclado + ratón" y mando de nintendo switch.
void setStatusLed(bool isBle) {
  if (isBle) {
    digitalWrite(PIN_LED_RED, HIGH);
    digitalWrite(PIN_LED_GREEN, HIGH);
    digitalWrite(PIN_LED_BLUE, LOW);  // Azul -> Bluetooth
  } else {
    digitalWrite(PIN_LED_RED, HIGH);
    digitalWrite(PIN_LED_GREEN, LOW);  // Verde -> USB
    digitalWrite(PIN_LED_BLUE, HIGH);
  }
}


////////////////////////////////////////////
//                                        //
// Lectura de inputs realizados (Xinput)  //
//                                        //
////////////////////////////////////////////


void readXInput() {

  // Limpieza previa de bytes de botones
  XboxButtonData.digital_buttons_1 = 0;
  XboxButtonData.digital_buttons_2 = 0;

  // El estado de los botones se envian por bytes y se activan los bits en función del botón pulsado.

  // Se ha hecho coincidir la configuración de pines/botónXinput con la de BLEGamepad, ya que la librería 
  // BLEGamepad ya tiene asignados botones xinput a pines de Arduino concretos de forma nativa.

  // Byte de digital_buttons_1
  if (digitalRead(BUTTON_UP_D8) == LOW)       XboxButtonData.digital_buttons_1 |= XINPUT_MASK_DPAD_UP;
  if (digitalRead(BUTTON_DOWN_D9) == LOW)     XboxButtonData.digital_buttons_1 |= XINPUT_MASK_DPAD_DOWN;
  if (digitalRead(BUTTON_LEFT_D10) == LOW)    XboxButtonData.digital_buttons_1 |= XINPUT_MASK_DPAD_LEFT;
  if (digitalRead(BUTTON_RIGHT_D11) == LOW)   XboxButtonData.digital_buttons_1 |= XINPUT_MASK_DPAD_RIGHT;
  if (digitalRead(BUTTON_RS_D12) == LOW)      XboxButtonData.digital_buttons_1 |= XINPUT_MASK_RS;
  if (digitalRead(BUTTON_LS_ADC2) == LOW)     XboxButtonData.digital_buttons_1 |= XINPUT_MASK_LS;
  if (digitalRead(BUTTON_BACK_D6) == LOW)     XboxButtonData.digital_buttons_1 |= XINPUT_MASK_BACK;
  if (digitalRead(BUTTON_START_D7) == LOW)    XboxButtonData.digital_buttons_1 |= XINPUT_MASK_START;

  // Byte de digital_buttons_2
  if (digitalRead(BUTTON_A_D0) == LOW)        XboxButtonData.digital_buttons_2 |= XINPUT_MASK_A;
  if (digitalRead(BUTTON_B_D1) == LOW)        XboxButtonData.digital_buttons_2 |= XINPUT_MASK_B;
  if (digitalRead(BUTTON_X_D2) == LOW)        XboxButtonData.digital_buttons_2 |= XINPUT_MASK_X;
  if (digitalRead(BUTTON_Y_D3) == LOW)        XboxButtonData.digital_buttons_2 |= XINPUT_MASK_Y;
  if (digitalRead(BUTTON_LB_D4) == LOW)       XboxButtonData.digital_buttons_2 |= XINPUT_MASK_LB;
  if (digitalRead(BUTTON_RB_D5) == LOW)       XboxButtonData.digital_buttons_2 |= XINPUT_MASK_RB;
  if (digitalRead(BUTTON_GUIDE_ADC2) == LOW)  XboxButtonData.digital_buttons_2 |= XINPUT_MASK_GUIDE;

  // Se aplica un pequeño delay para no saturar la conexión USB.
  // NOTA: Pendiente ajustar en proximas versiones para mejorar la latencia.
  if (millis() - ultimaVezAnalog >= 4 ){

    ultimaVezAnalog = millis();
    // Sticks analogicos (ADC1). Se cuadra la orientación de los ejes según la dirección real.
    XboxButtonData.l_x = (int16_t)map(analogRead(STICK_LX_ADC1), 0, 4095, 32767, -32768);
    XboxButtonData.l_y = (int16_t)map(analogRead(STICK_LY_ADC1), 0, 4095, -32768, 32767); 
    XboxButtonData.r_x = (int16_t)map(analogRead(STICK_RX_ADC1), 0, 4095, -32768, 32767);
    XboxButtonData.r_y = (int16_t)map(analogRead(STICK_RY_ADC1), 0, 4095, 32767, -32768);

    // Gatillos en A4 y A5 (Entrada en modo digital de 0 a 32767).
    // NOTA: Posible inclusión de switches sensibles a la presión para simular gatillos.
    XboxButtonData.lt = (digitalRead(TRIGGER_LT_ADC2) == LOW) ? 255 : 0;
    XboxButtonData.rt = (digitalRead(TRIGGER_RT_ADC2) == LOW) ? 255 : 0;

  }

}


///////////////////////////////////////////////////
//                                               //
//  Lectura de inputs realizados (Bluetooth LE)  //
//                                               //
///////////////////////////////////////////////////


void readBleInput() {

  // Botones de lectura digital.
  (digitalRead(BUTTON_A_D0) == LOW)   ? BleGamepadController.press(BUTTON_1)  : BleGamepadController.release(BUTTON_1);       // Botón A
  (digitalRead(BUTTON_B_D1) == LOW)   ? BleGamepadController.press(BUTTON_2)  : BleGamepadController.release(BUTTON_2);       // Botón B
  (digitalRead(BUTTON_X_D2) == LOW)   ? BleGamepadController.press(BUTTON_3)  : BleGamepadController.release(BUTTON_3);       // Botón X
  (digitalRead(BUTTON_Y_D3) == LOW)   ? BleGamepadController.press(BUTTON_4)  : BleGamepadController.release(BUTTON_4);       // Botón Y
  (digitalRead(BUTTON_LB_D4) == LOW)  ? BleGamepadController.press(BUTTON_5)  : BleGamepadController.release(BUTTON_5);       // LB
  (digitalRead(BUTTON_RB_D5) == LOW)  ? BleGamepadController.press(BUTTON_6)  : BleGamepadController.release(BUTTON_6);       // RB
  (digitalRead(BUTTON_LS_ADC2) == LOW) ? BleGamepadController.press(BUTTON_7) : BleGamepadController.release(BUTTON_7);       // LS
  (digitalRead(BUTTON_RS_D12) == LOW) ? BleGamepadController.press(BUTTON_8) : BleGamepadController.release(BUTTON_8);        // RS
  (digitalRead(BUTTON_BACK_D6) == LOW)  ? BleGamepadController.press(BUTTON_9)  : BleGamepadController.release(BUTTON_9);     // Back
  (digitalRead(BUTTON_START_D7) == LOW)  ? BleGamepadController.press(BUTTON_10) : BleGamepadController.release(BUTTON_10);   // Start
  (digitalRead(BUTTON_GUIDE_ADC2) == LOW) ? BleGamepadController.press(BUTTON_11) : BleGamepadController.release(BUTTON_11);  // Botón Guía / Home

  // Cruceta (D-PAD).
  bool up    = (digitalRead(BUTTON_UP_D8) == LOW);
  bool down  = (digitalRead(BUTTON_DOWN_D9) == LOW);
  bool left  = (digitalRead(BUTTON_LEFT_D10) == LOW);
  bool right = (digitalRead(BUTTON_RIGHT_D11) == LOW);
  
  // Asignación nativa de diagonales XInput de BleGamepad.
  if (up && right)        BleGamepadController.setHat1(DPAD_UP_RIGHT);
  else if (down && right) BleGamepadController.setHat1(DPAD_DOWN_RIGHT);
  else if (down && left)  BleGamepadController.setHat1(DPAD_DOWN_LEFT);
  else if (up && left)    BleGamepadController.setHat1(DPAD_UP_LEFT);
  else if (up)            BleGamepadController.setHat1(DPAD_UP);
  else if (down)          BleGamepadController.setHat1(DPAD_DOWN);
  else if (left)          BleGamepadController.setHat1(DPAD_LEFT);
  else if (right)         BleGamepadController.setHat1(DPAD_RIGHT);
  else                    BleGamepadController.setHat1(DPAD_CENTERED);

  // Gatillos A4 y A5 (Entrada en modo digital de 0 a 32767).
  // NOTA: Posible inclusión de switches sensibles a la presión para simular gatillos.
  BleGamepadController.setLeftTrigger((digitalRead(A4) == LOW) ? 32767 : 0);
  BleGamepadController.setRightTrigger((digitalRead(A5) == LOW) ? 32767 : 0);

  // Sticks analogicos (ADC1). Se cuadra la orientación de los ejes según la dirección real.
  int16_t lx = map(analogRead(STICK_LX_ADC1), 0, 4095, 32767, -32768);
  int16_t ly = map(analogRead(STICK_LY_ADC1), 0, 4095, 32767, -32768); 
  int16_t rx = map(analogRead(STICK_RX_ADC1), 0, 4095, -32768, 32767);
  int16_t ry = map(analogRead(STICK_RY_ADC1), 0, 4095, -32768, 32767);

  BleGamepadController.setLeftThumb(lx, ly);
  BleGamepadController.setRightThumb(rx, ry);
  
  // Enviar reporte completo.
  BleGamepadController.sendReport();
}

////////////////////////////////////////////
//                                        //
//  FUNCIONES PRINCIPALES - SETUP / LOOP  //
//                                        //
////////////////////////////////////////////


void setup() {

  // Configuración del ADC
  analogReadResolution(12); // Establece resolución a 12 bits (0..4095)

  // Pines Digitales.
  pinMode(BUTTON_A_D0, INPUT_PULLUP);
  pinMode(BUTTON_B_D1, INPUT_PULLUP);
  pinMode(BUTTON_X_D2, INPUT_PULLUP);
  pinMode(BUTTON_Y_D3, INPUT_PULLUP);
  pinMode(BUTTON_LB_D4, INPUT_PULLUP);
  pinMode(BUTTON_RB_D5, INPUT_PULLUP);
  pinMode(BUTTON_BACK_D6, INPUT_PULLUP);
  pinMode(BUTTON_START_D7, INPUT_PULLUP);
  pinMode(BUTTON_UP_D8, INPUT_PULLUP);
  pinMode(BUTTON_DOWN_D9, INPUT_PULLUP);
  pinMode(BUTTON_LEFT_D10, INPUT_PULLUP);
  pinMode(BUTTON_RIGHT_D11, INPUT_PULLUP);
  pinMode(BUTTON_RS_D12, INPUT_PULLUP);
  pinMode(BUTTON_GUIDE_ADC2, INPUT_PULLUP);
  pinMode(BUTTON_LS_ADC2, INPUT_PULLUP);
  pinMode(TRIGGER_LT_ADC2, INPUT_PULLUP);
  pinMode(TRIGGER_RT_ADC2, INPUT_PULLUP);
  
  // LED RGB
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);

  isBluetoothMode = digitalRead(BUTTON_X_D2) == LOW; // Si está pulsado el botón X, se inicia en modo Bluetooth LE.

  // Configuramos segun el modo con el que arranca el controlador.
  if ( isBluetoothMode ) {

    // Configurar BleGamepad
    bleGamepadConfig.setAutoReport(false); // AutoReport deshabilitado para control manual.
    bleGamepadConfig.setGamepadMode(GamepadMode::XInputSeriesX); // Asignamos tipo de controlador (mando xbox series).

    BleGamepadController.begin(&bleGamepadConfig); // Inicializa.
    setStatusLed(true); // Enciende el LED de la placa Azul.

  } else {

    resetReportStruct(); // Inicializa la estructura de datos para Xinput.
    prevXboxButtonData = XboxButtonData; // Inicializa la variable para almacenar el estado anterior.
    tusb_init(); // Inicializa el puerto USB.
    setStatusLed(false); // Enciende el LED de la placa Verde.

  }

}


void loop() {
  
  if ( !isBluetoothMode ){ // MODO USB XINPUT
    
    tud_task_ext(0, false);
    
    // Solo leemos y enviamos si la pila USB está lista
    if (tud_mounted() && tud_ready()) {  
      readXInput(); // Lectura de inputs realizados (XINPUT).
      sendReportDataX(); // Envio de inputs realizados (XINPUT).
    }

    // Cede tiempo explícito a FreeRTOS / TinyUSB para evitar bloqueo de la conexión.
    vTaskDelay(pdMS_TO_TICKS(2));

  } else { // MODO BLUETOOTH BLE
    
    if (BleGamepadController.isConnected()) {
      readBleInput();
    }
    delay(1);
  }

}

