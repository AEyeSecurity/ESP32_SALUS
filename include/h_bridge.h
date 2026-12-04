// h_bridge.h
// Simple H-bridge control API for ESP32 using LEDC PWM
#ifndef H_BRIDGE_H
#define H_BRIDGE_H

#include <Arduino.h>

// Inicializa el driver del puente H: configura pines y PWM (LEDC)
void init_h_bridge();

// Habilita / deshabilita el puente H mediante el pin de enable (GPIO21)
void enable_bridge_h();
void disable_bridge_h();

// Giro: dutyPercent en 0..100 (%). No habilita automaticamente el enable_pin;
// el usuario debe llamar a enable_bridge_h() antes de usar estos.
uint8_t bridge_turn_left(uint8_t dutyPercent);
uint8_t bridge_turn_right(uint8_t dutyPercent);

// Detiene cualquier salida PWM (poniendo duty a 0)
void bridge_stop();

// Lectura del estado de los finales de carrera (true si está activado)
bool bridge_limit_left_active();
bool bridge_limit_right_active();

struct HBridgeTaskConfig {
  bool log;
};

void taskBridgeTest(void* parameter);

#endif // H_BRIDGE_H
