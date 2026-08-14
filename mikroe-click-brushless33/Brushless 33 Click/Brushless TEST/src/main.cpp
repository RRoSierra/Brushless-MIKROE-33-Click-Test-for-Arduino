/****************************************************************************
*  firmware_bridge.ino
*  Intermediario de Comunicación Serial-I2C de alta velocidad para MCF8316A.
*  Actúa como un puente transparente entre la aplicación Python y el driver.
*  Placa: Arduino Nano (ATmega328P).
*  Pines lógicos:
*    PIN_SPEED   = 9  -> Control de velocidad PWM por Timer1 (Fast PWM, 5 kHz)
*    PIN_BRAKE   = 4  -> Control de freno por hardware (AN), activo alto
*    PIN_DIR     = 5  -> Control de dirección por hardware (RST), bajo=CCW, alto=CW
*    PIN_FAULT   = 6  -> Lectura física de nFAULT (INT), activo bajo
*    PIN_DRVOFF  = 10 -> Control de DRVOFF (CS), bajo = driver habilitado
****************************************************************************/

#include <Arduino.h>
#include <Wire.h>
#include "brushless33.h"

// Definición de pines físicos (mikroBUS en PCB_ATMega328P_5.pdf)
#define PIN_SPEED   9
#define PIN_BRAKE   4
#define PIN_DIR     5
#define PIN_FAULT   6
#define PIN_DRVOFF  10

static brushless33_t     motor_ctx;
static brushless33_cfg_t motor_cfg;
static bool              g_initialized = false;
static float             g_duty = 0.0f;
static uint8_t           g_dir = BRUSHLESS33_DIR_CW;
static bool              g_brake = false;
static bool              g_drvoff = false;

// Buffer de recepción serie
static char     g_buf[64];
static uint8_t  g_len = 0;

static void handle_command(char *line);
static char *skip_spaces(char *p);
static bool parse_hex_u32(const char *s, uint32_t *out);

void setup(void) {
    Serial.begin(115200);
    while (!Serial) { ; }
    
    // Configurar pines de hardware inmediatamente
    pinMode(PIN_FAULT, INPUT_PULLUP);
    pinMode(PIN_DRVOFF, OUTPUT);
    digitalWrite(PIN_DRVOFF, LOW); // Habilita el puente H por defecto
    
    // Inicializar configuración interna de pines
    brushless33_cfg_setup(&motor_cfg);
    motor_cfg.speed = PIN_SPEED;
    motor_cfg.brake = PIN_BRAKE;
    motor_cfg.dir = PIN_DIR;
    motor_cfg.fault = PIN_FAULT;
    motor_cfg.i2c_address = 0x60;
    motor_cfg.i2c_speed = BRUSHLESS33_I2C_FAST;
    motor_cfg.dev_pwm_freq = BRUSHLESS33_DEF_FREQ;
    
    Wire.begin();
    Wire.setClock(400000); // 400 kHz Fast Mode I2C
    
    if (brushless33_init(&motor_ctx, &motor_cfg) == BRUSHLESS33_OK) {
        g_initialized = true;
        brushless33_default_cfg(&motor_ctx);
        Serial.println(F("BRIDGE_READY"));
    } else {
        Serial.println(F("BRIDGE_ERROR_I2C"));
    }
}

void loop(void) {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            g_buf[g_len] = '\0';
            handle_command(g_buf);
            g_len = 0;
        } else if (g_len < (sizeof(g_buf) - 1)) {
            g_buf[g_len++] = c;
        }
    }
}

static void handle_command(char *line) {
    line = skip_spaces(line);
    if (*line == '\0') return;
    
    char cmd = line[0];
    
    // 1. Inicialización ('i')
    if (cmd == 'i' || cmd == 'I') {
        if (g_initialized) {
            Serial.println(F("INIT:1"));
        } else {
            if (brushless33_init(&motor_ctx, &motor_cfg) == BRUSHLESS33_OK) {
                g_initialized = true;
                brushless33_default_cfg(&motor_ctx);
                Serial.println(F("INIT:1"));
            } else {
                Serial.println(F("INIT:0"));
            }
        }
        return;
    }
    
    // 2. Lectura de Registros de 32 bits ('g <addr_hex>')
    if (cmd == 'g' || cmd == 'G') {
        char *arg = skip_spaces(line + 1);
        uint32_t addr = 0;
        if (parse_hex_u32(arg, &addr)) {
            uint32_t val = 0;
            if (brushless33_read_reg_32(&motor_ctx, addr, &val) == BRUSHLESS33_OK) {
                Serial.print(F("R "));
                Serial.print(addr, HEX);
                Serial.print(F(":"));
                if (val < 0x10000000ul) Serial.print('0');
                if (val < 0x1000000ul)  Serial.print('0');
                if (val < 0x100000ul)   Serial.print('0');
                if (val < 0x10000ul)    Serial.print('0');
                if (val < 0x1000ul)     Serial.print('0');
                if (val < 0x100ul)      Serial.print('0');
                if (val < 0x10ul)       Serial.print('0');
                Serial.println(val, HEX);
            } else {
                Serial.print(F("R "));
                Serial.print(addr, HEX);
                Serial.println(F(":ERR"));
            }
        } else {
            Serial.println(F("ERR_INVALID_ADDR"));
        }
        return;
    }
    
    // 3. Escritura de Registros de 32 bits ('w <addr_hex> <val_hex>')
    if (cmd == 'w' || cmd == 'W') {
        char *arg = skip_spaces(line + 1);
        char *space = strchr(arg, ' ');
        if (space) {
            *space = '\0';
            uint32_t addr = 0;
            uint32_t val = 0;
            if (parse_hex_u32(arg, &addr) && parse_hex_u32(space + 1, &val)) {
                if (brushless33_write_reg_32(&motor_ctx, addr, val) == BRUSHLESS33_OK) {
                    Serial.print(F("W "));
                    Serial.print(addr, HEX);
                    Serial.println(F(":OK"));
                } else {
                    Serial.print(F("W "));
                    Serial.print(addr, HEX);
                    Serial.println(F(":ERR"));
                }
            } else {
                Serial.println(F("ERR_PARSE"));
            }
        } else {
            Serial.println(F("ERR_USAGE"));
        }
        return;
    }
    
    // 4. Control de Duty Cycle PWM ('d <percent_float>')
    if (cmd == 'd' || cmd == 'D') {
        char *arg = skip_spaces(line + 1);
        float pct = atof(arg);
        if (pct < 0.0f) pct = 0.0f;
        if (pct > 100.0f) pct = 100.0f;
        g_duty = pct / 100.0f;
        brushless33_set_duty_cycle(&motor_ctx, g_duty);
        Serial.println(F("D:OK"));
        return;
    }
    
    // 5. Iniciar PWM de velocidad ('s')
    if (cmd == 's' || cmd == 'S') {
        brushless33_pwm_start(&motor_ctx);
        brushless33_set_duty_cycle(&motor_ctx, g_duty);
        Serial.println(F("S:OK"));
        return;
    }
    
    // 6. Detener PWM de velocidad ('x')
    if (cmd == 'x' || cmd == 'X') {
        brushless33_set_duty_cycle(&motor_ctx, 0.0f);
        brushless33_pwm_stop(&motor_ctx);
        Serial.println(F("X:OK"));
        return;
    }
    
    // 7. Cambiar sentido de giro físico ('f <0|1>')
    if (cmd == 'f' || cmd == 'F') {
        char *arg = skip_spaces(line + 1);
        uint8_t d_val = atoi(arg);
        g_dir = (d_val > 0) ? BRUSHLESS33_DIR_CW : BRUSHLESS33_DIR_CCW;
        brushless33_set_direction(&motor_ctx, g_dir);
        Serial.println(F("F:OK"));
        return;
    }
    
    // 8. Activar o liberar freno por hardware ('b <0|1>')
    if (cmd == 'b' || cmd == 'B') {
        char *arg = skip_spaces(line + 1);
        uint8_t b_val = atoi(arg);
        g_brake = (b_val > 0);
        if (g_brake) {
            brushless33_pull_brake(&motor_ctx);
        } else {
            brushless33_release_brake(&motor_ctx);
        }
        Serial.println(F("B:OK"));
        return;
    }
    
    // 9. Controlar pin DRVOFF ('o <0|1>')
    if (cmd == 'o' || cmd == 'O') {
        char *arg = skip_spaces(line + 1);
        uint8_t o_val = atoi(arg);
        g_drvoff = (o_val > 0);
        digitalWrite(PIN_DRVOFF, g_drvoff ? HIGH : LOW);
        Serial.println(F("O:OK"));
        return;
    }
    
    // 10. Leer estado físico de nFAULT ('p')
    if (cmd == 'p' || cmd == 'P') {
        uint8_t f_pin = brushless33_get_fault_pin(&motor_ctx);
        Serial.print(F("P:"));
        Serial.println(f_pin);
        return;
    }
    
    // 11. Sweep de telemetría de alta velocidad ('t')
    if (cmd == 't' || cmd == 'T') {
        uint32_t vm_val = 0;
        uint32_t cur_val = 0;
        uint32_t spd_val = 0;
        uint32_t state_val = 0;
        
        // Sweep de lectura I2C ultra-veloz de variables RAM
        brushless33_read_reg_32(&motor_ctx, BRUSHLESS33_RREG_ALG_VAR_VM_VOLTAGE, &vm_val);
        brushless33_read_reg_32(&motor_ctx, BRUSHLESS33_RREG_ALG_VAR_BUS_CURRENT, &cur_val);
        brushless33_read_reg_32(&motor_ctx, BRUSHLESS33_RREG_ALG_VAR_SPEED_FDBK, &spd_val);
        brushless33_read_reg_32(&motor_ctx, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &state_val);
        
        Serial.print(F("T "));
        Serial.print(vm_val, HEX); Serial.print(F(","));
        Serial.print(cur_val, HEX); Serial.print(F(","));
        Serial.print(spd_val, HEX); Serial.print(F(","));
        Serial.println(state_val, HEX);
        return;
    }
    
    // 12. Estado general resumido del puente ('?')
    if (cmd == '?') {
        Serial.print(F("STATUS duty=")); Serial.print(g_duty * 100.0f, 1);
        Serial.print(F(" dir=")); Serial.print(g_dir);
        Serial.print(F(" brake=")); Serial.print(g_brake);
        Serial.print(F(" drvoff=")); Serial.print(g_drvoff);
        Serial.print(F(" initialized=")); Serial.println(g_initialized);
        return;
    }
    
    Serial.println(F("ERR_UNKNOWN_CMD"));
}

static char *skip_spaces(char *p) {
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static bool parse_hex_u32(const char *s, uint32_t *out) {
    if (!s || !*s) return false;
    uint32_t val = 0;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
    }
    while (*s) {
        char c = *s;
        uint8_t nib;
        if (c >= '0' && c <= '9')      nib = c - '0';
        else if (c >= 'a' && c <= 'f') nib = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') nib = c - 'A' + 10;
        else if (c == ' ' || c == '\t') break;
        else return false;
        val = (val << 4) | nib;
        s++;
    }
    *out = val;
    return true;
}