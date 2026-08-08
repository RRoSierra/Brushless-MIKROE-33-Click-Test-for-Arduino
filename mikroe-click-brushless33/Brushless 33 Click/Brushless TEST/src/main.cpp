/*!
 *  @file main-v2.cpp
 *  @brief Código principal de control y depuración UART definitivo (v3.0.0) para el módulo 
 *  Brushless 33 Click (MCF8316A) de MikroElektronika con ATmega328P (Arduino Nano).
 *  @details Optimizado y corregido de forma definitiva para evitar el fallo por falta de inicialización 
 *  de hardware en setup(), resolver bloqueos lógicos del MPET en MOTOR_BRAKE (0x11), corregir lecturas 
 *  IQ de telemetría (frecuencias, voltajes y corrientes) e incorporar watchdog I2C de reconexión.
 */

#include <Arduino.h>
#include <stdlib.h>
#include <ctype.h>
#include "brushless33.h"

// ============================================================================
// ASIGNACIÓN DE PINES (Esquemático PCB_ATMega328P_5.pdf y Estándar mikroBUS)
// ============================================================================
#define PIN_SPEED   9    // PWM de velocidad proveniente de OCR1A (Timer1) hacia SPEED/WAKE del MCF8316A
#define PIN_BRAKE   4    // Pin BRAKE de hardware (AN en MikroBUS) - Activo Alto
#define PIN_DIR     5    // Pin DIR de hardware (RST en MikroBUS) - Bajo=CCW, Alto=CW
#define PIN_FAULT   6    // Pin nFAULT de hardware (INT en MikroBUS) - Entrada con Pull-up, Activo Bajo
#define PIN_DRVOFF  10   // Pin DRVOFF de hardware (CS en MikroBUS) - Poner en LOW para habilitar salidas H-Bridge

// ============================================================================
// PARÁMETROS MECÁNICOS Y ELÉCTRICOS DE OPERACIÓN
// ============================================================================
#define POLE_PAIRS  7    // Número de pares de polos del motor de 930KV (14 polos físicos / 2)
#define WAKE_DUTY   0.10f // Ciclo de trabajo de despertar recomendado por MikroE (10%)
#define RAMP_MS     8000UL // Rampa por defecto de arranque (0% -> 100% en 8 segundos)
#define RAMP_DOWN_MS 3000UL // Rampa por defecto de parada (100% -> 0% en 3 segundos)

// ============================================================================
// PARÁMETROS DE CONEXIÓN I2C ROBUSTA (Detección y watchdog automático)
// ============================================================================
#define WAKE_MS          100UL   // Duración del pulso PWM de despertar del MCF8316A
#define WAKE_DUTY_HIGH   0.5f    // Duty del pulso de despertar (50% garantiza que salga de sleep)
#define CONNECT_ATTEMPTS 5       // Intentos de despertar+probe por ciclo de conexión
#define RECONNECT_CHECK_MS 2000UL // Cada cuánto el watchdog verifica el enlace I2C en loop()
#define CONNECT_RETRY_DELAY_MS 300UL // Pausa entre intentos de conexión fallidos

// Instancia del controlador
static brushless33_t brushless;

// Variables de estado del menú y control local
static bool motor_running = false;
static bool ramp_active = false;
static float cur_duty = 0.0f;
static float ramp_from = 0.0f;
static float ramp_to = 0.0f;
static unsigned long ramp_start_ms = 0;
static unsigned long ramp_duration_ms = 0;
static bool dir_cw = true;
static bool brake_on = false;
static bool tele_stream = false;         // Bandera de transmisión de telemetría continua (Serial Plotter)
static unsigned long last_tele_ms = 0;

// Estado del enlace I2C con el MCF8316A (mantenido por el watchdog de loop())
static bool chip_ok = false;
static unsigned long last_check_ms = 0;

// Declaración de prototipos de funciones auxiliares
static void print_help(void);
static void print_status(void);
static void print_telemetry(void);
static void print_system_info(void);
static void print_faults(void);
static void run_mpet_calibration(void);
static void save_config_to_eeprom(void);
static void write_manual_resistance(uint8_t res_code);
static void write_manual_inductance(uint8_t ind_code);
static void write_manual_bemf(uint8_t bemf_code);
static void configure_max_speed_rpm(uint32_t rpm_target);
static void start_motor(void);
static void stop_motor(void);
static void begin_ramp(float from, float to, unsigned long duration_ms);
static void decode_gate_faults(uint32_t gate);
static void decode_controller_faults(uint32_t controller);
static void wake_chip(void);
static bool chip_probe(void);
static bool connect_chip(bool apply_default_cfg);

// ============================================================================
// INICIALIZACIÓN Y CONFIGURACIÓN DEL SISTEMA
// ============================================================================
void setup(void) {
    // Configuración del puerto serie de diagnóstico a alta velocidad (115200 baudios)
    Serial.begin(115200);
    while (!Serial); // Esperar conexión en placas con USB nativo
    delay(200);

    Serial.println(F("\n========================================================"));
    Serial.println(F("||   SISTEMA DE CONTROL DE RESONANCIA DE CUERDA       ||"));
    Serial.println(F("||        DRIVER MCF8316A - BRUSHLESS 33 CLICK        ||"));
    Serial.println(F("========================================================"));

    // 1. Inicializar pines lógicos críticos locales
    pinMode(PIN_FAULT, INPUT_PULLUP);
    pinMode(PIN_DRVOFF, OUTPUT);
    digitalWrite(PIN_DRVOFF, LOW); // ¡CRÍTICO! Habilitar compuertas del puente H de potencia
    
    pinMode(PIN_BRAKE, OUTPUT);
    digitalWrite(PIN_BRAKE, LOW);  // Freno desactivado por defecto
    
    pinMode(PIN_DIR, OUTPUT);
    digitalWrite(PIN_DIR, HIGH);   // Dirección CW por defecto

    // 2. Inicializar biblioteca Wire para comunicaciones I2C
    Wire.begin();
    Wire.setClock(400000); // Forzar comunicación I2C rápida a 400 kHz

    // 3. Configurar objeto de inicialización de la biblioteca
    brushless33_cfg_t cfg;
    brushless33_cfg_setup(&cfg);
    cfg.speed = PIN_SPEED;
    cfg.brake = PIN_BRAKE;
    cfg.dir = PIN_DIR;
    cfg.fault = PIN_FAULT;
    cfg.i2c_address = 0x60; // Dirección I2C predeterminada del chip MCF8316A en Brushless 33 Click

    // 4. Intentar inicializar la comunicación y estructura de control del driver
    if (brushless33_init(&brushless, &cfg) == BRUSHLESS33_OK) {
        Serial.println(F("Estructura del controlador inicializada correctamente."));
    } else {
        Serial.println(F("¡Aviso! Falló la inicialización local del driver (verificar pines)."));
    }

    // 5. Lanzar primer ciclo de conexión con reintentos
    Serial.println(F("Conectando con el MCF8316A (despertar + probe I2C)..."));
    if (connect_chip(true)) {
        chip_ok = true;
        Serial.println(F(">> MCF8316A CONECTADO y configurado con parámetros por defecto."));
    } else {
        chip_ok = false;
        Serial.println(F("¡Aviso! Chip no responde en el arranque. El watchdog intentará reconectar en loop()."));
    }

    print_help();
}

// ============================================================================
// BUCLE DE EJECUCIÓN PRINCIPAL (Máquina de rampa y procesamiento de comandos)
// ============================================================================
void loop(void) {
    // 0. Watchdog de conexión I2C: detecta pérdida del enlace y reconecta de forma automática
    if (millis() - last_check_ms >= RECONNECT_CHECK_MS) {
        last_check_ms = millis();
        if (chip_ok) {
            if (!chip_probe()) {
                chip_ok = false;
                Serial.println(F("!! Conexión I2C PERDIDA. Deteniendo motor y entrando a modo reconexión..."));
                motor_running = false;
                ramp_active = false;
                cur_duty = 0.0f;
                brushless33_set_duty_cycle(&brushless, 0.0f);
            }
        } else {
            if (connect_chip(true)) {
                chip_ok = true;
                Serial.println(F(">> MCF8316A RECONECTADO y reconfigurado."));
            } else {
                Serial.println(F(".. Reintento de conexión fallido; se seguirá intentando en 2 segundos."));
            }
        }
    }

    // 1. Procesar rampa de velocidad activa
    if (ramp_active) {
        unsigned long elapsed = millis() - ramp_start_ms;
        if (elapsed >= ramp_duration_ms) {
            cur_duty = ramp_to;
            ramp_active = false;
            if (cur_duty == 0.0f) {
                motor_running = false;
            }
            Serial.print(F(" -> Rampa completada. Duty objetivo: "));
            Serial.print((int)(cur_duty * 100.0f));
            Serial.println(F(" %"));
        } else {
            float progress = (float)elapsed / (float)ramp_duration_ms;
            cur_duty = ramp_from + (ramp_to - ramp_from) * progress;
        }
        brushless33_set_duty_cycle(&brushless, cur_duty);
    }

    // 2. Transmitir telemetría de forma continua si el streaming está activo (ej: Serial Plotter)
    if (tele_stream && chip_ok && (millis() - last_tele_ms >= 100)) {
        last_tele_ms = millis();
        // Formato CSV compacto compatible con el Serial Plotter de Arduino IDE:
        // RPM_fdbk, Voltaje_Vm, Corriente_mA
        float i_bus = brushless33_read_bus_current(&brushless);
        float v_bus = brushless33_read_vm_voltage(&brushless);
        uint32_t speed = brushless33_read_speed_rpm(&brushless);
        
        Serial.print(speed); Serial.print(F(","));
        Serial.print(v_bus, 2); Serial.print(F(","));
        Serial.println(i_bus * 1000.0f, 1); // Expresado en mA para mejor visualización
    }

    // 3. Manejo de lectura serie de comandos UART
    static char cmd_buf[24];
    static uint8_t cmd_len = 0;

    while (Serial.available() > 0) {
        char ch = Serial.read();
        if (ch == '\n' || ch == '\r') {
            if (cmd_len > 0) {
                cmd_buf[cmd_len] = '\0';
                
                // Procesar el comando UART ingresado
                char c = tolower((unsigned char)cmd_buf[0]);
                char *end_ptr;
                
                // Analizar si el comando tiene datos numéricos / hexadecimales asociados
                long val_dec = strtol(cmd_buf + 1, &end_ptr, 10);
                long val_hex = strtol(cmd_buf + 1, &end_ptr, 16);

                switch (c) {
                    case 'h':
                        print_help();
                        break;
                    case '1':
                        start_motor();
                        break;
                    case '0':
                        stop_motor();
                        break;
                    case 'd': // Duty ciclo directo (ejemplo: d25)
                        if (val_dec >= 0 && val_dec <= 100) {
                            ramp_active = false;
                            cur_duty = (float)val_dec / 100.0f;
                            brushless33_set_duty_cycle(&brushless, cur_duty);
                            motor_running = (cur_duty > 0.0f);
                            Serial.print(F("Fijando Duty directo a: "));
                            Serial.print(val_dec);
                            Serial.println(F("%"));
                        } else {
                            Serial.println(F("Error: El duty cycle debe estar entre 0 y 100 (ej: d45)"));
                        }
                        break;
                    case 'r': // Rampa de velocidad (ejemplo: r50)
                        if (val_dec >= 0 && val_dec <= 100) {
                            float target = (float)val_dec / 100.0f;
                            Serial.print(F("Iniciando rampa desde "));
                            Serial.print((int)(cur_duty * 100.0f));
                            Serial.print(F("% hacia "));
                            Serial.print(val_dec);
                            Serial.println(F("% en 5 segundos..."));
                            begin_ramp(cur_duty, target, 5000UL);
                            motor_running = true;
                        } else {
                            Serial.println(F("Error: Parámetro de rampa incorrecto (ej: r50)"));
                        }
                        break;
                    case 'w':
                        dir_cw = true;
                        brushless33_set_direction(&brushless, BRUSHLESS33_DIR_CW);
                        Serial.println(F("Dirección cambiada a Horario (CW)."));
                        break;
                    case 'c':
                        dir_cw = false;
                        brushless33_set_direction(&brushless, BRUSHLESS33_DIR_CCW);
                        Serial.println(F("Dirección cambiada a Antihorario (CCW)."));
                        break;
                    case 'b':
                        brake_on = !brake_on;
                        if (brake_on) {
                            digitalWrite(PIN_BRAKE, HIGH);
                            Serial.println(F("FRENO DE HARDWARE ACTIVADO (Short-Circuit)."));
                        } else {
                            digitalWrite(PIN_BRAKE, LOW);
                            Serial.println(F("Freno de hardware liberado."));
                        }
                        break;
                    case 'f':
                        print_faults();
                        break;
                    case 'x':
                        if (chip_ok) {
                            brushless33_clear_fault(&brushless);
                            Serial.println(F("Registros de falla limpiados. Pin nFAULT restablecido."));
                        } else {
                            Serial.println(F("[AVISO] Chip desconectado, no se pueden limpiar fallas."));
                        }
                        break;
                    case 'm':
                        run_mpet_calibration();
                        break;
                    case 'e':
                        save_config_to_eeprom();
                        break;
                    case 't':
                        print_telemetry();
                        break;
                    case 'p':
                        tele_stream = !tele_stream;
                        if (tele_stream) {
                            Serial.println(F("Streaming de telemetría continuo activo."));
                            Serial.println(F("Formato: [RPM_Mecanico], [Voltaje_Vm(V)], [Corriente_Ibus(mA)]"));
                        } else {
                            Serial.println(F("Streaming de telemetría detenido."));
                        }
                        break;
                    case 'i':
                        print_system_info();
                        break;
                    case 's':
                        print_status();
                        break;
                    case 'z': // Forzar reconexión manual I2C
                        Serial.println(F("Forzando reconexión manual I2C..."));
                        chip_ok = connect_chip(true);
                        if (chip_ok) {
                            Serial.println(F(">> CONEXIÓN EXITOSA. Chip activo."));
                        } else {
                            Serial.println(F(">> FALLO en reconexión manual."));
                        }
                        break;
                    case 'g': // Leer registro directo de 32 bits (ej: g80)
                        if (cmd_len > 1) {
                            uint32_t reg_val = 0;
                            err_t e = brushless33_read_reg_32(&brushless, val_hex, &reg_val);
                            Serial.print(F("Registro 0x")); Serial.print(val_hex, HEX);
                            if (e == BRUSHLESS33_OK) {
                                Serial.print(F(" = 0x")); Serial.println(reg_val, HEX);
                            } else {
                                Serial.println(F(" -> ¡ERROR DE LECTURA I2C!"));
                            }
                        }
                        break;
                    case 'v': // Configurar MAX_SPEED en RPM mecánicas (ejemplo: v3500)
                        if (val_dec > 0) {
                            configure_max_speed_rpm((uint32_t)val_dec);
                        } else {
                            Serial.println(F("Error: Escribe un valor de RPM válido (ej: v2500)"));
                        }
                        break;
                    default:
                        // Procesar accesos rápidos de configuración manual si la primera letra es mayúscula
                        char c_upper = cmd_buf[0];
                        if (c_upper == 'R') {
                            write_manual_resistance((uint8_t)val_hex);
                        } else if (c_upper == 'L') {
                            write_manual_inductance((uint8_t)val_hex);
                        } else if (c_upper == 'K') {
                            write_manual_bemf((uint8_t)val_hex);
                        } else {
                            Serial.println(F("Comando desconocido. Envía 'h' para ayuda."));
                        }
                        break;
                }
                cmd_len = 0;
            }
        } else if (cmd_len < sizeof(cmd_buf) - 1) {
            cmd_buf[cmd_len++] = ch;
        }
    }
}

// ============================================================================
// GESTIÓN DE CONEXIÓN I2C (Despertar, detección y watchdog automático)
// ============================================================================
static void wake_chip(void) {
    // Generar un pulso PWM en el pin SPEED para sacar al driver del modo Sleep/Standby
    // El chip requiere VSPEED > VDIG_IH durante un tiempo mínimo tWAKE de 3-5 ms
    brushless33_set_duty_cycle(&brushless, WAKE_DUTY_HIGH);
    brushless33_pwm_start(&brushless);
    delay(WAKE_MS);
    brushless33_set_duty_cycle(&brushless, 0.0f);
    delay(20); 
}

static bool chip_probe(void) {
    uint32_t val = 0;
    // Intentamos leer un registro de configuración básico (ISD_CONFIG) para validar direccionamiento I2C
    return brushless33_read_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, &val) == BRUSHLESS33_OK;
}

static bool connect_chip(bool apply_default_cfg) {
    int attempt;
    for (attempt = 1; attempt <= CONNECT_ATTEMPTS; attempt++) {
        wake_chip();
        if (!chip_probe()) {
            Serial.print(F("  Intento "));
            Serial.print(attempt);
            Serial.println(F(": chip no responde (dormido o sin alimentación)."));
            delay(CONNECT_RETRY_DELAY_MS);
            continue;
        }

        // Si el chip responde, aplicamos la configuración por defecto
        if (apply_default_cfg) {
            if (brushless33_default_cfg(&brushless) != BRUSHLESS33_OK || !chip_probe()) {
                Serial.print(F("  Intento "));
                Serial.print(attempt);
                Serial.println(F(": default_cfg falló la verificación; reintentando..."));
                delay(CONNECT_RETRY_DELAY_MS);
                continue;
            }
        }
        return true; // Conexión y configuración completadas con éxito
    }
    return false; // El chip falló todos los reintentos
}

// ============================================================================
// CONTROL DE ARRANQUE / PARADA Y MÁQUINA DE RAMPA
// ============================================================================
static void begin_ramp(float from, float to, unsigned long duration_ms) {
    ramp_from = from;
    ramp_to = to;
    ramp_duration_ms = duration_ms;
    ramp_start_ms = millis();
    ramp_active = true;
}

static void start_motor(void) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] No se puede arrancar el motor porque el chip no responde por I2C."));
        return;
    }
    if (motor_running) {
        Serial.println(F("El motor ya se encuentra en marcha."));
        return;
    }
    // Si el duty actual es 0, aplicar primero el ciclo de despertar lúdico
    if (cur_duty == 0.0f) {
        brushless33_set_duty_cycle(&brushless, WAKE_DUTY);
        cur_duty = WAKE_DUTY;
        delay(300); // Tiempo para que el chip salga de sleep de forma estable
    }
    Serial.println(F("Arrancando motor: rampa inicial suave hacia 100% en 8 segundos."));
    begin_ramp(cur_duty, 1.0f, RAMP_MS);
    motor_running = true;
}

static void stop_motor(void) {
    if (!motor_running && cur_duty == 0.0f) {
        Serial.println(F("El motor ya se encuentra detenido."));
        return;
    }
    Serial.println(F("Deteniendo motor: desaceleración progresiva hacia 0% en 3 segundos."));
    begin_ramp(cur_duty, 0.0f, RAMP_DOWN_MS);
}

// ============================================================================
// EJECUCIÓN DEL MPET DE FORMA SECTORIZADA Y TOLERANTE A RUIDO (SOLUCIÓN PROYECTO)
// ============================================================================
static void run_mpet_calibration(void) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] No se puede calibrar porque el chip está desconectado."));
        return;
    }

    Serial.println(F("\n========================================================"));
    Serial.println(F("||      INICIANDO AUTO-CALIBRACION SENSORLESS MPET     ||"));
    Serial.println(F("========================================================"));
    Serial.println(F("[ADVERTENCIA] Quita la cuerda o carga mecánica del eje del motor."));
    Serial.println(F("El motor debe girar libre para medir la constante Back-EMF."));
    delay(2000);

    // 1. Asegurar la tracción desactivada, rampa en pausa y limpieza de fallas previas
    ramp_active = false;
    brushless33_set_duty_cycle(&brushless, 0.0f);
    digitalWrite(PIN_BRAKE, LOW);
    digitalWrite(PIN_DRVOFF, LOW); // Habilitar puente H por hardware
    delay(200);

    brushless33_clear_fault(&brushless);
    delay(100);

    // 2. Comprobar que no haya fallas de hardware bloqueantes activas (ej: bomba de carga baja, undervoltage)
    uint32_t gate_flt = 0, ctrl_flt = 0;
    brushless33_read_fault(&brushless, &gate_flt, &ctrl_flt);
    if (gate_flt != 0 || ctrl_flt != 0) {
        Serial.println(F("[FALLO] Hay protecciones activas en el chip. No se puede iniciar MPET."));
        print_faults();
        return;
    }

    // 3. Comprobar si MAX_SPEED ya está programado en CLOSED_LOOP4 (0x8E). 
    // Si vale 0, lo fijamos por seguridad a 1000 Hz eléctricos (1000 * 6 = 6000 = 0x1770) para evitar división por cero.
    uint32_t cl4_val = 0;
    brushless33_read_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4_val);
    if ((cl4_val & 0x3FFF) == 0) {
        Serial.println(F("MAX_SPEED no estaba configurado. Sintonizando límite a 1000 Hz eléctricos (0x1770)."));
        brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, 0x00001770ul);
        delay(50);
    }

    // 4. Modificar temporalmente ISD_CONFIG (0x80) para desensibilizar la detección de parada (STAT_DETECT_THR = 7h)
    // Esto previene que el estimador ruidoso en reposo (111 RPM fantasmas) deje al motor estancado en MOTOR_BRAKE (0x11).
    uint32_t isd_tolerant = 0x74610CEEul; 
    brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, isd_tolerant);
    delay(50);

    // 5. Configurar rampa suave personalizada de MPET Ke en INT_ALGO_1 y activar MPET_KE_MEAS_PARAMETER_SELECT en INT_ALGO_2
    // Esto asegura aceleración progresiva y alta potencia de torque para motores outrunner.
    brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_1, 0x2433441Dul); // Slew rate 2Hz/s, Open loop Current 5A
    delay(50);
    brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_2, 0x000001A9ul); // Habilitar parámetros de calibración personalizados
    delay(50);

    // 6. Lanzar la rutina de auto-medición offline en el registro ALGO_CTRL2 (0xEE)
    // Bits activados: MPET_CMD(5), MPET_R(4), MPET_L(3), MPET_KE(2), MPET_MECH(1), MPET_WRITE_SHADOW(0) = 0x3F
    uint32_t mpet_cmd = 0x0000003Ful;
    if (brushless33_write_reg_32(&brushless, BRUSHLESS33_RREG_ALG_CTRL_ALGO_CTRL2, mpet_cmd) != BRUSHLESS33_OK) {
        Serial.println(F("[FALLO] No se pudo enviar el comando MPET por bus I2C. Abortando."));
        return;
    }

    // 7. Establecer un comando de PWM inicial de velocidad moderada (15%) para el arranque de rampa de BEMF
    brushless33_set_duty_cycle(&brushless, 0.15f);
    delay(300); // Retardo crítico para permitir que la máquina de estados del chip transicione fuera de IDLE

    // 8. Bucle activo de monitoreo leyendo el registro ALGORITHM_STATE (0x210)
    uint32_t state_reg = 0;
    unsigned long start_time = millis();
    const unsigned long timeout_ms = 25000; // La rutina toma de 8 a 15 segundos normalmente
    bool success = false;

    Serial.println(F("Monitoreando secuencia de calibración en tiempo real:"));
    while (millis() - start_time < timeout_ms) {
        if (brushless33_read_reg_32(&brushless, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &state_reg) == BRUSHLESS33_OK) {
            uint16_t current_state = (uint16_t)(state_reg & 0xFFFF);
            
            Serial.print(F(" -> Estado del chip: 0x"));
            Serial.print(current_state, HEX);

            if (current_state == 0x11) {
                Serial.println(F(" [FRENADO ACTIVO] Alineando y asegurando reposo del motor..."));
            } else if (current_state == 0x13) {
                Serial.println(F(" [MEDICION DE R Y L] Inyectando pulsos a bobinas..."));
            } else if (current_state == 0x14) {
                Serial.println(F(" [MEDICION DE KE] Acelerando en lazo abierto para estimar Back-EMF..."));
            } else if (current_state == 0x17) {
                Serial.println(F("\\n -> [COMPLETADO] ¡Auto-calibración MPET exitosa!"));
                success = true;
                break;
            } else if (current_state == 0x18) {
                Serial.println(F("\\n -> [FALLO] El algoritmo de calibración reportó MPET_FAULT."));
                break;
            } else {
                Serial.println(F(" [Procesando...]"));
            }
        }
        delay(500); // Intervalo de muestreo prudente para evitar sobrecargar bus I2C
    }

    // Apagar la excitación del motor al finalizar la prueba
    brushless33_set_duty_cycle(&brushless, 0.0f);
    motor_running = false;

    if (!success) {
        Serial.println(F("\n[ERROR] El proceso MPET expiró o falló por pérdida de sincronía."));
        print_faults();
        return;
    }

    // 9. Extraer e imprimir los parámetros calculados y aplicados en MTR_PARAMS (0xE6)
    uint32_t params_reg = 0;
    if (brushless33_read_reg_32(&brushless, BRUSHLESS33_RREG_SYS_STATUS_MTR_PARAMS, &params_reg) == BRUSHLESS33_OK) {
        uint8_t r_idx = (uint8_t)((params_reg >> 24) & 0xFF);
        uint8_t ke_idx = (uint8_t)((params_reg >> 16) & 0xFF);
        uint8_t l_idx = (uint8_t)((params_reg >> 8) & 0xFF);

        Serial.println(F("\n=== RESULTADOS DE PARAMETROS ESTIMADOS ==="));
        Serial.print(F(" Resistencia de Fase (MOTOR_RES):       0x")); Serial.print(r_idx, HEX); Serial.println(F(" (Ver Tabla 7-2 del Datasheet)"));
        Serial.print(F(" Inductancia de Fase (MOTOR_IND):       0x")); Serial.print(l_idx, HEX); Serial.println(F(" (Ver Tabla 7-3 del Datasheet)"));
        Serial.print(F(" Constante de Generación (MOTOR_BEMF):  0x")); Serial.print(ke_idx, HEX); Serial.println(F(" (Ver Tabla 7-4 del Datasheet)"));
        Serial.println(F("=========================================="));
        Serial.println(F("Puedes guardar estos valores en la EEPROM física con el comando 'e'."));
    }
}

// ============================================================================
// FUNCIONES AUXILIARES DE TELEMETRÍA Y CONTROL
// ============================================================================
static void print_telemetry(void) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado, telemetría no disponible."));
        return;
    }
    float i_bus = brushless33_read_bus_current(&brushless);
    float v_bus = brushless33_read_vm_voltage(&brushless);
    uint32_t speed = brushless33_read_speed_rpm(&brushless);

    Serial.println(F("\n=== TELEMETRIA EN TIEMPO REAL ==="));
    Serial.print(F(" Voltaje de entrada de potencia (Vm):   ")); Serial.print(v_bus, 2); Serial.println(F(" V"));
    Serial.print(F(" Corriente medida de bus (Ibus):        ")); Serial.print(i_bus, 3); Serial.println(F(" A"));
    Serial.print(F(" Velocidad de rotación mecánica:        ")); Serial.print(speed); Serial.println(F(" RPM"));
    Serial.println(F("================================="));
}

static void print_status(void) {
    Serial.println(F("\n=== ESTADO LOCAL DEL ARDUINO ==="));
    Serial.print(F("  Conexión I2C Chip: ")); Serial.println(chip_ok ? F("ONLINE / OK") : F("OFFLINE / DESCONECTADO"));
    Serial.print(F("  Motor en Marcha:   ")); Serial.println(motor_running ? F("SI") : F("NO"));
    Serial.print(F("  Duty Cycle PWM:    ")); Serial.print((int)(cur_duty * 100.0f)); Serial.println(F(" %"));
    Serial.print(F("  Sentido de Giro:   ")); Serial.println(dir_cw ? F("CW (Horario)") : F("CCW (Antihorario)"));
    Serial.print(F("  Estado del Freno:  ")); Serial.println(brake_on ? F("ACTIVADO (Brake ON)") : F("Liberado (OFF)"));
    Serial.print(F("  Señal nFAULT Pin:  ")); Serial.println(brushless33_get_fault_pin(&brushless) ? F("ALTO (Correcto / OK)") : F("BAJO (¡FALLA ACTIVA DETECTADA!)"));
    Serial.print(F("  Señal DRVOFF Pin:  ")); Serial.println(digitalRead(PIN_DRVOFF) ? F("ALTO (Mosfets bloqueados en Hi-Z)") : F("BAJO (Driver habilitado y listo)"));
}

static void print_system_info(void) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado."));
        return;
    }
    uint32_t algo_status = 0, mtr_params = 0, mpet_status = 0;
    
    brushless33_read_reg_32(&brushless, BRUSHLESS33_RREG_SYS_STATUS_ALGO, &algo_status);
    brushless33_read_reg_32(&brushless, BRUSHLESS33_RREG_SYS_STATUS_MTR_PARAMS, &mtr_params);
    brushless33_read_reg_32(&brushless, BRUSHLESS33_RREG_SYS_STATUS_ALGO_MPET, &mpet_status);

    uint8_t duty_cmd = (uint8_t)(algo_status & 0xFF);
    uint8_t volt_mag = (uint8_t)((algo_status >> 16) & 0xFF);

    Serial.println(F("\n=== INFORMACION DETALLADA DEL MCF8316A ==="));
    Serial.print(F("  ALGO_STATUS:  0x")); Serial.print(algo_status, HEX);
    Serial.print(F(" -> DUTY_CMD = ")); Serial.print(duty_cmd);
    Serial.print(F(" %, VOLT_MAG = ")); Serial.print((int)((volt_mag * 100.0f) / 255.0f)); Serial.println(F(" %"));

    Serial.print(F("  MTR_PARAMS:   0x")); Serial.print(mtr_params, HEX);
    Serial.print(F(" -> R = 0x")); Serial.print((uint8_t)((mtr_params >> 24) & 0xFF), HEX);
    Serial.print(F(", BEMF = 0x")); Serial.print((uint8_t)((mtr_params >> 16) & 0xFF), HEX);
    Serial.print(F(", L = 0x")); Serial.println((uint8_t)((mtr_params >> 8) & 0xFF), HEX);

    Serial.print(F("  MPET_STATUS:  0x")); Serial.print(mpet_status, HEX);
    Serial.print(F(" -> R_Done = ")); Serial.print((mpet_status >> 31) & 0x01);
    Serial.print(F(", L_Done = ")); Serial.print((mpet_status >> 30) & 0x01);
    Serial.print(F(", Ke_Done = ")); Serial.println((mpet_status >> 29) & 0x01);
    Serial.println(F("=========================================="));
}

static void print_faults(void) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado, no se pueden leer registros de falla."));
        return;
    }
    uint32_t gate = 0;
    uint32_t controller = 0;
    brushless33_read_fault(&brushless, &gate, &controller);

    Serial.println(F("\n================ REGISTROS DE FALLA DE CHIP ================"));
    Serial.print(F(" Registro GATE DRIVER FAULT (0xE0): 0x")); Serial.println(gate, HEX);
    decode_gate_faults(gate);

    Serial.print(F(" Registro CONTROLLER FAULT (0xE2):  0x")); Serial.println(controller, HEX);
    decode_controller_faults(controller);
    Serial.println(F("============================================================"));
}

static void save_config_to_eeprom(void) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado."));
        return;
    }
    Serial.println(F("\n=== Grabar registros shadow a la memoria EEPROM ==="));
    // Escribir la clave de acceso de 32 bits en DEV_CTRL (0xEA)
    err_t err = brushless33_write_reg_32(&brushless, BRUSHLESS33_RREG_DEV_CTRL, 0x8A500000ul);
    if (err == BRUSHLESS33_OK) {
        Serial.println(F("Comando I2C de grabación enviado. Esperando 100 milisegundos..."));
        delay(100);
        Serial.println(F("¡Felicidades! Los parámetros de FOC quedaron sintonizados de forma definitiva."));
    } else {
        Serial.println(F("[ERROR] I2C NACK o falla de comunicación de bus al programar."));
    }
}

// Configuración de la velocidad máxima en Hz eléctricos basándose en las RPM mecánicas solicitadas
static void configure_max_speed_rpm(uint32_t rpm_target) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado."));
        return;
    }
    Serial.print(F("\nSintonizando velocidad mecánica máxima a: ")); Serial.print(rpm_target); Serial.println(F(" RPM."));
    
    // Convertir RPM a Hz eléctricos: Hz = (RPM / 60) * POLE_PAIRS
    float speed_hz = ((float)rpm_target / 60.0f) * (float)POLE_PAIRS;
    Serial.print(F("Equivale a una frecuencia eléctrica de: ")); Serial.print(speed_hz, 2); Serial.println(F(" Hz."));

    // LSB de MAX_SPEED = 1/6 Hz. Así que el valor de registro es Hz * 6.
    uint32_t reg_val = (uint32_t)(speed_hz * 6.0f);
    if (reg_val > 0x3FFF) reg_val = 0x3FFF; // Truncar al valor máximo del registro de 14 bits

    uint32_t cl4_val = 0;
    if (brushless33_read_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4_val) == BRUSHLESS33_OK) {
        cl4_val &= ~0x3FFFul; // limpiar bits 13-0
        cl4_val |= reg_val;   // inyectar nuevo valor
        if (brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, cl4_val) == BRUSHLESS33_OK) {
            Serial.print(F("Éxito. CLOSED_LOOP4 (MAX_SPEED) configurado con valor de registro: 0x"));
            Serial.println(reg_val, HEX);
        }
    }
}

// Métodos de inserción manual para FOC Avanzado
static void write_manual_resistance(uint8_t res_code) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado."));
        return;
    }
    uint32_t cl2_val = 0;
    if (brushless33_read_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2_val) == BRUSHLESS33_OK) {
        cl2_val &= ~(0xFFul << 8); // limpiar bits 15-8
        cl2_val |= ((uint32_t)res_code << 8); 
        if (brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, cl2_val) == BRUSHLESS33_OK) {
            Serial.print(F("MOTOR_RES manual inyectado a shadow: 0x")); Serial.println(res_code, HEX);
        }
    }
}

static void write_manual_inductance(uint8_t ind_code) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado."));
        return;
    }
    uint32_t cl2_val = 0;
    if (brushless33_read_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2_val) == BRUSHLESS33_OK) {
        cl2_val &= ~0xFFul; // limpiar bits 7-0
        cl2_val |= (uint32_t)ind_code;
        if (brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, cl2_val) == BRUSHLESS33_OK) {
            Serial.print(F("MOTOR_IND manual inyectado a shadow: 0x")); Serial.println(ind_code, HEX);
        }
    }
}

static void write_manual_bemf(uint8_t bemf_code) {
    if (!chip_ok) {
        Serial.println(F("[ERROR] Chip desconectado."));
        return;
    }
    uint32_t cl3_val = 0;
    if (brushless33_read_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3_val) == BRUSHLESS33_OK) {
        cl3_val &= ~(0xFFul << 23); // limpiar bits 30-23
        cl3_val |= ((uint32_t)bemf_code << 23);
        if (brushless33_write_reg_32(&brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, cl3_val) == BRUSHLESS33_OK) {
            Serial.print(F("MOTOR_BEMF_CONST manual inyectado a shadow: 0x")); Serial.println(bemf_code, HEX);
        }
    }
}

static void decode_gate_faults(uint32_t gate) {
    if (gate == 0) {
        Serial.println(F("  [GATE DRIVER] Sin fallas activas."));
        return;
    }
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_DRIVER_FLT) Serial.println(F("   DRIVER_FLT: Falla general del driver de compuertas"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BK_FLT)     Serial.println(F("   BK_FLT: Falla del regulador buck"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP)        Serial.println(F("   OCP: Sobrecorriente de fase"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_NPOR)       Serial.println(F("   NPOR: Reset por bajo voltaje de alimentación"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OVP)        Serial.println(F("   OVP: Sobrevoltaje de bus"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OT)         Serial.println(F("   OT: Sobretemperatura (145°C)"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OTW)        Serial.println(F("   OTW: Aviso de temperatura alta"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_TSD)        Serial.println(F("   TSD: Apagado por temperatura"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HC)     Serial.println(F("   OCP_HC: Sobrecorriente high-side C"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LC)     Serial.println(F("   OCP_LC: Sobrecorriente low-side C"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HB)     Serial.println(F("   OCP_HB: Sobrecorriente high-side B"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LB)     Serial.println(F("   OCP_LB: Sobrecorriente low-side B"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HA)     Serial.println(F("   OCP_HA: Sobrecorriente high-side A"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LA)     Serial.println(F("   OCP_LA: Sobrecorriente low-side A"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OTP_ERR)    Serial.println(F("   OTP_ERR: Error de lectura OTP"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_OCP)   Serial.println(F("   BUCK_OCP: Sobrecorriente del buck"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_UV)    Serial.println(F("   BUCK_UV: Bajo voltaje del buck"));
    if (gate & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_VCP_UV)     Serial.println(F("   VCP_UV: Bajo voltaje de la bomba de carga"));
}

static void decode_controller_faults(uint32_t controller) {
    if (controller == 0) {
        Serial.println(F("  [CONTROLLER] Sin fallas activas."));
        return;
    }
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_CONTROLLER_FLT) Serial.println(F("   CONTROLLER_FLT: Falla general del controlador"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_FREQ_FLT)   Serial.println(F("   IPD_FREQ_FLT: Frecuencia de IPD anómala"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_T1_FLT)     Serial.println(F("   IPD_T1_FLT: Falla IPD fase 1"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_T2_FLT)     Serial.println(F("   IPD_T2_FLT: Falla IPD fase 2"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_BUS_C_LIM_STAT) Serial.println(F("   BUS_C_LIM_STAT: Limitación de corriente de bus activa"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_IPD_FLT)   Serial.println(F("   MPET_IPD_FLT: Falla de IPD durante MPET"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_BEMF_FLT)  Serial.println(F("   MPET_BEMF_FLT: Falla de medición de BEMF en MPET"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_SPEED)      Serial.println(F("   ABN_SPEED: Velocidad anómala"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_BEMF)       Serial.println(F("   ABN_BEMF: BEMF anómala"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_NO_MTR)         Serial.println(F("   NO_MTR: Motor no detectado"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_LCK)        Serial.println(F("   MTR_LCK: Motor bloqueado"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_LCK_ILIMIT)     Serial.println(F("   LCK_ILIMIT: Bloqueo por límite de corriente"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_HW_LOCK_ILIMIT) Serial.println(F("   HW_LOCK_ILIMIT: Bloqueo por límite de corriente hardware"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_UNDER_V)    Serial.println(F("   MTR_UNDER_V: Bajo voltaje en el motor"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_OVER_V)     Serial.println(F("   MTR_OVER_V: Sobrevoltaje en el motor"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_SPEED_LOOP_SAT) Serial.println(F("   SPEED_LOOP_SAT: Saturación del lazo de velocidad"));
    if (controller & BRUSHLESS33_FAULT_STATUS_CONTROLLER_CURR_LOOP_SAT)  Serial.println(F("   CURR_LOOP_SAT: Saturación del lazo de corriente"));
}

static void print_help(void) {
    Serial.println(F("\n========================================================"));
    Serial.println(F("||         MENU UART DEFINITIVO - BRUSHLESS 33        ||"));
    Serial.println(F("========================================================"));
    Serial.println(F(" [ OPERACION Y CONTROL DE MOTOR ]"));
    Serial.println(F("  1      Arrancar motor con rampa inicial suave a 8 s"));
    Serial.println(F("  0      Detener motor desacelerando de forma progresiva"));
    Serial.println(F("  d<n>   Fijar Duty directo 0 a 100% sin rampas (ej. d25)"));
    Serial.println(F("  r<n>   Lanzar rampa hasta ciclo de trabajo destino (ej. r60)"));
    Serial.println(F("  w      Establecer sentido horario de giro (CW)"));
    Serial.println(F("  c      Establecer sentido antihorario de giro (CCW)"));
    Serial.println(F("  b      Alternar freno de cortocircuito (Brake ON/OFF)"));
    Serial.println(F(" [ DIAGNOSTICO Y TELEMETRIA ]"));
    Serial.println(F("  t      Leer telemetría (RPM mecánicas reales, Vm, Corriente Ibus)"));
    Serial.println(F("  p      Alternar transmisión continua (Streaming para Serial Plotter)"));
    Serial.println(F("  i      Estado extendido del chip (Algoritmo, Shadow, MPET)"));
    Serial.println(F("  s      Consulta rápida de pines lógicos de hardware local"));
    Serial.println(F(" [ AJUSTE VECTORIAL FOC Y MEMORIA ]"));
    Serial.println(F("  m      Ejecutar rutina automática MPET de sintonización"));
    Serial.println(F("  v<n>   Configurar velocidad máxima límite (MAX_SPEED) en RPM (ej. v3500)"));
    Serial.println(F("  e      Grabar de forma permanente la configuración en la EEPROM"));
    Serial.println(F("  R<hex> Inyectar manualmente código de Resistencia MOTOR_RES (ej. R0xA0)"));
    Serial.println(F("  L<hex> Inyectar manualmente código de Inductancia MOTOR_IND (ej. L0x08)"));
    Serial.println(F("  K<hex> Inyectar manualmente código de Back-EMF MOTOR_BEMF_CONST (ej. K0x25)"));
    Serial.println(F(" [ ACCESO DE BAJO NIVEL ]"));
    Serial.println(F("  f      Leer y decodificar detalladamente el origen de fallas activas"));
    Serial.println(F("  x      Limpiar fallas lógicas latentes en el controlador"));
    Serial.println(F("  z      Forzar reconexión I2C (despertar + verificación + reconfigurar)"));
    Serial.println(F("  g<hex> Consultar registro de 32 bits por su dirección RAM (ej. gE4)"));
    Serial.println(F("  h      Mostrar este menú de ayuda"));
    Serial.println(F("========================================================"));
}