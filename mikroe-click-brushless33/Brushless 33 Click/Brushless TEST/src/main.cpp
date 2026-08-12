/****************************************************************************
*  mainV3_updated.cpp
*  Menú serial de debug / configuración / operación definitivo para el driver
*  MCF8316A (Brushless 33 Click - MikroE) sobre Arduino Nano.
*  Motor objetivo: 930 KV, 7 pares de polos.
*  Pines usados:
*  PIN_SPEED   = 9  -> PWM Timer1 (OCR1A) hacia SPEED del click
*  PIN_BRAKE   = 4  -> BRAKE (AN), activo alto
*  PIN_DIR     = 5  -> DIR   (RST), bajo = CCW, alto = CW
*  PIN_FAULT   = 6  -> FAULT (INT), activo bajo
*  PIN_DRVOFF  = 10 -> DRVOFF (CS), poner en LOW para habilitar MOSFETs
*  I2C         -> A4 (SDA) / A5 (SCL), manejado por Wire dentro de la librería
****************************************************************************/

#include <Arduino.h>
#include <Wire.h>
#include "brushless33.h"

// ------------------------------------------------------------------------
// Definición de pines (según hardware del usuario)
// ------------------------------------------------------------------------
#define PIN_SPEED   9    // PWM del Timer1 (OCR1A) hacia el pin SPEED del click
#define PIN_BRAKE   4    // BRAKE (AN en MikroBUS), activo alto
#define PIN_DIR     5    // DIR (RST), bajo = CCW, alto = CW
#define PIN_FAULT   6    // FAULT (INT), activo bajo
#define PIN_DRVOFF  10   // DRVOFF (CS en MikroBUS), poner en LOW para habilitar puente H

// ------------------------------------------------------------------------
// Modos de entrada de velocidad (bits 1:0 de PIN_CONFIG 0xA4) según datasheet MCF8316A
// ------------------------------------------------------------------------
#define SPEED_MODE_ANALOG  0   // 00b (Analógico)
#define SPEED_MODE_PWM     1   // 01b (PWM físico en SPEED/D9)
#define SPEED_MODE_I2C     2   // 10b (I2C sobre ALGO_CTRL1)
#define SPEED_MODE_FREQ    3   // 11b (Frecuencia)

// ------------------------------------------------------------------------
// Datos del motor
// ------------------------------------------------------------------------
#define MOTOR_KV          930
#define MOTOR_POLE_PAIRS  7

// Códigos por defecto de motor medidos manualmente
static uint8_t g_motor_res_code  = 0x4D;  // MOTOR_RES  (0.2116 Ohm medido)
static uint8_t g_motor_ind_code  = 0x08;  // MOTOR_IND  (0.0135 mH medido)
static uint8_t g_motor_bemf_code = 0x21;  // MOTOR_BEMF_CONST (5.54 mV/Hz medido)

// Tablas de conversión y correspondencia de corriente (4 bits -> Amperios)
const float g_current_table[16] = {0.125f, 0.25f, 0.5f, 1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 3.5f, 4.0f, 4.5f, 5.0f, 5.5f, 6.0f, 7.0f, 8.0f};

// Tabla de correspondencia de aceleración (5 bits -> Hz/s)
const float g_acc_table_5bit[32] = {
    0.5f, 1.0f, 2.5f, 5.0f, 7.5f, 10.0f, 20.0f, 40.0f, 60.0f, 80.0f,
    100.0f, 200.0f, 300.0f, 400.0f, 500.0f, 600.0f, 700.0f, 800.0f, 900.0f, 1000.0f,
    2000.0f, 4000.0f, 6000.0f, 8000.0f, 10000.0f, 20000.0f, 30000.0f, 40000.0f, 50000.0f, 60000.0f,
    70000.0f, 999999.0f // 999999 indica No Limit
};

// Máscaras de bits de falla (GATE_DRIVER 0xE0 / CONTROLLER 0xE2)
static const uint32_t g_gate_fault_masks[] PROGMEM = {
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_DRIVER_FLT,
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP,
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OVP,
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OT,
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_TSD,
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_UV,
    BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_VCP_UV
};
static const uint32_t g_ctrl_fault_masks[] PROGMEM = {
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_CONTROLLER_FLT,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_BEMF_FLT,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_BEMF,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_NO_MTR,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_LCK,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_LCK_ILIMIT,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_HW_LOCK_ILIMIT,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_UNDER_V,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_OVER_V,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_SPEED_LOOP_SAT,
    BRUSHLESS33_FAULT_STATUS_CONTROLLER_CURR_LOOP_SAT
};

// ------------------------------------------------------------------------
// Objetos del driver
// ------------------------------------------------------------------------
static brushless33_t     motor_ctx;
static brushless33_cfg_t motor_cfg;

// ------------------------------------------------------------------------
// Estado local de la aplicación
// ------------------------------------------------------------------------
static bool     g_initialized   = false;
static bool     g_monitor_mode  = false;
static float    g_duty          = 0.0f;      // 0.0 .. 1.0
static uint8_t  g_dir           = BRUSHLESS33_DIR_CW;
static uint32_t g_last_monitor  = 0;
static const uint32_t MONITOR_PERIOD_MS = 500;

// Buffer de línea serial
static char     g_line[64];
static uint8_t  g_line_len = 0;

// Declaración de prototipos auxiliares
static void print_menu( void );
static void print_status_line( void );
static bool require_init( void );
static void do_init( void );
static void do_default_cfg( void );
static void do_mpet( void );
static void do_start( void );
static void do_stop( void );
static void do_set_duty( float percent );
static void do_dir_toggle( void );
static void do_dir_set( uint8_t dir );
static void do_brake( bool on );
static void do_clear_fault( void );
static void do_read_faults( void );
static void do_telemetry( void );
static void do_dump_eeprom( void );
static void do_show_motor_params( void );
static void handle_motor_param_cmd( char *rest );
static void handle_i2c_speed_cmd( char *rest );
static void handle_command( char *line );
static bool parse_hex_u32( const char *s, uint32_t *out );
static float parse_float( const char *s );
static uint32_t parse_ulong( const char *s );
static void print_fixed( float v, uint8_t dec );
static char *skip_spaces( char *p );

// Funciones para decodificar constantes PI en formato de 10 bits (exp, mant)
static float decode_pi_coeff(uint16_t code, float factor) {
    uint8_t exp = (code >> 8) & 0x03;
    uint8_t mant = code & 0xFF;
    float val = (float)mant;
    if (exp == 1) val *= 0.1f;
    else if (exp == 2) val *= 0.01f;
    else if (exp == 3) val *= 0.001f;
    return val * factor;
}

static uint16_t encode_pi_coeff(float target_val, float inv_factor) {
    if (target_val <= 0.0f) return 0;
    float normalized = target_val * inv_factor;
    uint8_t best_exp = 0;
    uint16_t best_mant = 0;
    float min_err = 999999.0f;
    for (uint8_t exp = 0; exp <= 3; exp++) {
        float power = 1.0f;
        if (exp == 1) power = 10.0f;
        else if (exp == 2) power = 100.0f;
        else if (exp == 3) power = 1000.0f;
        
        float mant_f = normalized * power;
        int mant = (int)( mant_f + ( ( mant_f >= 0.0f ) ? 0.5f : -0.5f ) );
        if (mant >= 0 && mant <= 255) {
            float actual = (float)mant / power;
            float err = abs(actual - normalized);
            if (err < min_err) {
                min_err = err;
                best_exp = exp;
                best_mant = mant;
            }
        }
    }
    return ((uint16_t)best_exp << 8) | best_mant;
}

// Funciones para conversión de códigos de corriente de 4 bits
static float code_to_amps(uint8_t code) {
    if (code > 15) return 0.0f;
    return g_current_table[code];
}

static uint8_t amps_to_code(float amps) {
    uint8_t best_idx = 0;
    float min_diff = 999.0f;
    for (uint8_t i = 0; i < 16; i++) {
        float diff = abs(amps - g_current_table[i]);
        if (diff < min_diff) {
            min_diff = diff;
            best_idx = i;
        }
    }
    return best_idx;
}

// Funciones para conversión de códigos de rampa de aceleración de 5 bits
static float code_to_cl_acc(uint8_t code) {
    if (code > 31) return 0.0f;
    return g_acc_table_5bit[code];
}

static uint8_t cl_acc_to_code(float acc) {
    uint8_t best_idx = 0;
    float min_diff = 999999.0f;
    for (uint8_t i = 0; i < 32; i++) {
        float diff = abs(acc - g_acc_table_5bit[i]);
        if (diff < min_diff) {
            min_diff = diff;
            best_idx = i;
        }
    }
    return best_idx;
}

// Códigos auxiliares de conversión de resistencia, inductancia y Ke manual
static float code_to_res_ohm( uint8_t code )   { return ( float )code * ( 0.210f / 0x4D ); }
static float code_to_ind_mh( uint8_t code )    { return ( float )code * ( 0.013f / 0x08 ); }
static float code_to_bemf_mvhz( uint8_t code ) { return ( float )code * ( 5.6f   / 0x21 ); }

// Leer, modificar y escribir campos de 32 bits por I2C
static bool rmw_field32( uint32_t addr, uint32_t mask, uint8_t shift, uint8_t value, uint32_t *result ) {
    uint32_t cur = 0;
    if ( brushless33_read_reg_32( &motor_ctx, addr, &cur ) != BRUSHLESS33_OK ) {
        return false;
    }
    cur &= ~mask;
    cur |= ( ( uint32_t )value << shift ) & mask;
    if ( brushless33_write_reg_32( &motor_ctx, addr, cur ) != BRUSHLESS33_OK ) {
        return false;
    }
    if ( result ) *result = cur;
    return true;
}

// Imprimir formato de 32 bits en hexadecimal con ceros iniciales
static void print_hex32( const __FlashStringHelper *label, uint32_t val ) {
    Serial.print( label );
    Serial.print( F( "0x" ) );
    for ( int8_t i = 7; i >= 0; i-- ) {
        uint8_t nib = (uint8_t)( ( val >> ( i * 4 ) ) & 0xF );
        Serial.print( (char)( nib < 10 ? ( '0' + nib ) : ( 'A' + nib - 10 ) ) );
    }
    Serial.println();
}

// ------------------------------------------------------------------------
// Inicialización y bucle de Arduino
// ------------------------------------------------------------------------
void setup( void ) {
    Serial.begin( 115200 );
    while ( !Serial ) { ; }
    
    // Configuración inicial de pines digitales
    pinMode( PIN_FAULT, INPUT_PULLUP );
    pinMode( PIN_DRVOFF, OUTPUT );
    digitalWrite( PIN_DRVOFF, LOW ); // Asegura que el driver esté habilitado por defecto
    
    Serial.println( F( "\nSISTEMA DE CONTROL DE RESONANCIA DE CUERDA INICIALIZADO." ) );
    do_init(); // Inicializar automáticamente al arrancar
    print_menu();
}

void loop( void ) {
    // Lectura no bloqueante del puerto serie
    while ( Serial.available( ) > 0 ) {
        char c = ( char )Serial.read( );
        if ( c == '\r' ) continue;
        if ( c == '\n' ) {
            g_line[ g_line_len ] = '\0';
            handle_command( g_line );
            g_line_len = 0;
        } else if ( g_line_len < ( sizeof( g_line ) - 1 ) ) {
            g_line[ g_line_len++ ] = c;
        }
    }

    // Monitorización continua si está habilitada
    if ( g_monitor_mode && g_initialized && ( millis() - g_last_monitor >= MONITOR_PERIOD_MS ) ) {
        g_last_monitor = millis();
        do_telemetry();
    }
}

// ------------------------------------------------------------------------
// Acciones del menú
// ------------------------------------------------------------------------
static void do_init( void ) {
    brushless33_cfg_setup( &motor_cfg );
    motor_cfg.speed = PIN_SPEED;
    motor_cfg.brake = PIN_BRAKE;
    motor_cfg.dir = PIN_DIR;
    motor_cfg.fault = PIN_FAULT;
    motor_cfg.i2c_address = 0x60; // Dirección predeterminada del MCF8316A
    motor_cfg.i2c_speed = BRUSHLESS33_I2C_FAST;
    motor_cfg.dev_pwm_freq = BRUSHLESS33_DEF_FREQ;
    
    // Configurar y asegurar el pin DRVOFF en nivel bajo
    pinMode( PIN_DRVOFF, OUTPUT );
    digitalWrite( PIN_DRVOFF, LOW );

    Wire.begin();
    Wire.setClock( 400000 ); // Configurar bus I2C rápido a 400kHz

    if ( brushless33_init( &motor_ctx, &motor_cfg ) == BRUSHLESS33_OK ) {
        g_initialized = true;
        Serial.println( F( "I2C y pines inicializados correctamente." ) );
        
        // Aplicar la configuración por defecto de registros shadow
        if ( brushless33_default_cfg( &motor_ctx ) == BRUSHLESS33_OK ) {
            Serial.println( F( "Configuración por defecto aplicada en registros Shadow RAM." ) );
        }
    } else {
        Serial.println( F( "[ERROR] No se pudo detectar el chip MCF8316A por I2C." ) );
    }
}

static void do_default_cfg( void ) {
    if ( !require_init( ) ) return;
    if ( brushless33_default_cfg( &motor_ctx ) == BRUSHLESS33_OK ) {
        Serial.println( F( "Configuración por defecto de TI restaurada en shadow RAM." ) );
    } else {
        Serial.println( F( "[ERROR] Falló la transmisión I2C." ) );
    }
}

static void do_start( void ) {
    if ( !require_init( ) ) return;
    brushless33_pwm_start( &motor_ctx );
    brushless33_set_duty_cycle( &motor_ctx, g_duty );
    Serial.println( F( "PWM de velocidad iniciado (Timer1)." ) );
}

static void do_stop( void ) {
    if ( !require_init( ) ) return;
    g_duty = 0.0f;
    brushless33_set_duty_cycle( &motor_ctx, g_duty );
    brushless33_pwm_stop( &motor_ctx );
    Serial.println( F( "PWM detenido y velocidad establecida a 0." ) );
}

static void do_set_duty( float percent ) {
    if ( !require_init( ) ) return;
    if ( percent < 0.0f )   percent = 0.0f;
    if ( percent > 100.0f ) percent = 100.0f;
    g_duty = percent / 100.0f;
    brushless33_set_duty_cycle( &motor_ctx, g_duty );
    Serial.print( F( "Ciclo de trabajo PWM fijado a: " ) );
    print_fixed( percent, 1 );
    Serial.println( F( "%" ) );
}

static void do_dir_toggle( void ) {
    if ( !require_init( ) ) return;
    brushless33_switch_direction( &motor_ctx );
    g_dir = digitalRead( motor_ctx.dir );
    Serial.print( F( "Dirección conmutada a: " ) );
    Serial.println( g_dir == BRUSHLESS33_DIR_CW ? F( "CW (Horario)" ) : F( "CCW (Antihorario)" ) );
}

static void do_dir_set( uint8_t dir ) {
    if ( !require_init( ) ) return;
    brushless33_set_direction( &motor_ctx, dir );
    g_dir = dir;
    Serial.print( F( "Dirección forzada a: " ) );
    Serial.println( g_dir == BRUSHLESS33_DIR_CW ? F( "CW (Horario)" ) : F( "CCW (Antihorario)" ) );
}

static void do_brake( bool on ) {
    if ( !require_init( ) ) return;
    if ( on ) {
        brushless33_pull_brake( &motor_ctx );
        Serial.println( F( "Freno de hardware activado (AN = HIGH)." ) );
    } else {
        brushless33_release_brake( &motor_ctx );
        Serial.println( F( "Freno de hardware liberado (AN = LOW)." ) );
    }
}

static void do_clear_fault( void ) {
    if ( !require_init( ) ) return;
    if ( brushless33_clear_fault( &motor_ctx ) == BRUSHLESS33_OK ) {
        Serial.println( F( "Registro de fallas limpiado (CLR_FLT enviado)." ) );
    } else {
        Serial.println( F( "[ERROR] No se pudo limpiar fallas por I2C." ) );
    }
}

static void print_fault_table( uint32_t status, const uint32_t *masks, const char *const *names, uint8_t n ) {
    for ( uint8_t i = 0; i < n; i++ ) {
        if ( status & pgm_read_dword( &masks[i] ) ) {
            Serial.print( F( "   [X] " ) );
            Serial.println( (const __FlashStringHelper *)pgm_read_word( &names[i] ) );
        }
    }
}

static void do_read_faults( void ) {
    static const char g_gate_fault_names_0[] PROGMEM = "DRIVER_FLT: Falla de puerta activa";
    static const char g_gate_fault_names_1[] PROGMEM = "OCP: Sobrecorriente en fase del motor";
    static const char g_gate_fault_names_2[] PROGMEM = "OVP: Sobretensión en línea de alimentación VM";
    static const char g_gate_fault_names_3[] PROGMEM = "OT: Alerta de temperatura elevada";
    static const char g_gate_fault_names_4[] PROGMEM = "TSD: Apagado térmico por sobretemperatura";
    static const char g_gate_fault_names_5[] PROGMEM = "BUCK_UV: Bajo voltaje en regulador Buck";
    static const char g_gate_fault_names_6[] PROGMEM = "VCP_UV: Bajo voltaje en bomba de carga (Charge Pump)";
    static const char *const g_gate_fault_names[] PROGMEM = {
        g_gate_fault_names_0, g_gate_fault_names_1, g_gate_fault_names_2, g_gate_fault_names_3, g_gate_fault_names_4, g_gate_fault_names_5,
        g_gate_fault_names_6,
    };
    static const char g_ctrl_fault_names_0[] PROGMEM = "CONTROLLER_FLT: Error general lógico";
    static const char g_ctrl_fault_names_1[] PROGMEM = "MPET_BEMF_FLT: Falló la medición de Ke en el MPET";
    static const char g_ctrl_fault_names_2[] PROGMEM = "ABN_BEMF: Fuerza Contraelectromotriz fuera de rango";
    static const char g_ctrl_fault_names_3[] PROGMEM = "NO_MTR: Motor no detectado en las salidas";
    static const char g_ctrl_fault_names_4[] PROGMEM = "MTR_LCK: Motor Bloqueado (Lock detectado)";
    static const char g_ctrl_fault_names_5[] PROGMEM = "LOCK_ILIMIT: Límite de corriente de bloqueo excedido";
    static const char g_ctrl_fault_names_6[] PROGMEM = "HW_LOCK_ILIMIT: Bloqueo por sobrecorriente rápida hardware";
    static const char g_ctrl_fault_names_7[] PROGMEM = "MTR_UNDER_VOLTAGE: VM por debajo del límite mínimo";
    static const char g_ctrl_fault_names_8[] PROGMEM = "MTR_OVER_VOLTAGE: VM por encima del límite máximo";
    static const char g_ctrl_fault_names_9[] PROGMEM = "SPEED_LOOP_SAT: Lazo de velocidad saturado";
    static const char g_ctrl_fault_names_10[] PROGMEM = "CURRENT_LOOP_SAT: Lazo de corriente saturado";
    static const char *const g_ctrl_fault_names[] PROGMEM = {
        g_ctrl_fault_names_0, g_ctrl_fault_names_1, g_ctrl_fault_names_2, g_ctrl_fault_names_3, g_ctrl_fault_names_4, g_ctrl_fault_names_5,
        g_ctrl_fault_names_6, g_ctrl_fault_names_7, g_ctrl_fault_names_8, g_ctrl_fault_names_9, g_ctrl_fault_names_10,
    };
    if ( !require_init( ) ) return;
    uint32_t gate = 0;
    uint32_t controller = 0;
    
    if ( brushless33_read_fault( &motor_ctx, &gate, &controller ) == BRUSHLESS33_OK ) {
        Serial.println( F( "\n=== DETECTOR DE FALLAS DEL MCF8316A ===" ) );
        print_hex32( F( " GATE DRIVER FAULT STATUS (0xE0): " ), gate );
        print_fault_table( gate, g_gate_fault_masks, g_gate_fault_names, 7 );
        
        print_hex32( F( " CONTROLLER FAULT STATUS  (0xE2): " ), controller );
        print_fault_table( controller, g_ctrl_fault_masks, g_ctrl_fault_names, 11 );
        
        Serial.print( F( " Estado físico del pin nFAULT: " ) );
        Serial.println( brushless33_get_fault_pin( &motor_ctx ) ? F( "ALTO (Correcto)" ) : F( "BAJO (¡FALLA ACTIVA!)" ) );
        Serial.println( F( "========================================" ) );
    } else {
        Serial.println( F( "[ERROR] No se pudo leer el registro de fallas." ) );
    }
}

static void do_telemetry( void ) {
    static const char g_algo_state_names_0[] PROGMEM = " (MOTOR_IDLE - En reposo)";
    static const char g_algo_state_names_1[] PROGMEM = " (MOTOR_STANDBY)";
    static const char g_algo_state_names_2[] PROGMEM = " (MOTOR_BRAKE_ON_START)";
    static const char g_algo_state_names_3[] PROGMEM = " (MOTOR_ALIGN - Alineando rotor)";
    static const char g_algo_state_names_4[] PROGMEM = " (MOTOR_OPEN_LOOP - ¡Lazo Abierto!)";
    static const char g_algo_state_names_5[] PROGMEM = " (MOTOR_CLOSED_LOOP_UNALIGNED - Transición)";
    static const char g_algo_state_names_6[] PROGMEM = " (MOTOR_CLOSED_LOOP_ALIGNED - ¡Lazo Cerrado FOC!)";
    static const char g_algo_state_names_7[] PROGMEM = " (MOTOR_MPET_MOTOR_STOP_WAIT)";
    static const char g_algo_state_names_8[] PROGMEM = " (MOTOR_MPET_MOTOR_BRAKE)";
    static const char g_algo_state_names_9[] PROGMEM = " (MOTOR_MPET_RL_MEASURE - Midiendo R/L)";
    static const char g_algo_state_names_10[] PROGMEM = " (MOTOR_MPET_KE_MEASURE - Midiendo Ke)";
    static const char g_algo_state_names_11[] PROGMEM = " (MOTOR_MPET_DONE - Calibrado)";
    static const char g_algo_state_names_12[] PROGMEM = " (MOTOR_MPET_FAULT)";
    static const char *const g_algo_state_names[] PROGMEM = {
        g_algo_state_names_0, g_algo_state_names_1, 0, g_algo_state_names_2, 0, 0,
        g_algo_state_names_3, g_algo_state_names_4, g_algo_state_names_5, g_algo_state_names_6, 0, 0,
        0, 0, 0, 0, 0, g_algo_state_names_7,
        g_algo_state_names_8, 0, g_algo_state_names_9, g_algo_state_names_10, 0, 0,
        g_algo_state_names_11, g_algo_state_names_12,
    };
    if ( !require_init( ) ) return;
    float v_bus = brushless33_read_vm_voltage( &motor_ctx );
    float i_bus = brushless33_read_bus_current( &motor_ctx );
    uint32_t speed = brushless33_read_speed_rpm( &motor_ctx );
    
    // Obtener y decodificar el lazo de control / estado del algoritmo
    uint32_t raw_state = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &raw_state );
    uint16_t state = (uint16_t)(raw_state & 0xFFFF);
    
    Serial.print( F( "[TELEMETRÍA] RPM: " ) );
    Serial.print( speed );
    Serial.print( F( " | Vm: " ) );
    print_fixed( v_bus, 2 );
    Serial.print( F( " V | Ibus: " ) );
    print_fixed( i_bus, 3 );
    Serial.print( F( " A | Estado: 0x" ) );
    Serial.print( state, HEX );
    
    // Explicación detallada del estado según el datasheet
    const char *st_name = NULL;
    if ( state < 25 ) st_name = (const char *)pgm_read_word( &g_algo_state_names[state] );
    if ( st_name ) Serial.println( (const __FlashStringHelper *)st_name );
    else Serial.println( F( " (Estado transitorio o desconocido)" ) );
}

static void do_dump_eeprom( void ) {
    if ( !require_init( ) ) return;
    Serial.println( F( "\n=== VOLCADO DE REGISTROS EEPROM / CONFIGURACION ===" ) );
    static const uint8_t g_eeprom_addrs[] PROGMEM = {
        0x80, 0x86, 0x88, 0x8A, 0x8C, 0x8E, 0x90, 0x92, 0xA0, 0xA2, 0xA4
    };
    static const char g_eeprom_labels_0[] PROGMEM = " 0x80 (ISD_CONFIG):      ";
    static const char g_eeprom_labels_1[] PROGMEM = " 0x86 (MOTOR_STARTUP2):   ";
    static const char g_eeprom_labels_2[] PROGMEM = " 0x88 (CLOSED_LOOP1):     ";
    static const char g_eeprom_labels_3[] PROGMEM = " 0x8A (CLOSED_LOOP2):     ";
    static const char g_eeprom_labels_4[] PROGMEM = " 0x8C (CLOSED_LOOP3):     ";
    static const char g_eeprom_labels_5[] PROGMEM = " 0x8E (CLOSED_LOOP4):     ";
    static const char g_eeprom_labels_6[] PROGMEM = " 0x90 (FAULT_CONFIG1):    ";
    static const char g_eeprom_labels_7[] PROGMEM = " 0x92 (FAULT_CONFIG2):    ";
    static const char g_eeprom_labels_8[] PROGMEM = " 0xA0 (INT_ALGO_1):       ";
    static const char g_eeprom_labels_9[] PROGMEM = " 0xA2 (INT_ALGO_2):       ";
    static const char g_eeprom_labels_10[] PROGMEM = " 0xA4 (PIN_CONFIG):       ";
    static const char *const g_eeprom_labels[] PROGMEM = {
        g_eeprom_labels_0, g_eeprom_labels_1, g_eeprom_labels_2, g_eeprom_labels_3, g_eeprom_labels_4, g_eeprom_labels_5,
        g_eeprom_labels_6, g_eeprom_labels_7, g_eeprom_labels_8, g_eeprom_labels_9, g_eeprom_labels_10,
    };
    uint32_t val = 0;
    for ( uint8_t i = 0; i < 11; i++ ) {
        brushless33_read_reg_32( &motor_ctx, pgm_read_byte( &g_eeprom_addrs[i] ), &val );
        print_hex32( (const __FlashStringHelper *)pgm_read_word( &g_eeprom_labels[i] ), val );
    }
    Serial.println( F( "===================================================" ) );
}

// ------------------------------------------------------------------------
// Auto-configuración MPET súper robusta contra ruidos de parada
// ------------------------------------------------------------------------
static void do_mpet( void ) {
    if ( !require_init( ) ) return;
    Serial.println( F( "\n=== INICIANDO CALIBRACIÓN AUTOMÁTICA MPET SENSORLESS ===" ) );
    Serial.println( F( "[!] Asegúrate de retirar toda la tensión, cuerda o carga mecánica del eje." ) );
    delay(1500);

    // 1. Asegurar estado detenido y puente H habilitado por hardware
    brushless33_release_brake( &motor_ctx );
    brushless33_set_duty_cycle( &motor_ctx, 0.0f );
    digitalWrite( PIN_DRVOFF, LOW ); // LOW = Habilitado
    delay(200);

    // 2. Limpiar fallas latentes
    brushless33_clear_fault( &motor_ctx );
    delay(100);

    // 3. Comprobar que el driver esté libre de alarmas críticas
    uint32_t gate_flt = 0, ctrl_flt = 0;
    brushless33_read_fault( &motor_ctx, &gate_flt, &ctrl_flt );
    if ( gate_flt != 0 || ctrl_flt != 0 ) {
        Serial.println( F( "[FALLO] Hay alarmas de seguridad activas. Cancela con 'c' primero." ) );
        return;
    }

    // 4. Pre-configurar una velocidad máxima (MAX_SPEED) provisional en CLOSED_LOOP4 (0x8E)
    // para evitar que el algoritmo MPET calcule una velocidad de calibración de 0 Hz.
    uint32_t cl4_val = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4_val );
    if ( (cl4_val & 0x3FFFul) == 0 ) {
        Serial.println( F( "Configurando velocidad límite temporal de 1000 Hz eléctricos..." ) );
        cl4_val &= ~0x3FFFul;
        cl4_val |= 0x1770ul; // 1000 * 6 = 6000
        brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, cl4_val );
        delay(50);
    }

    // 5. Desensibilizar el umbral de parada (STAT_DETECT_THR = 7h / 1500mV) en ISD_CONFIG (0x80)
    // para ignorar los 111 RPM fantasma y saltar instantáneamente del freno (0x11) a medir.
    uint32_t isd_val = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, &isd_val );
    isd_val &= ~0x000001C0ul; // Limpiar bits 8-6
    isd_val |= ( 0x07ul << 6 ); // STAT_DETECT_THR = 7h
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, isd_val );
    delay(50);

    // 6. Sintonizar rampas y torques suaves personalizados para evitar la desincronización del outrunner
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_1, 0x2433441Dul ); // 5A de corriente, slew rate 2Hz/s
    delay(50);
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_2, 0x000001A9ul ); // Habilitar Ke Meas Parameter Select
    delay(50);

    // 7. Enviar la instrucción de auto-medición completa al chip en ALGO_CTRL2 (0xEE)
    // Bits: MPET_CMD(5) | MPET_R(4) | MPET_L(3) | MPET_KE(2) | MPET_MECH(1) | MPET_WRITE_SHADOW(0) = 0x3F
    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_CTRL_ALGO_CTRL2, 0x0000003Ful ) != BRUSHLESS33_OK ) {
        Serial.println( F( "[ERROR] No se pudo enviar el comando MPET por bus I2C." ) );
        return;
    }

    // 8. Iniciar un duty cycle PWM moderado (15%) para energizar la aceleración de Back-EMF (Ke)
    brushless33_set_duty_cycle( &motor_ctx, 0.15f );
    delay(300); // Retardo crítico para permitir el cambio de estado inicial

    // 9. Monitorear activamente el estado de la calibración
    uint32_t reg_state = 0;
    unsigned long start_time = millis();
    const unsigned long timeout_ms = 25000;
    bool completed = false;

    while ( millis() - start_time < timeout_ms ) {
        if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &reg_state ) == BRUSHLESS33_OK ) {
            uint16_t current_state = (uint16_t)(reg_state & 0xFFFF);
            Serial.print( F( " -> Estado: 0x" ) );
            Serial.print( current_state, HEX );

            if ( current_state == 0x11 ) {
                Serial.println( F( " [FRENO INICIAL] Alineando y detectando parada..." ) );
            } else if ( current_state == 0x13 ) {
                Serial.println( F( " [MEDICION R Y L] Inyectando pulsos para Resistencia e Inductancia..." ) );
            } else if ( current_state == 0x14 ) {
                Serial.println( F( " [MEDICION KE] Acelerando motor para constante Back-EMF..." ) );
            } else if ( current_state == 0x17 ) {
                Serial.println( F( "\n[COMPLETADO] ¡Auto-configuración MPET finalizada con ÉXITO!" ) );
                completed = true;
                break;
            } else if ( current_state == 0x18 ) {
                Serial.println( F( "\n[FALLO] La calibración MPET falló por pérdida de paso." ) );
                break;
            } else {
                Serial.println( F( " [Muestreando...]" ) );
            }
        }
        delay(500);
    }

    // Detener alimentación
    brushless33_set_duty_cycle( &motor_ctx, 0.0f );

    if ( !completed ) {
        Serial.println( F( "\n[ERROR] Tiempo de espera agotado para el MPET." ) );
        do_read_faults();
        return;
    }

    // 10. Leer y reportar los parámetros físicos calculados
    uint32_t params = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_RREG_SYS_STATUS_MTR_PARAMS, &params ) == BRUSHLESS33_OK ) {
        g_motor_res_code  = ( uint8_t )((params >> 24) & 0xFF);
        g_motor_bemf_code = ( uint8_t )((params >> 16) & 0xFF);
        g_motor_ind_code  = ( uint8_t )((params >> 8) & 0xFF);
        
        do_show_motor_params();
    }
}

// ------------------------------------------------------------------------
// Submenú de configuración y consulta avanzada ('p')
// ------------------------------------------------------------------------
static void do_show_motor_params( void ) {
    static const char g_acc_a1_names_0[] PROGMEM = "0.01 Hz/s";
    static const char g_acc_a1_names_1[] PROGMEM = "0.05 Hz/s";
    static const char g_acc_a1_names_2[] PROGMEM = "1 Hz/s";
    static const char g_acc_a1_names_3[] PROGMEM = "2.5 Hz/s";
    static const char g_acc_a1_names_4[] PROGMEM = "5 Hz/s";
    static const char g_acc_a1_names_5[] PROGMEM = "10 Hz/s";
    static const char g_acc_a1_names_6[] PROGMEM = "25 Hz/s";
    static const char g_acc_a1_names_7[] PROGMEM = "50 Hz/s";
    static const char g_acc_a1_names_8[] PROGMEM = "75 Hz/s";
    static const char g_acc_a1_names_9[] PROGMEM = "100 Hz/s";
    static const char g_acc_a1_names_10[] PROGMEM = "250 Hz/s";
    static const char g_acc_a1_names_11[] PROGMEM = "500 Hz/s";
    static const char g_acc_a1_names_12[] PROGMEM = "750 Hz/s";
    static const char g_acc_a1_names_13[] PROGMEM = "1000 Hz/s";
    static const char g_acc_a1_names_14[] PROGMEM = "5000 Hz/s";
    static const char g_acc_a1_names_15[] PROGMEM = "10000 Hz/s";
    static const char *const g_acc_a1_names[] PROGMEM = {
        g_acc_a1_names_0, g_acc_a1_names_1, g_acc_a1_names_2, g_acc_a1_names_3, g_acc_a1_names_4, g_acc_a1_names_5,
        g_acc_a1_names_6, g_acc_a1_names_7, g_acc_a1_names_8, g_acc_a1_names_9, g_acc_a1_names_10, g_acc_a1_names_11,
        g_acc_a1_names_12, g_acc_a1_names_13, g_acc_a1_names_14, g_acc_a1_names_15,
    };
    static const char g_acc_a2_names_0[] PROGMEM = "0.0 Hz/s^2";
    static const char g_acc_a2_names_1[] PROGMEM = "0.05 Hz/s^2";
    static const char g_acc_a2_names_2[] PROGMEM = "1 Hz/s^2";
    static const char g_acc_a2_names_3[] PROGMEM = "2.5 Hz/s^2";
    static const char g_acc_a2_names_4[] PROGMEM = "5 Hz/s^2";
    static const char g_acc_a2_names_5[] PROGMEM = "10 Hz/s^2";
    static const char g_acc_a2_names_6[] PROGMEM = "20 Hz/s^2";
    static const char g_acc_a2_names_7[] PROGMEM = "50 Hz/s^2";
    static const char g_acc_a2_names_8[] PROGMEM = "75 Hz/s^2";
    static const char g_acc_a2_names_9[] PROGMEM = "100 Hz/s^2";
    static const char g_acc_a2_names_10[] PROGMEM = "250 Hz/s^2";
    static const char g_acc_a2_names_11[] PROGMEM = "500 Hz/s^2";
    static const char g_acc_a2_names_12[] PROGMEM = "750 Hz/s^2";
    static const char g_acc_a2_names_13[] PROGMEM = "1000 Hz/s^2";
    static const char g_acc_a2_names_14[] PROGMEM = "5000 Hz/s^2";
    static const char g_acc_a2_names_15[] PROGMEM = "10000 Hz/s^2";
    static const char *const g_acc_a2_names[] PROGMEM = {
        g_acc_a2_names_0, g_acc_a2_names_1, g_acc_a2_names_2, g_acc_a2_names_3, g_acc_a2_names_4, g_acc_a2_names_5,
        g_acc_a2_names_6, g_acc_a2_names_7, g_acc_a2_names_8, g_acc_a2_names_9, g_acc_a2_names_10, g_acc_a2_names_11,
        g_acc_a2_names_12, g_acc_a2_names_13, g_acc_a2_names_14, g_acc_a2_names_15,
    };
    static const char g_cl_slow_acc_names_0[] PROGMEM = "0.1 Hz/s";
    static const char g_cl_slow_acc_names_1[] PROGMEM = "1 Hz/s";
    static const char g_cl_slow_acc_names_2[] PROGMEM = "2 Hz/s";
    static const char g_cl_slow_acc_names_3[] PROGMEM = "3 Hz/s";
    static const char g_cl_slow_acc_names_4[] PROGMEM = "5 Hz/s";
    static const char g_cl_slow_acc_names_5[] PROGMEM = "10 Hz/s";
    static const char g_cl_slow_acc_names_6[] PROGMEM = "20 Hz/s";
    static const char g_cl_slow_acc_names_7[] PROGMEM = "30 Hz/s";
    static const char g_cl_slow_acc_names_8[] PROGMEM = "40 Hz/s";
    static const char g_cl_slow_acc_names_9[] PROGMEM = "50 Hz/s";
    static const char g_cl_slow_acc_names_10[] PROGMEM = "100 Hz/s";
    static const char g_cl_slow_acc_names_11[] PROGMEM = "200 Hz/s";
    static const char g_cl_slow_acc_names_12[] PROGMEM = "500 Hz/s";
    static const char g_cl_slow_acc_names_13[] PROGMEM = "750 Hz/s";
    static const char g_cl_slow_acc_names_14[] PROGMEM = "1000 Hz/s";
    static const char g_cl_slow_acc_names_15[] PROGMEM = "2000 Hz/s";
    static const char *const g_cl_slow_acc_names[] PROGMEM = {
        g_cl_slow_acc_names_0, g_cl_slow_acc_names_1, g_cl_slow_acc_names_2, g_cl_slow_acc_names_3, g_cl_slow_acc_names_4, g_cl_slow_acc_names_5,
        g_cl_slow_acc_names_6, g_cl_slow_acc_names_7, g_cl_slow_acc_names_8, g_cl_slow_acc_names_9, g_cl_slow_acc_names_10, g_cl_slow_acc_names_11,
        g_cl_slow_acc_names_12, g_cl_slow_acc_names_13, g_cl_slow_acc_names_14, g_cl_slow_acc_names_15,
    };
    Serial.println( F( "\n=================== CONFIGURACIÓN MOTOR Y CHIP ===================" ) );
    Serial.println( F( " [ Parámetros de Motor Medidos (Shadow Activos) ]" ) );
    
    // Leer valores reales de los registros Shadow del chip para contrastar
    uint32_t cl2 = 0, cl3 = 0, cl4 = 0, flt1 = 0, flt2 = 0, peri = 0, gd1 = 0, gd2 = 0, isd = 0, startup = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, &flt1 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2, &flt2 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1, &peri );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_GD_CONFIG1, &gd1 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_GD_CONFIG2, &gd2 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, &isd );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP2, &startup );

    uint8_t active_res  = ( uint8_t )((cl2 >> 8) & 0xFF);
    uint8_t active_ind  = ( uint8_t )(cl2 & 0xFF);
    uint8_t active_bemf = ( uint8_t )((cl3 >> 23) & 0xFF);
    uint16_t active_max_speed_hz = ( uint16_t )(cl4 & 0x3FFF);

    Serial.print( F( "  Resistencia (MOTOR_RES):   0x" ) ); Serial.print( active_res, HEX );
    Serial.print( F( " (~" ) ); print_fixed( code_to_res_ohm(active_res), 4 ); Serial.println( F( " Ohm fase-neutro)" ) );
    
    Serial.print( F( "  Inductancia (MOTOR_IND):   0x" ) ); Serial.print( active_ind, HEX );
    Serial.print( F( " (~" ) ); print_fixed( code_to_ind_mh(active_ind), 4 ); Serial.println( F( " mH fase-neutro)" ) );
    
    Serial.print( F( "  Constante BEMF (MOTOR_BEMF_CONST): 0x" ) ); Serial.print( active_bemf, HEX );
    Serial.print( F( " (~" ) ); print_fixed( code_to_bemf_mvhz(active_bemf), 2 ); Serial.println( F( " mV/Hz)" ) );
    
    Serial.print( F( "  Velocidad Máxima (MAX_SPEED): " ) ); Serial.print( active_max_speed_hz / 6 );
    Serial.print( F( " Hz eléctricos | ~" ) );
    print_fixed( ( (float)(active_max_speed_hz / 6) * 60.0f ) / (float)MOTOR_POLE_PAIRS, 0 ); Serial.println( F( " RPM mecánicas" ) );

    Serial.println( F( "\n [ Parámetros de Controladores PI ]" ) );
    
    // Decodificar Kp y Ki lógicos
    uint16_t speed_kp_code = ((cl3 & 0x07ul) << 7) | ((cl4 >> 24) & 0x7Ful);
    uint16_t speed_ki_code = (cl4 >> 14) & 0x03FFul;
    uint16_t curr_kp_code = (cl3 >> 13) & 0x03FFul;
    uint16_t curr_ki_code = (cl3 >> 3) & 0x03FFul;

    Serial.print( F( "  Velocidad Kp: " ) );
    if (speed_kp_code == 0) Serial.println( F( "0 (AUTO-CALCULADO INTERNO)" ) );
    else { print_fixed(decode_pi_coeff(speed_kp_code, 0.01f), 4); Serial.print( F(" (Raw: 0x") ); Serial.print(speed_kp_code, HEX); Serial.println( F(")") ); }

    Serial.print( F( "  Velocidad Ki: " ) );
    if (speed_ki_code == 0) Serial.println( F( "0 (AUTO-CALCULADO INTERNO)" ) );
    else { print_fixed(decode_pi_coeff(speed_ki_code, 0.1f), 4); Serial.print( F(" (Raw: 0x") ); Serial.print(speed_ki_code, HEX); Serial.println( F(")") ); }

    Serial.print( F( "  Corriente Kp: " ) );
    if (curr_kp_code == 0) Serial.println( F( "0 (AUTO-CALCULADO INTERNO)" ) );
    else { print_fixed(decode_pi_coeff(curr_kp_code, 1.0f), 4); Serial.print( F(" (Raw: 0x") ); Serial.print(curr_kp_code, HEX); Serial.println( F(")") ); }

    Serial.print( F( "  Corriente Ki: " ) );
    if (curr_ki_code == 0) Serial.println( F( "0 (AUTO-CALCULADO INTERNO)" ) );
    else { print_fixed(decode_pi_coeff(curr_ki_code, 1.0f), 4); Serial.print( F(" (Raw: 0x") ); Serial.print(curr_ki_code, HEX); Serial.println( F(")") ); }

    Serial.println( F( "\n [ Límites de Corriente Activos ]" ) );
    
    uint8_t open_loop_ilim_code = (uint8_t)((startup >> 27) & 0x0F);
    uint8_t ilim_code = (uint8_t)((flt1 >> 27) & 0x0F);
    uint8_t hw_lock_ilim_code = (uint8_t)((flt1 >> 23) & 0x0F);
    uint8_t lock_ilim_code = (uint8_t)((flt1 >> 19) & 0x0F);
    uint8_t bus_ilim_code = (uint8_t)((peri >> 22) & 0x0F);
    bool bus_ilim_en = (bool)((peri >> 21) & 0x01);
    bool buck_cl_150mA = (bool)((gd2 >> 23) & 0x01);

    Serial.print( F( "  Lazo Abierto (OL_ILIMIT): " ) ); print_fixed( code_to_amps(open_loop_ilim_code), 3 ); Serial.println( F( " A" ) );
    Serial.print( F( "  Lazo Cerrado (ILIMIT):     " ) ); print_fixed( code_to_amps(ilim_code), 3 ); Serial.println( F( " A" ) );
    Serial.print( F( "  Bloqueo ADC (LOCK_ILIMIT): " ) ); print_fixed( code_to_amps(lock_ilim_code), 3 ); Serial.println( F( " A" ) );
    Serial.print( F( "  Bloqueo HW (HW_LOCK_ILIMIT): " ) ); print_fixed( code_to_amps(hw_lock_ilim_code), 3 ); Serial.println( F( " A" ) );
    
    Serial.print( F( "  Consumo de Bus (BUS_CURRENT_LIMIT): " ) );
    if (bus_ilim_en) { print_fixed( code_to_amps(bus_ilim_code), 3 ); Serial.println( F( " A (Habilitado)" ) ); }
    else { Serial.println( F( "DESHABILITADO" ) ); }
    
    Serial.print( F( "  Regulador Buck (BUCK_CL):  " ) ); Serial.println( buck_cl_150mA ? F( "150 mA (Limitado)" ) : F( "600 mA (Normal)" ) );

    Serial.println( F( "\n [ Rampas y Coeficientes de Aceleración ]" ) );
    
    uint8_t a1_code = (uint8_t)((startup >> 23) & 0x0F);
    uint8_t a2_code = (uint8_t)((startup >> 19) & 0x0F);
    // CL_ACC (bits 29-25) está en CLOSED_LOOP1, no en CLOSED_LOOP2
    uint32_t cl1 = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP1, &cl1 );
    uint8_t cl_acc_idx = (uint8_t)((cl1 >> 25) & 0x1F);
    
    // CL_SLOW_ACC is bits 9-6 of INT_ALGO_2 (0xA2)
    uint32_t ialgo2 = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_2, &ialgo2 );
    uint8_t slow_acc_code = (uint8_t)((ialgo2 >> 6) & 0x0F);

    Serial.print( F( "  Rampa Lazo Abierto A1: " ) );
    Serial.println( (const __FlashStringHelper *)pgm_read_word( &g_acc_a1_names[a1_code] ) );

    Serial.print( F( "  Rampa Lazo Abierto A2: " ) );
    Serial.println( (const __FlashStringHelper *)pgm_read_word( &g_acc_a2_names[a2_code] ) );

    Serial.print( F( "  Rampa Lazo Cerrado CL_ACC: " ) );
    float cl_acc_val = code_to_cl_acc(cl_acc_idx);
    if (cl_acc_val > 900000.0f) Serial.println( F( "No Limit" ) );
    else { print_fixed(cl_acc_val, 1); Serial.println( F( " Hz/s" ) ); }

    Serial.print( F( "  Rampa Transición CL_SLOW_ACC: " ) );
    Serial.println( (const __FlashStringHelper *)pgm_read_word( &g_cl_slow_acc_names[slow_acc_code] ) );

    Serial.println( F( "==================================================================" ) );
}

// Escritura de los coeficientes de motor medidos manualmente
static void do_apply_motor_params( void ) {
    if ( !require_init( ) ) return;
    uint32_t cl2 = 0, cl3 = 0;
    
    // Modificar CLOSED_LOOP2 (MOTOR_RES bits[15:8], MOTOR_IND bits[7:0])
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2 );
    cl2 &= ~0x0000FFFFul;
    cl2 |= ( ( uint32_t )g_motor_res_code << 8 ) | g_motor_ind_code;
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, cl2 );

    // Modificar CLOSED_LOOP3 (MOTOR_BEMF_CONST bits[30:23])
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3 );
    cl3 &= ~0x3FC00000ul;
    cl3 |= ( ( uint32_t )g_motor_bemf_code << 23 );
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, cl3 );

    Serial.println( F( "Parámetros R, L y Ke aplicados a la RAM shadow." ) );
    do_show_motor_params();
}

static void do_set_max_speed( uint32_t hz_electrical ) {
    if ( !require_init( ) ) return;
    uint32_t cl4 = 0;
    // LSB de MAX_SPEED = 1/6 Hz. Valor = Hz * 6.
    uint32_t val = hz_electrical * 6;
    if ( val > 0x3FFFul ) val = 0x3FFFul;

    if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, 0x00003FFFul, 0, val, &cl4 ) ) {
        Serial.print( F( "Velocidad Máxima ajustada a " ) );
        Serial.print( hz_electrical );
        Serial.println( F( " Hz eléctricos." ) );
    }
}

static void do_set_ilimit( float amps ) {
    if ( !require_init( ) ) return;
    uint8_t code = amps_to_code(amps);
    uint32_t flt1 = 0;
    if ( rmw_field32( BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, 0x78000000ul, 27, code, &flt1 ) ) {
        Serial.print( F( "Límite de Corriente (ILIMIT) ajustado a: " ) );
        print_fixed( code_to_amps(code), 3 );
        Serial.print( F( " A (Código: 0x" ) );
        Serial.print( code, HEX );
        Serial.println( F( ")" ) );
    }
}

static void do_maximize_lock_ilimits( void ) {
    if ( !require_init( ) ) return;
    // Maximiza los límites de corriente por bloqueo (LOCK_ILIMIT y HW_LOCK_ILIMIT a 8A = 0x0F)
    // y aumenta el deglitch time (HW_LOCK_ILIMIT_DEG a 15us = 0x0F) en FAULT_CONFIG2 para evitar falsos positivos
    uint32_t flt1 = 0, flt2 = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, &flt1 );
    flt1 &= ~0x0FF80000ul; // Limpiar HW_LOCK_ILIMIT (26-23) y LOCK_ILIMIT (22-19)
    flt1 |= ( 0x0Ful << 23 ) | ( 0x0Ful << 19 );
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, flt1 );

    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2, &flt2 );
    flt2 &= ~0x00007800ul; // Limpiar HW_LOCK_ILIMIT_DEG (14-11)
    flt2 |= ( 0x0Ful << 11 );
    brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2, flt2 );

    Serial.println( F( "Límites de bloqueo de corriente maximizados para alta carga." ) );
}

// ------------------------------------------------------------------------
// Control de velocidad por I2C
// ------------------------------------------------------------------------
static void do_speed_mode_status( void ) {
    if ( !require_init( ) ) return;
    uint32_t pin_cfg = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, &pin_cfg );
    uint8_t mode = pin_cfg & 0x03;
    Serial.print( F( "SPEED_MODE actual: " ) );
    if ( mode == SPEED_MODE_ANALOG )      Serial.println( F( "00b (Analógico)" ) );
    else if ( mode == SPEED_MODE_PWM )    Serial.println( F( "01b (PWM físico en SPEED/D9)" ) );
    else if ( mode == SPEED_MODE_I2C )    Serial.println( F( "10b (I2C sobre ALGO_CTRL1)" ) );
    else if ( mode == SPEED_MODE_FREQ )   Serial.println( F( "11b (Frecuencia)" ) );
}

static bool do_speed_mode_set( uint8_t mode ) {
    if ( !require_init( ) ) return false;
    uint32_t val = 0;
    bool ok = rmw_field32( BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, 0x00000003ul, 0, mode, &val );
    if ( ok ) {
        do_speed_mode_status();
    }
    return ok;
}

static void do_i2c_speed_set( float percent ) {
    if ( !require_init( ) ) return;
    if ( percent < 0.0f )   percent = 0.0f;
    if ( percent > 100.0f ) percent = 100.0f;
    
    // DIGITAL_SPEED_CTRL: bits 30-16 del registro ALGO_CTRL1 (0xEC)
    // Rango: 0 .. 32767 que representa 0 .. 100% de la velocidad
    uint32_t speed_val = ( uint32_t )( ( percent / 100.0f ) * 32767.0f );
    uint32_t ctrl1 = 0;
    
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_CTRL_ALGO_CTRL1, &ctrl1 );
    ctrl1 &= ~0x7FFF0000ul; // Limpiar bits 30-16
    ctrl1 |= ( speed_val << 16 );
    ctrl1 |= 0x80000000ul; // Activar bit OVERRIDE (bit 31) para tomar control por I2C
    
    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_CTRL_ALGO_CTRL1, ctrl1 ) == BRUSHLESS33_OK ) {
        Serial.print( F( "Velocidad digital I2C fijada a: " ) );
        print_fixed( percent, 1 );
        Serial.println( F( "%" ) );
    }
}

// ------------------------------------------------------------------------
// Parser e intérprete de comandos UART
// ------------------------------------------------------------------------
static void handle_command( char *line ) {
    line = skip_spaces( line );
    if ( *line == '\0' ) return;

    char cmd = line[0];
    
    // Comandos simples de una letra
    if ( strlen(line) == 1 || line[1] == ' ' ) {
        switch ( cmd ) {
            case 'h':
            case 'H':
                print_menu();
                return;
            case 'i':
            case 'I':
                do_init();
                return;
            case 'd':
            case 'D':
                do_default_cfg();
                return;
            case 'm':
            case 'M':
                do_mpet();
                return;
            case 's':
            case 'S':
                do_start();
                return;
            case 'x':
            case 'X':
                do_stop();
                return;
            case 'f':
            case 'F':
                do_dir_toggle();
                return;
            case 'b':
            case 'B':
                do_brake( true );
                return;
            case 'r':
            case 'R':
                do_brake( false );
                return;
            case 'c':
            case 'C':
                do_clear_fault();
                return;
            case 't':
            case 'T':
                do_read_faults();
                return;
            case 'l':
            case 'L':
                do_telemetry();
                return;
            case 'k':
            case 'K':
                g_monitor_mode = !g_monitor_mode;
                Serial.print( F( "Monitoreo continuo cada 500ms: " ) );
                Serial.println( g_monitor_mode ? F( "ACTIVADO" ) : F( "DESACTIVADO" ) );
                return;
            case 'e':
            case 'E':
                do_dump_eeprom();
                return;
            case '?':
                print_status_line();
                return;
            case '+':
                do_set_duty( ( g_duty * 100.0f ) + 5.0f );
                return;
            case '-':
                do_set_duty( ( g_duty * 100.0f ) - 5.0f );
                return;
        }
    }

    // Comandos de múltiples caracteres
    if ( strncmp( line, "fw", 2 ) == 0 || strncmp( line, "FW", 2 ) == 0 ) {
        do_dir_set( BRUSHLESS33_DIR_CW );
        return;
    }
    if ( strncmp( line, "fc", 2 ) == 0 || strncmp( line, "FC", 2 ) == 0 ) {
        do_dir_set( BRUSHLESS33_DIR_CCW );
        return;
    }

    // Comandos parametrizados
    char *arg = skip_spaces( line + 1 );
    
    // Fuerte comando 'v <0-100>'
    if ( cmd == 'v' || cmd == 'V' ) {
        float val = parse_float( arg );
        do_set_duty( val );
        return;
    }

    // Comandos de Lectura / Escritura de registros por I2C (Debug de bajo nivel)
    if ( cmd == 'g' || cmd == 'G' ) {
        if ( !require_init() ) return;
        uint32_t addr = 0;
        if ( parse_hex_u32( arg, &addr ) ) {
            uint32_t val = 0;
            if ( brushless33_read_reg_32( &motor_ctx, addr, &val ) == BRUSHLESS33_OK ) {
                Serial.print( F( "Lectura I2C exitosa: " ) );
                print_hex32( F( "Reg 0x" ), addr );
                print_hex32( F( "Valor: " ), val );
            } else {
                Serial.println( F( "[ERROR] El bus I2C devolvió NACK." ) );
            }
        } else {
            Serial.println( F( "Uso: g <addr_hex>" ) );
        }
        return;
    }

    if ( cmd == 'w' || cmd == 'W' ) {
        if ( !require_init() ) return;
        uint32_t addr = 0;
        char *space = strchr( arg, ' ' );
        if ( space ) {
            *space = '\0';
            uint32_t val = 0;
            if ( parse_hex_u32( arg, &addr ) && parse_hex_u32( space + 1, &val ) ) {
                if ( brushless33_write_reg_32( &motor_ctx, addr, val ) == BRUSHLESS33_OK ) {
                    Serial.print( F( "Escritura I2C exitosa en " ) );
                    print_hex32( F( "Reg 0x" ), addr );
                    print_hex32( F( "Valor escrito: " ), val );
                } else {
                    Serial.println( F( "[ERROR] Falló la transmisión I2C." ) );
                }
            }
        } else {
            Serial.println( F( "Uso: w <addr_hex> <data_hex>" ) );
        }
        return;
    }

    // Comandos de control de velocidad I2C ('z')
    if ( cmd == 'z' || cmd == 'Z' ) {
        handle_i2c_speed_cmd( arg );
        return;
    }

    // Comandos avanzados de ajuste vectorial y límites ('p')
    if ( cmd == 'p' || cmd == 'P' ) {
        handle_motor_param_cmd( arg );
        return;
    }

    Serial.println( F( "Comando no reconocido. Envía 'h' para ayuda." ) );
}

static void handle_i2c_speed_cmd( char *rest ) {
    char *sub = strtok( rest, " " );
    if ( !sub || *sub == '\0' ) {
        do_speed_mode_status();
        return;
    }
    if ( strcmp( sub, "on" ) == 0 || strcmp( sub, "ON" ) == 0 ) {
        do_speed_mode_set( SPEED_MODE_I2C );
        return;
    }
    if ( strcmp( sub, "off" ) == 0 || strcmp( sub, "OFF" ) == 0 ) {
        do_speed_mode_set( SPEED_MODE_PWM );
        return;
    }
    // Si es un número, fijamos la velocidad digital por I2C
    float val = parse_float( sub );
    do_i2c_speed_set( val );
}

static void handle_motor_param_cmd( char *rest ) {
    char *sub = strtok( rest, " " );
    if ( !sub || *sub == '\0' ) {
        do_show_motor_params();
        return;
    }

    // Comandos lógicos manuales del motor
    if ( strcmp( sub, "apply" ) == 0 ) {
        do_apply_motor_params();
        return;
    }
    if ( strcmp( sub, "c" ) == 0 ) {
        do_maximize_lock_ilimits();
        return;
    }

    char *param_val_str = strtok( NULL, "" );
    if ( !param_val_str ) {
        Serial.println( F( "[ERROR] Falta el parámetro numérico o de código." ) );
        return;
    }

    // Modificaciones de Resistencia, Inductancia y BEMF
    if ( strcmp( sub, "r" ) == 0 ) {
        uint32_t val = 0;
        if ( parse_hex_u32( param_val_str, &val ) ) {
            g_motor_res_code = ( uint8_t )val;
            Serial.print( F( "Nueva Resistencia provisional: 0x" ) ); Serial.println( g_motor_res_code, HEX );
        }
        return;
    }
    if ( strcmp( sub, "l" ) == 0 ) {
        uint32_t val = 0;
        if ( parse_hex_u32( param_val_str, &val ) ) {
            g_motor_ind_code = ( uint8_t )val;
            Serial.print( F( "Nueva Inductancia provisional: 0x" ) ); Serial.println( g_motor_ind_code, HEX );
        }
        return;
    }
    if ( strcmp( sub, "k" ) == 0 ) {
        uint32_t val = 0;
        if ( parse_hex_u32( param_val_str, &val ) ) {
            g_motor_bemf_code = ( uint8_t )val;
            Serial.print( F( "Nuevo Ke provisional: 0x" ) ); Serial.println( g_motor_bemf_code, HEX );
        }
        return;
    }

    // Incrementos y decrementos paso a paso
    if ( strcmp( sub, "r+" ) == 0 ) { g_motor_res_code++; Serial.print(F("Resistencia: 0x")); Serial.println(g_motor_res_code, HEX); return; }
    if ( strcmp( sub, "r-" ) == 0 ) { g_motor_res_code--; Serial.print(F("Resistencia: 0x")); Serial.println(g_motor_res_code, HEX); return; }
    if ( strcmp( sub, "l+" ) == 0 ) { g_motor_ind_code++; Serial.print(F("Inductancia: 0x")); Serial.println(g_motor_ind_code, HEX); return; }
    if ( strcmp( sub, "l-" ) == 0 ) { g_motor_ind_code--; Serial.print(F("Inductancia: 0x")); Serial.println(g_motor_ind_code, HEX); return; }
    if ( strcmp( sub, "k+" ) == 0 ) { g_motor_bemf_code++; Serial.print(F("BEMF Ke: 0x")); Serial.println(g_motor_bemf_code, HEX); return; }
    if ( strcmp( sub, "k-" ) == 0 ) { g_motor_bemf_code--; Serial.print(F("BEMF Ke: 0x")); Serial.println(g_motor_bemf_code, HEX); return; }

    // Modificación de Velocidad Máxima en Hz eléctricos
    if ( strcmp( sub, "m" ) == 0 ) {
        uint32_t hz = parse_ulong( param_val_str );
        do_set_max_speed( hz );
        return;
    }

    // Modificación de límites de corriente avanzados (SOLICITUD COMPLETA DEL USUARIO)
    if ( strcmp( sub, "iol" ) == 0 ) {
        if (!require_init()) return;
        float amps = parse_float( param_val_str );
        uint8_t code = amps_to_code(amps);
        uint32_t startup = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP2, 0x78000000ul, 27, code, &startup ) ) {
            Serial.print( F( "Límite Lazo Abierto (OL_ILIMIT) ajustado a: " ) );
            print_fixed( code_to_amps(code), 3 );
            Serial.println( F( " A" ) );
        }
        return;
    }
    if ( strcmp( sub, "icl" ) == 0 || strcmp( sub, "i" ) == 0 ) {
        float amps = parse_float( param_val_str );
        do_set_ilimit( amps );
        return;
    }
    if ( strcmp( sub, "ilock" ) == 0 ) {
        if (!require_init()) return;
        float amps = parse_float( param_val_str );
        uint8_t code = amps_to_code(amps);
        uint32_t flt1 = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, 0x00780000ul, 19, code, &flt1 ) ) {
            Serial.print( F( "Límite Bloqueo ADC (LOCK_ILIMIT) ajustado a: " ) );
            print_fixed( code_to_amps(code), 3 );
            Serial.println( F( " A" ) );
        }
        return;
    }
    if ( strcmp( sub, "ihw" ) == 0 ) {
        if (!require_init()) return;
        float amps = parse_float( param_val_str );
        uint8_t code = amps_to_code(amps);
        uint32_t flt1 = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, 0x07800000ul, 23, code, &flt1 ) ) {
            Serial.print( F( "HW_LOCK_ILIMIT ajustado a: " ) );
            print_fixed( code_to_amps(code), 3 );
            Serial.println( F( " A" ) );
        }
        return;
    }
    if ( strcmp( sub, "ibus" ) == 0 ) {
        if (!require_init()) return;
        float amps = parse_float( param_val_str );
        uint32_t peri = 0;
        if (amps <= 0.0f) {
            // Deshabilitar
            rmw_field32( BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1, 0x00200000ul, 21, 0, &peri );
            Serial.println( F( "Límite de corriente de bus DESHABILITADO." ) );
        } else {
            uint8_t code = amps_to_code(amps);
            // Escribir código y habilitar
            brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1, &peri );
            peri &= ~0x03C00000ul; // Limpiar bits 25-22
            peri |= ( (uint32_t)code << 22 );
            peri |= 0x00200000ul; // Habilitar bit 21
            brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1, peri );
            Serial.print( F( "Límite de corriente de bus HABILITADO a: " ) );
            print_fixed( code_to_amps(code), 3 );
            Serial.println( F( " A" ) );
        }
        return;
    }
    if ( strcmp( sub, "buck" ) == 0 ) {
        if (!require_init()) return;
        uint32_t val = parse_ulong( param_val_str );
        uint32_t gd2 = 0;
        if (val == 150) {
            rmw_field32( BRUSHLESS33_EREG_HW_CFG_GD_CONFIG2, 0x00800000ul, 23, 1, &gd2 );
            Serial.println( F( "Regulador Buck limitado a 150 mA." ) );
        } else {
            rmw_field32( BRUSHLESS33_EREG_HW_CFG_GD_CONFIG2, 0x00800000ul, 23, 0, &gd2 );
            Serial.println( F( "Regulador Buck a potencia normal de 600 mA." ) );
        }
        return;
    }

    // Modificaciones de constantes de controladores PI (Velocidad / Corriente)
    if ( strcmp( sub, "skp" ) == 0 ) {
        if (!require_init()) return;
        float kp_val = parse_float( param_val_str );
        uint16_t code = encode_pi_coeff(kp_val, 100.0f);
        uint32_t cl3 = 0, cl4 = 0;
        
        // Escribir 3 bits MSB en CLOSED_LOOP3 [2:0] y 7 bits LSB en CLOSED_LOOP4 [30:24]
        brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3 );
        cl3 &= ~0x00000007ul;
        cl3 |= ( (code >> 7) & 0x07ul );
        brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, cl3 );

        brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4 );
        cl4 &= ~0x7F000000ul;
        cl4 |= ( (uint32_t)(code & 0x7Ful) << 24 );
        brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, cl4 );

        Serial.print( F( "Speed Loop Kp configurado en: " ) );
        if (code == 0) Serial.println( F( "AUTO-CALCULAR" ) );
        else { print_fixed( kp_val, 4 ); Serial.println(); }
        return;
    }
    if ( strcmp( sub, "ski" ) == 0 ) {
        if (!require_init()) return;
        float ki_val = parse_float( param_val_str );
        uint16_t code = encode_pi_coeff(ki_val, 10.0f);
        uint32_t cl4 = 0;
        // CLOSED_LOOP4 bits 23-14
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, 0x00FFC000ul, 14, code, &cl4 ) ) {
            Serial.print( F( "Speed Loop Ki configurado en: " ) );
            if (code == 0) Serial.println( F( "AUTO-CALCULAR" ) );
            else { print_fixed( ki_val, 4 ); Serial.println(); }
        }
        return;
    }
    if ( strcmp( sub, "ckp" ) == 0 ) {
        if (!require_init()) return;
        float kp_val = parse_float( param_val_str );
        uint16_t code = encode_pi_coeff(kp_val, 1.0f);
        uint32_t cl3 = 0;
        // CLOSED_LOOP3 bits 22-13
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, 0x007FE000ul, 13, code, &cl3 ) ) {
            Serial.print( F( "Current Loop Kp configurado en: " ) );
            if (code == 0) Serial.println( F( "AUTO-CALCULAR" ) );
            else { print_fixed( kp_val, 4 ); Serial.println(); }
        }
        return;
    }
    if ( strcmp( sub, "cki" ) == 0 ) {
        if (!require_init()) return;
        float ki_val = parse_float( param_val_str );
        uint16_t code = encode_pi_coeff(ki_val, 1.0f);
        uint32_t cl3 = 0;
        // CLOSED_LOOP3 bits 12-3
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, 0x00001FF8ul, 3, code, &cl3 ) ) {
            Serial.print( F( "Current Loop Ki configurado en: " ) );
            if (code == 0) Serial.println( F( "AUTO-CALCULAR" ) );
            else { print_fixed( ki_val, 4 ); Serial.println(); }
        }
        return;
    }

    // Modificaciones de rampas de aceleración independientes
    if ( strcmp( sub, "a1" ) == 0 ) {
        if (!require_init()) return;
        float target = parse_float( param_val_str );
        int32_t t = ( int32_t )( target * 1000.0f );
        uint8_t code;
        if ( t <= 10u ) code = 0;
        else if ( t <= 50u ) code = 1;
        else if ( t <= 1000u ) code = 2;
        else if ( t <= 2500u ) code = 3;
        else if ( t <= 5000u ) code = 4;
        else if ( t <= 10000u ) code = 5;
        else if ( t <= 25000u ) code = 6;
        else if ( t <= 50000u ) code = 7;
        else if ( t <= 75000u ) code = 8;
        else if ( t <= 100000u ) code = 9;
        else if ( t <= 250000u ) code = 10;
        else if ( t <= 500000u ) code = 11;
        else if ( t <= 750000u ) code = 12;
        else if ( t <= 1000000u ) code = 13;
        else if ( t <= 5000000u ) code = 14;
        else code = 15;

        uint32_t startup = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP2, 0x07800000ul, 23, code, &startup ) ) {
            Serial.print( F( "Aceleración Abierta A1 fijada en código: " ) );
            Serial.println( code );
        }
        return;
    }
    if ( strcmp( sub, "a2" ) == 0 ) {
        if (!require_init()) return;
        float target = parse_float( param_val_str );
        int32_t t = ( int32_t )( target * 1000.0f );
        uint8_t code;
        if ( t <= 0u ) code = 0;
        else if ( t <= 50u ) code = 1;
        else if ( t <= 1000u ) code = 2;
        else if ( t <= 2500u ) code = 3;
        else if ( t <= 5000u ) code = 4;
        else if ( t <= 10000u ) code = 5;
        else if ( t <= 20000u ) code = 6;
        else if ( t <= 50000u ) code = 7;
        else if ( t <= 75000u ) code = 8;
        else if ( t <= 100000u ) code = 9;
        else if ( t <= 250000u ) code = 10;
        else if ( t <= 500000u ) code = 11;
        else if ( t <= 750000u ) code = 12;
        else if ( t <= 1000000u ) code = 13;
        else if ( t <= 5000000u ) code = 14;
        else code = 15;

        uint32_t startup = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP2, 0x00780000ul, 19, code, &startup ) ) {
            Serial.print( F( "Aceleración Abierta A2 fijada en código: " ) );
            Serial.println( code );
        }
        return;
    }
    if ( strcmp( sub, "ac" ) == 0 ) {
        if (!require_init()) return;
        float target = parse_float( param_val_str );
        uint8_t code = cl_acc_to_code(target);
        uint32_t cl1 = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP1, 0x3E000000ul, 25, code, &cl1 ) ) {
            Serial.print( F( "Aceleración Cerrada CL_ACC fijada a: " ) );
            if (code_to_cl_acc(code) > 900000.0f) Serial.println( F( "No Limit" ) );
            else { print_fixed( code_to_cl_acc(code), 1 ); Serial.println( F( " Hz/s" ) ); }
        }
        return;
    }
    if ( strcmp( sub, "as" ) == 0 ) {
        if (!require_init()) return;
        float target = parse_float( param_val_str );
        int32_t t = ( int32_t )( target * 1000.0f );
        uint8_t code;
        if ( t <= 100u ) code = 0;
        else if ( t <= 1000u ) code = 1;
        else if ( t <= 2000u ) code = 2;
        else if ( t <= 3000u ) code = 3;
        else if ( t <= 5000u ) code = 4;
        else if ( t <= 10000u ) code = 5;
        else if ( t <= 20000u ) code = 6;
        else if ( t <= 30000u ) code = 7;
        else if ( t <= 40000u ) code = 8;
        else if ( t <= 50000u ) code = 9;
        else if ( t <= 100000u ) code = 10;
        else if ( t <= 200000u ) code = 11;
        else if ( t <= 500000u ) code = 12;
        else if ( t <= 750000u ) code = 13;
        else if ( t <= 1000000u ) code = 14;
        else code = 15;

        uint32_t ialgo2 = 0;
        if ( rmw_field32( BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_2, 0x000003C0ul, 6, code, &ialgo2 ) ) {
            Serial.print( F( "CL_SLOW_ACC fijada en código: " ) );
            Serial.println( code );
        }
        return;
    }

    Serial.println( F( "Subcomando 'p' inválido. Usa 'h'." ) );
}

// ------------------------------------------------------------------------
// Utilidades generales del parser
// ------------------------------------------------------------------------
static char *skip_spaces( char *p ) {
    while ( *p == ' ' || *p == '\t' ) p++;
    return p;
}

static bool parse_hex_u32( const char *s, uint32_t *out ) {
    if ( !s || !*s ) return false;
    uint32_t val = 0;
    
    // Ignorar prefijos comunes si se ingresan
    if ( s[0] == '0' && ( s[1] == 'x' || s[1] == 'X' ) ) {
        s += 2;
    }
    
    while ( *s ) {
        char c = *s;
        uint8_t nib;
        if ( c >= '0' && c <= '9' )      nib = c - '0';
        else if ( c >= 'a' && c <= 'f' ) nib = c - 'a' + 10;
        else if ( c >= 'A' && c <= 'F' ) nib = c - 'A' + 10;
        else if ( c == ' ' || c == '\t' ) break;
        else return false;
        
        val = ( val << 4 ) | nib;
        s++;
    }
    *out = val;
    return true;
}

static float parse_float( const char *s ) {
    if ( !s ) return 0.0f;
    while ( *s == ' ' || *s == '\t' ) s++;
    bool neg = false;
    if ( *s == '-' ) { neg = true; s++; }
    else if ( *s == '+' ) s++;
    float val = 0.0f;
    float frac = 0.1f;
    bool in_frac = false;
    while ( *s ) {
        char c = *s;
        if ( c >= '0' && c <= '9' ) {
            if ( in_frac ) { val += (float)( c - '0' ) * frac; frac *= 0.1f; }
            else val = val * 10.0f + (float)( c - '0' );
        } else if ( c == '.' && !in_frac ) {
            in_frac = true;
        } else {
            break;
        }
        s++;
    }
    return neg ? -val : val;
}

static uint32_t parse_ulong( const char *s ) {
    if ( !s ) return 0;
    while ( *s == ' ' || *s == '\t' ) s++;
    uint32_t val = 0;
    while ( *s >= '0' && *s <= '9' ) { val = val * 10u + (uint32_t)( *s - '0' ); s++; }
    return val;
}

static void print_fixed( float v, uint8_t dec ) {
    if ( v < 0.0f ) { Serial.print( '-' ); v = -v; }
    uint32_t scaled = (uint32_t)( v * 10000.0f + 0.5f );
    Serial.print( scaled / 10000u );
    if ( dec ) {
        Serial.print( '.' );
        char buf[4];
        uint32_t f = scaled % 10000u;
        for ( uint8_t i = 0; i < 4; i++ ) { buf[i] = (char)( '0' + f % 10u ); f /= 10u; }
        for ( int8_t i = 3; i >= ( int8_t )( 4 - dec ); i-- ) Serial.print( buf[i] );
    }
}

static bool require_init( void ) {
    if ( !g_initialized ) {
        Serial.println( F( "[ADVERTENCIA] Inicializa primero el driver con la tecla 'i'." ) );
        return false;
    }
    return true;
}

static void print_status_line( void ) {
    Serial.print( F( "[ESTADO] PWM Duty: " ) );
    print_fixed( g_duty * 100.0f, 1 );
    Serial.print( F( "% | Dir: " ) );
    Serial.print( g_dir == BRUSHLESS33_DIR_CW ? F( "CW (Horario)" ) : F( "CCW (Antihorario)" ) );
    Serial.print( F( " | nFAULT Pin: " ) );
    Serial.print( g_initialized ? brushless33_get_fault_pin( &motor_ctx ) : 1 );
    Serial.print( F( " | Driver Online: " ) );
    Serial.println( g_initialized ? F( "SI" ) : F( "NO" ) );
}

static void print_menu( void ) {
    static const char g_menu_lines_0[] PROGMEM = "\r\n==================================================================";
    static const char g_menu_lines_1[] PROGMEM = " MCF8316A - BRUSHLESS 33 CLICK - MENÚ DE DEPURACORES Y AJUSTES ";
    static const char g_menu_lines_2[] PROGMEM = "==================================================================";
    static const char g_menu_lines_3[] PROGMEM = "  h             Mostrar este menú de ayuda detallado";
    static const char g_menu_lines_4[] PROGMEM = "  i             Inicializar pines y puerto I2C (Wire a 400 kHz)";
    static const char g_menu_lines_5[] PROGMEM = "  d             Cargar los parámetros por defecto de TI en Shadow RAM";
    static const char g_menu_lines_6[] PROGMEM = "  m             Iniciar auto-configuración MPET (quitar cuerda primero)";
    static const char g_menu_lines_7[] PROGMEM = "  s             Arrancar Timer1 PWM (motor girará con el duty actual)";
    static const char g_menu_lines_8[] PROGMEM = "  x             Detener Timer1 PWM (duty establecido a 0%)";
    static const char g_menu_lines_9[] PROGMEM = "  v <0-100>     Fijar duty cycle PWM directo en porcentaje";
    static const char g_menu_lines_10[] PROGMEM = "  +  / -        Ajustar duty cycle +/- 5%";
    static const char g_menu_lines_11[] PROGMEM = "  f             Invertir sentido de giro (CW <-> CCW)";
    static const char g_menu_lines_12[] PROGMEM = "  fw / fc       Forzar sentido Horario (CW) / Antihorario (CCW)";
    static const char g_menu_lines_13[] PROGMEM = "  b  / r        Frenar motor por hardware / liberar freno";
    static const char g_menu_lines_14[] PROGMEM = "  c             Limpiar fallas lógicas (CLR_FLT enviado)";
    static const char g_menu_lines_15[] PROGMEM = "  t             Leer y decodificar detalladamente registros de falla";
    static const char g_menu_lines_16[] PROGMEM = "  l             Imprimir telemetría actual (RPM mecánicas, Vm, Ibus, Lazo)";
    static const char g_menu_lines_17[] PROGMEM = "  k             Alternar monitoreo de telemetría automática cada 500ms";
    static const char g_menu_lines_18[] PROGMEM = "  e             Vuelco de registros EEPROM principales";
    static const char g_menu_lines_19[] PROGMEM = "  w <add> <val> Escribir registro de 32 bits (hex)";
    static const char g_menu_lines_20[] PROGMEM = "  g <addr>      Leer registro de 32 bits (hex)";
    static const char g_menu_lines_21[] PROGMEM = "  ?             Estado general resumido de pines y PWM";
    static const char g_menu_lines_22[] PROGMEM = "\n  [ CONTROL MANUAL FOC - COEFICIENTES R / L / Ke ]";
    static const char g_menu_lines_23[] PROGMEM = "  p             Mostrar coeficientes provisionales vs guardados en chip";
    static const char g_menu_lines_24[] PROGMEM = "  p r <hex>     Fijar código manual de Resistencia";
    static const char g_menu_lines_25[] PROGMEM = "  p l <hex>     Fijar código manual de Inductancia";
    static const char g_menu_lines_26[] PROGMEM = "  p k <hex>     Fijar código manual de Constante Ke";
    static const char g_menu_lines_27[] PROGMEM = "  p r+ / p r-   Modificar código de resistencia un paso";
    static const char g_menu_lines_28[] PROGMEM = "  p l+ / p l-   Modificar código de inductancia un paso";
    static const char g_menu_lines_29[] PROGMEM = "  p k+ / p k-   Modificar código de Back-EMF un paso";
    static const char g_menu_lines_30[] PROGMEM = "  p apply       Reescribir R, L y Ke provisionales en shadow CLOSED_LOOP2/3";
    static const char g_menu_lines_31[] PROGMEM = "\n  [ AJUSTE VECTORIAL FOC - LIMITES DE CORRIENTE Y CONTROLADORES ]";
    static const char g_menu_lines_32[] PROGMEM = "  p s           Mostrar estado actual de límites, PI y rampas aceleración";
    static const char g_menu_lines_33[] PROGMEM = "  p m <hz>      Velocidad máxima de consigna (MAX_SPEED) en Hz";
    static const char g_menu_lines_34[] PROGMEM = "  p iol <amps>  Límite corriente de Lazo Abierto (OL_ILIMIT)";
    static const char g_menu_lines_35[] PROGMEM = "  p icl <amps>  Límite corriente de Lazo Cerrado (ILIMIT)";
    static const char g_menu_lines_36[] PROGMEM = "  p ilock <amp> Límite de bloqueo ADC (LOCK_ILIMIT)";
    static const char g_menu_lines_37[] PROGMEM = "  p ihw <amps>  Límite de bloqueo por comparador hardware";
    static const char g_menu_lines_38[] PROGMEM = "  p ibus <amp>  Límite de bus de potencia total (BUS_CURRENT_LIMIT), 0 = off";
    static const char g_menu_lines_39[] PROGMEM = "  p buck <150|600> Límite corriente Buck en mA";
    static const char g_menu_lines_40[] PROGMEM = "  p skp <val>   Kp de Velocidad";
    static const char g_menu_lines_41[] PROGMEM = "  p ski <val>   Ki de Velocidad";
    static const char g_menu_lines_42[] PROGMEM = "  p ckp <val>   Kp de Corriente";
    static const char g_menu_lines_43[] PROGMEM = "  p cki <val>   Ki de Corriente";
    static const char g_menu_lines_44[] PROGMEM = "  p a1 <hz/s>   Rampa aceleración lazo abierto A1";
    static const char g_menu_lines_45[] PROGMEM = "  p a2 <hz/s2>  Rampa aceleración lazo abierto A2";
    static const char g_menu_lines_46[] PROGMEM = "  p ac <hz/s>   Aceleración lazo cerrado CL_ACC";
    static const char g_menu_lines_47[] PROGMEM = "  p as <hz/s>   Aceleración transición CL_SLOW_ACC";
    static const char g_menu_lines_48[] PROGMEM = "  p c           Maximizar umbrales de falla de corriente para evitar paradas";
    static const char g_menu_lines_49[] PROGMEM = "\n  [ CONTROL DE VELOCIDAD DIRECTO POR BUS I2C ]";
    static const char g_menu_lines_50[] PROGMEM = "  z             Consultar modo de entrada de velocidad activo";
    static const char g_menu_lines_51[] PROGMEM = "  z on          Habilitar control digital de velocidad por I2C";
    static const char g_menu_lines_52[] PROGMEM = "  z off         Restaurar modo PWM físico (SPEED/D9)";
    static const char g_menu_lines_53[] PROGMEM = "  z <0-100>     Fijar velocidad digital por I2C en porcentaje";
    static const char g_menu_lines_54[] PROGMEM = "==================================================================";
    static const char *const g_menu_lines[] PROGMEM = {
        g_menu_lines_0, g_menu_lines_1, g_menu_lines_2, g_menu_lines_3, g_menu_lines_4, g_menu_lines_5,
        g_menu_lines_6, g_menu_lines_7, g_menu_lines_8, g_menu_lines_9, g_menu_lines_10, g_menu_lines_11,
        g_menu_lines_12, g_menu_lines_13, g_menu_lines_14, g_menu_lines_15, g_menu_lines_16, g_menu_lines_17,
        g_menu_lines_18, g_menu_lines_19, g_menu_lines_20, g_menu_lines_21, g_menu_lines_22, g_menu_lines_23,
        g_menu_lines_24, g_menu_lines_25, g_menu_lines_26, g_menu_lines_27, g_menu_lines_28, g_menu_lines_29,
        g_menu_lines_30, g_menu_lines_31, g_menu_lines_32, g_menu_lines_33, g_menu_lines_34, g_menu_lines_35,
        g_menu_lines_36, g_menu_lines_37, g_menu_lines_38, g_menu_lines_39, g_menu_lines_40, g_menu_lines_41,
        g_menu_lines_42, g_menu_lines_43, g_menu_lines_44, g_menu_lines_45, g_menu_lines_46, g_menu_lines_47,
        g_menu_lines_48, g_menu_lines_49, g_menu_lines_50, g_menu_lines_51, g_menu_lines_52, g_menu_lines_53,
        g_menu_lines_54,
    };
    Serial.print( F( "  Motor: " ) ); Serial.print( MOTOR_KV ); Serial.print( F( " KV, " ) );
    Serial.print( MOTOR_POLE_PAIRS ); Serial.println( F( " pares de polos (14 polos físicos)" ) );
    for ( uint8_t i = 0; i < (uint8_t)( sizeof( g_menu_lines ) / sizeof( g_menu_lines[0] ) ); i++ )
        Serial.println( (const __FlashStringHelper *)pgm_read_word( &g_menu_lines[i] ) );
}