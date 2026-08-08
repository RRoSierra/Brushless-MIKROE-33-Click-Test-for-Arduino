/*!
 * @file main.cpp
 * @brief Menu UART para probar el modulo Brushless 33 (MCF8316A) con un
 * motor A2212/15T 930KV en un Arduino Nano (ATmega328P, 16 MHz).
 * @details Comandos por Serial a 115200 baud. El PWM de velocidad sale por
 * el pin 9 (Timer1, 5 kHz) porque el analogWrite estandar del Nano solo
 * genera 490/980 Hz, demasiado bajo para el MCF8316A (rango 1-10 kHz).
 */

#include <Arduino.h>
#include <stdlib.h>
#include <ctype.h>

#include "brushless33.h"

#define PIN_SPEED   9    // PWM del Timer1 (OCR1A) hacia el pin SPEED del click
#define PIN_BRAKE   4    // BRAKE (AN en MikroBUS), activo alto
#define PIN_DIR     5    // DIR (RST), bajo = CCW, alto = CW
#define PIN_FAULT   6    // FAULT (INT), activo bajo

#define WAKE_DUTY   0.10f   // duty minimo de arranque (el demo MikroE arranca en 0.1)
#define WAKE_MS     100UL   // duracion del pulso de despertar
#define RAMP_MS     8000UL  // rampa de arranque 0 -> 100 % en 8 s
#define RAMP_DOWN_MS 3000UL // rampa de parada 100 -> 0 % en 3 s

#define POLE_PAIRS  7    // pares de polos del A2212 930KV (14 polos fisicos / 2)

#define REG_MTR_PARAMS 0x000E6ul // MTR_PARAMS: MOTOR_R/BEMF/L tras MPET (0 si no completo)

static brushless33_t brushless;

static bool motor_running = false;
static bool ramp_active = false;
static float cur_duty = 0.0f;
static float ramp_from = 0.0f;
static float ramp_to = 0.0f;
static unsigned long ramp_start_ms = 0;
static unsigned long ramp_duration_ms = 0;
static unsigned long wake_start_ms = 0;
static bool dir_cw = true;
static bool brake_on = false;
static bool tele_stream = false;      // streaming continuo de telemetria (Serial Plotter)
static unsigned long last_tele_ms = 0;

static void begin_ramp ( float from, float to, unsigned long dur_ms )
{
    ramp_from = from;
    ramp_to = to;
    ramp_duration_ms = dur_ms;
    ramp_start_ms = millis( );
    ramp_active = true;
}

static void start_motor ( void )
{
    brushless33_release_brake ( &brushless );
    brake_on = false;
    brushless33_set_duty_cycle ( &brushless, WAKE_DUTY );
    cur_duty = WAKE_DUTY;
    wake_start_ms = millis( );
    ramp_active = false;
    motor_running = true;
    Serial.println( F( "Motor: arrancando..." ) );
}

static void stop_motor ( void )
{
    if ( ramp_active && ramp_to > ramp_from )
    {
        ramp_to = 0.0f;   // invertir una rampa en curso
    }
    else
    {
        begin_ramp ( cur_duty, 0.0f, RAMP_DOWN_MS );
    }
    motor_running = false;
    Serial.println( F( "Motor: deteniendo..." ) );
}

static void set_duty_direct ( float duty )
{
    duty = constrain ( duty, 0.0f, 1.0f );
    ramp_active = false;
    brushless33_set_duty_cycle ( &brushless, duty );
    cur_duty = duty;
    if ( duty > 0.0f )
    {
        motor_running = true;
    }
}

static void update_ramp ( void )
{
    if ( !ramp_active )
    {
        return;
    }
    float t = ( float )( millis( ) - ramp_start_ms ) / ( float )ramp_duration_ms;
    if ( t >= 1.0f )
    {
        t = 1.0f;
        ramp_active = false;
    }
    float duty = ramp_from + ( ramp_to - ramp_from ) * t;
    brushless33_set_duty_cycle ( &brushless, duty );
    cur_duty = duty;
}

static void decode_gate_faults ( uint32_t flt )
{
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_DRIVER_FLT ) Serial.println( F( "  DRIVER_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BK_FLT )     Serial.println( F( "  BK_FLT (freno)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP )        Serial.println( F( "  OCP (sobrecorriente)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_NPOR )       Serial.println( F( "  NPOR (reset)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OVP )        Serial.println( F( "  OVP (sobrevoltaje)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OT )         Serial.println( F( "  OT (sobre-temperatura)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OTW )        Serial.println( F( "  OTW (warning OT)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_TSD )        Serial.println( F( "  TSD (apagado termico)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HC )     Serial.println( F( "  OCP_HC" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LC )     Serial.println( F( "  OCP_LC" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HB )     Serial.println( F( "  OCP_HB" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LB )     Serial.println( F( "  OCP_LB" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HA )     Serial.println( F( "  OCP_HA" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LA )     Serial.println( F( "  OCP_LA" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OTP_ERR )    Serial.println( F( "  OTP_ERR" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_OCP )   Serial.println( F( "  BUCK_OCP" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_UV )    Serial.println( F( "  BUCK_UV (bajo voltaje buck)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_VCP_UV )     Serial.println( F( "  VCP_UV" ) );
}

static void decode_controller_faults ( uint32_t flt )
{
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_CONTROLLER_FLT ) Serial.println( F( "  CONTROLLER_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_FREQ_FLT )   Serial.println( F( "  IPD_FREQ_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_T1_FLT )     Serial.println( F( "  IPD_T1_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_T2_FLT )     Serial.println( F( "  IPD_T2_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_BUS_C_LIM_STAT ) Serial.println( F( "  BUS_C_LIM_STAT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_IPD_FLT )   Serial.println( F( "  MPET_IPD_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_BEMF_FLT )  Serial.println( F( "  MPET_BEMF_FLT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_SPEED )      Serial.println( F( "  ABN_SPEED (velocidad anormal)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_BEMF )       Serial.println( F( "  ABN_BEMF" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_NO_MTR )         Serial.println( F( "  NO_MTR (motor no detectado)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_LCK )        Serial.println( F( "  MTR_LCK (motor bloqueado)" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_LCK_ILIMIT )     Serial.println( F( "  LCK_ILIMIT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_HW_LOCK_ILIMIT ) Serial.println( F( "  HW_LOCK_ILIMIT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_UNDER_V )    Serial.println( F( "  MTR_UNDER_V" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_OVER_V )     Serial.println( F( "  MTR_OVER_V" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_SPEED_LOOP_SAT ) Serial.println( F( "  SPEED_LOOP_SAT" ) );
    if ( flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_CURR_LOOP_SAT )  Serial.println( F( "  CURR_LOOP_SAT" ) );
}

static void print_faults ( void )
{
    uint32_t gate = 0;
    uint32_t controller = 0;
    brushless33_read_fault ( &brushless, &gate, &controller );
    Serial.println( F( "Fallas registradas:" ) );
    Serial.print  ( F( "  Gate driver 0x" ) );
    Serial.println( gate, HEX );
    decode_gate_faults ( gate );
    Serial.print  ( F( "  Controlador 0x" ) );
    Serial.println( controller, HEX );
    decode_controller_faults ( controller );
    if ( ( gate == 0 ) && ( controller == 0 ) )
    {
        Serial.println( F( "  (sin fallas)" ) );
    }
}

static void print_telemetry ( void )
{
    Serial.print  ( F( "RPM: " ) );
    Serial.println( brushless33_read_speed_rpm ( &brushless ) );
    Serial.print  ( F( "Vm:  " ) );
    Serial.print  ( brushless33_read_vm_voltage ( &brushless ), 2 );
    Serial.println( F( " V" ) );
    Serial.print  ( F( "Ibus:" ) );
    Serial.print  ( brushless33_read_bus_current ( &brushless ), 2 );
    Serial.println( F( " A" ) );
}

static void print_system_info ( void )
{
    uint32_t algo = 0;
    uint32_t mtr = 0;
    uint32_t mpet = 0;
    uint32_t val = 0;

    Serial.println( F( "--- Estado del chip ---" ) );
    brushless33_read_reg_32 ( &brushless, BRUSHLESS33_RREG_SYS_STATUS_ALGO, &algo );
    Serial.print  ( F( "ALGO_STATUS 0x" ) );
    Serial.print  ( algo, HEX );
    Serial.print  ( F( "  DUTY_CMD=" ) );
    Serial.print  ( ( ( ( algo >> 4 ) & 0xFFF ) * 100 ) / 4095 );
    Serial.print  ( F( " %  VOLT_MAG=" ) );
    Serial.print  ( ( ( ( algo >> 16 ) & 0xFFFF ) * 100 ) / 32768 );
    Serial.print  ( F( " %  SYS_EN=" ) );
    Serial.println( ( algo & 0x00000004UL ) ? F( "1" ) : F( "0" ) );

    brushless33_read_reg_32 ( &brushless, REG_MTR_PARAMS, &mtr );
    Serial.print  ( F( "MTR_PARAMS 0x" ) );
    Serial.print  ( mtr, HEX );
    Serial.print  ( F( "  R=" ) );
    Serial.print  ( ( mtr >> 24 ) & 0xFF );
    Serial.print  ( F( "  BEMF=" ) );
    Serial.print  ( ( mtr >> 16 ) & 0xFF );
    Serial.print  ( F( "  L=" ) );
    Serial.println( ( mtr >> 8 ) & 0xFF );

    brushless33_read_reg_32 ( &brushless, BRUSHLESS33_RREG_SYS_STATUS_ALGO_MPET, &mpet );
    Serial.print  ( F( "MPET_STATUS 0x" ) );
    Serial.print  ( mpet, HEX );
    Serial.print  ( F( "  R=" ) );
    Serial.print  ( ( mpet >> 28 ) & 0xF, HEX );
    Serial.print  ( F( "  L=" ) );
    Serial.print  ( ( mpet >> 24 ) & 0xF, HEX );
    Serial.print  ( F( "  KE=" ) );
    Serial.print  ( ( mpet >> 20 ) & 0xF, HEX );
    Serial.print  ( F( "  MECH=" ) );
    Serial.println( ( mpet >> 16 ) & 0xF, HEX );

    Serial.println( F( "Config leida (debe coincidir con defaults):" ) );
    brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, &val );
    Serial.print  ( F( "  PIN_CONFIG 0x" ) );
    Serial.println( val, HEX );
    brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1, &val );
    Serial.print  ( F( "  PERI_CONFIG1 0x" ) );
    Serial.println( val, HEX );
    brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_HW_CFG_DEVICE_CONFIG2, &val );
    Serial.print  ( F( "  DEVICE_CONFIG2 0x" ) );
    Serial.println( val, HEX );
    brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, &val );
    Serial.print  ( F( "  ISD_CONFIG 0x" ) );
    Serial.println( val, HEX );

    Serial.print  ( F( "  Pin FAULT: " ) );
    Serial.println( brushless33_get_fault_pin ( &brushless ) ? F( "alto (ok)" ) : F( "BAJO (falla!)" ) );
    print_telemetry( );
}

static void print_status ( void )
{
    Serial.println( F( "Estado:" ) );
    Serial.print  ( F( "  Motor: " ) );
    Serial.println( motor_running ? F( "en marcha" ) : F( "detenido" ) );
    Serial.print  ( F( "  Duty: " ) );
    Serial.print  ( ( int )( cur_duty * 100.0f ) );
    Serial.println( F( " %" ) );
    Serial.print  ( F( "  Direccion: " ) );
    Serial.println( dir_cw ? F( "CW" ) : F( "CCW" ) );
    Serial.print  ( F( "  Freno: " ) );
    Serial.println( brake_on ? F( "ACTIVADO" ) : F( "liberado" ) );
    Serial.print  ( F( "  Pin FAULT: " ) );
    Serial.println( brushless33_get_fault_pin ( &brushless ) ? F( "alto (ok)" ) : F( "BAJO (falla!)" ) );
    Serial.print  ( F( "  Rampa: " ) );
    Serial.println( ramp_active ? F( "en curso" ) : F( "inactiva" ) );
}

static void save_config_to_eeprom ( void )
{
    Serial.println( F( "Guardando configuracion en EEPROM..." ) );
    // Escribir la clave de acceso EEPROM_WRITE (0x80000000) + key 0xA5 (0x0A500000)
    if ( brushless33_write_reg_32 ( &brushless, BRUSHLESS33_RREG_DEV_CTRL, 0x8A500000ul ) == BRUSHLESS33_OK )
    {
        delay ( 100 );
        Serial.println( F( "Configuracion grabada en EEPROM (permanente)" ) );
    }
    else
    {
        Serial.println( F( "ERROR: fallo I2C al grabar en EEPROM" ) );
    }
}

static void configure_max_speed_rpm ( uint32_t rpm_target )
{
    // RPM mecanicas -> Hz electricos: Hz = (RPM / 60) * POLE_PAIRS.
    // LSB de MAX_SPEED = 1/6 Hz, registro de 14 bits (CLOSED_LOOP4).
    float speed_hz = ( ( float ) rpm_target / 60.0f ) * ( float ) POLE_PAIRS;
    uint32_t reg_val = ( uint32_t )( speed_hz * 6.0f );
    if ( reg_val > 0x3FFF )
    {
        reg_val = 0x3FFF;
    }

    Serial.print  ( F( "MAX_SPEED: " ) );
    Serial.print  ( rpm_target );
    Serial.print  ( F( " RPM (" ) );
    Serial.print  ( speed_hz, 2 );
    Serial.print  ( F( " Hz elec, reg 0x" ) );
    Serial.print  ( reg_val, HEX );
    Serial.println( F( " )" ) );

    uint32_t cl4_val = 0;
    if ( brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4_val ) == BRUSHLESS33_OK )
    {
        cl4_val = ( cl4_val & ~0x3FFFul ) | reg_val;
        if ( brushless33_write_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, cl4_val ) == BRUSHLESS33_OK )
        {
            Serial.println( F( "  CLOSED_LOOP4 (MAX_SPEED) actualizado en shadow" ) );
        }
    }
}

static void write_manual_resistance ( uint8_t res_code )
{
    uint32_t cl2_val = 0;
    if ( brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2_val ) == BRUSHLESS33_OK )
    {
        cl2_val = ( cl2_val & ~BRUSHLESS33_CLOSED_LOOP2_MOTOR_RES_MASK ) | ( ( uint32_t ) res_code << 8 );
        if ( brushless33_write_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, cl2_val ) == BRUSHLESS33_OK )
        {
            Serial.print  ( F( "MOTOR_RES inyectado en shadow: 0x" ) );
            Serial.println( res_code, HEX );
        }
    }
}

static void write_manual_inductance ( uint8_t ind_code )
{
    uint32_t cl2_val = 0;
    if ( brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2_val ) == BRUSHLESS33_OK )
    {
        cl2_val = ( cl2_val & ~BRUSHLESS33_CLOSED_LOOP2_MOTOR_IND_MASK ) | ( uint32_t ) ind_code;
        if ( brushless33_write_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, cl2_val ) == BRUSHLESS33_OK )
        {
            Serial.print  ( F( "MOTOR_IND inyectado en shadow: 0x" ) );
            Serial.println( ind_code, HEX );
        }
    }
}

static void write_manual_bemf ( uint8_t bemf_code )
{
    uint32_t cl3_val = 0;
    if ( brushless33_read_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3_val ) == BRUSHLESS33_OK )
    {
        cl3_val = ( cl3_val & ~BRUSHLESS33_CLOSED_LOOP3_MOTOR_BEMF_CONST_MASK ) | ( ( uint32_t ) bemf_code << 23 );
        if ( brushless33_write_reg_32 ( &brushless, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, cl3_val ) == BRUSHLESS33_OK )
        {
            Serial.print  ( F( "MOTOR_BEMF_CONST inyectado en shadow: 0x" ) );
            Serial.println( bemf_code, HEX );
        }
    }
}

static void print_help ( void )
{
    Serial.println( F( "--- Menu Brushless 33 (MCF8316A) ---" ) );
    Serial.println( F( "[ Control de motor ]" ) );
    Serial.println( F( "  1      arrancar motor (rampa 0->100 % en 8 s)" ) );
    Serial.println( F( "  0      detener motor (rampa de 3 s)" ) );
    Serial.println( F( "  d<n>   duty directo 0-100 % (ej. d25)" ) );
    Serial.println( F( "  r<n>   rampa al n % en 5 s (ej. r50)" ) );
    Serial.println( F( "  w      direccion CW" ) );
    Serial.println( F( "  c      direccion CCW" ) );
    Serial.println( F( "  b      alternar freno (brake)" ) );
    Serial.println( F( "[ Telemetria y diagnostico ]" ) );
    Serial.println( F( "  t      telemetria (RPM, Vm, Ibus)" ) );
    Serial.println( F( "  p      alternar streaming continuo (Serial Plotter)" ) );
    Serial.println( F( "  i      info completa del chip (DUTY_CMD, VOLT_MAG, MPET, config)" ) );
    Serial.println( F( "  s      estado general" ) );
    Serial.println( F( "  f      leer y decodificar fallas" ) );
    Serial.println( F( "  x      limpiar fallas" ) );
    Serial.println( F( "[ Ajuste FOC y memoria ]" ) );
    Serial.println( F( "  m      auto-configuracion MPET (calibrar motor, 5-10 s)" ) );
    Serial.println( F( "  v<n>   velocidad maxima MAX_SPEED en RPM (ej. v3500)" ) );
    Serial.println( F( "  e      grabar configuracion en EEPROM (permanente)" ) );
    Serial.println( F( "  R<hex> inyectar Resistencia MOTOR_RES (ej. R0xA0)" ) );
    Serial.println( F( "  L<hex> inyectar Inductancia MOTOR_IND (ej. L0x08)" ) );
    Serial.println( F( "  K<hex> inyectar BEMF MOTOR_BEMF_CONST (ej. K0x25)" ) );
    Serial.println( F( "[ Acceso de bajo nivel ]" ) );
    Serial.println( F( "  g<hex> leer registro 32-bit (ej. gE4, gA4, g80)" ) );
    Serial.println( F( "  h      ayuda (esto)" ) );
}

static void handle_command ( char *cmd )
{
    char c = tolower ( ( unsigned char )cmd[ 0 ] );
    int val = atoi ( cmd + 1 );
    float duty;

    switch ( c )
    {
        case 'h':
            print_help( );
            break;

        case '1':
            start_motor( );
            break;

        case '0':
            stop_motor( );
            break;

        case 'd':
            duty = val / 100.0f;
            Serial.print( F( "Duty directo: " ) );
            Serial.print( ( int )( duty * 100.0f ) );
            Serial.println( F( " %" ) );
            set_duty_direct ( duty );
            break;

        case 'r':
            if ( ( val < 0 ) || ( val > 100 ) )
            {
                Serial.println( F( "r<n>: n debe estar entre 0 y 100" ) );
            }
            else
            {
                float to = val / 100.0f;
                if ( to == 0.0f )
                {
                    stop_motor( );
                }
                else
                {
                    begin_ramp ( cur_duty, to, 5000UL );
                    motor_running = true;
                    Serial.println( F( "Rampa iniciada" ) );
                }
            }
            break;

        case 'w':
            brushless33_set_direction ( &brushless, BRUSHLESS33_DIR_CW );
            dir_cw = true;
            Serial.println( F( "Direccion: CW" ) );
            break;

        case 'c':
            brushless33_set_direction ( &brushless, BRUSHLESS33_DIR_CCW );
            dir_cw = false;
            Serial.println( F( "Direccion: CCW" ) );
            break;

        case 'b':
            brake_on = !brake_on;
            if ( brake_on )
            {
                brushless33_pull_brake ( &brushless );
                Serial.println( F( "Freno: ACTIVADO" ) );
            }
            else
            {
                brushless33_release_brake ( &brushless );
                Serial.println( F( "Freno: liberado" ) );
            }
            break;

        case 'f':
            print_faults( );
            break;

        case 'x':
            brushless33_clear_fault ( &brushless );
            Serial.println( F( "Fallas limpiadas" ) );
            break;

        case 'm':
            ramp_active = false;
            motor_running = false;
            cur_duty = 0.0f;
            brushless33_run_auto_mpet ( &brushless );
            cur_duty = 0.0f;   // la rutina apaga el PWM al terminar
            break;

        case 'e':
            save_config_to_eeprom( );
            break;

        case 't':
            print_telemetry( );
            break;

        case 'p':
            tele_stream = !tele_stream;
            if ( tele_stream )
            {
                Serial.println( F( "Streaming de telemetria: activo (RPM,Vm,ImA)" ) );
            }
            else
            {
                Serial.println( F( "Streaming de telemetria: detenido" ) );
            }
            break;

        case 'i':
            print_system_info( );
            break;

        case 'g':
        {
            uint32_t addr = ( uint32_t ) strtoul ( cmd + 1, NULL, 16 );
            uint32_t val = 0;
            if ( brushless33_read_reg_32 ( &brushless, addr, &val ) == BRUSHLESS33_OK )
            {
                Serial.print( F( "Reg 0x" ) );
                Serial.print( addr, HEX );
                Serial.print( F( " = 0x" ) );
                Serial.println( val, HEX );
            }
            else
            {
                Serial.println( F( "Error leyendo registro (I2C fallo o CRC)" ) );
            }
            break;
        }

        case 'v':
            if ( val > 0 )
            {
                configure_max_speed_rpm ( ( uint32_t ) val );
            }
            else
            {
                Serial.println( F( "v<n>: ingresa RPM validas (ej. v3500)" ) );
            }
            break;

        case 's':
            print_status( );
            break;

        default:
            // Accesos rapidos de inyeccion manual FOC (primera letra en mayuscula)
            if ( cmd[ 0 ] == 'R' )
            {
                write_manual_resistance ( ( uint8_t ) strtoul ( cmd + 1, NULL, 16 ) );
            }
            else if ( cmd[ 0 ] == 'L' )
            {
                write_manual_inductance ( ( uint8_t ) strtoul ( cmd + 1, NULL, 16 ) );
            }
            else if ( cmd[ 0 ] == 'K' )
            {
                write_manual_bemf ( ( uint8_t ) strtoul ( cmd + 1, NULL, 16 ) );
            }
            else
            {
                Serial.print( F( "Comando desconocido: " ) );
                Serial.println( cmd );
                print_help( );
            }
            break;
    }
}

void setup ( void )
{
    Serial.begin ( 115200 );
    delay ( 200 );

    brushless33_cfg_t cfg;
    brushless33_cfg_setup ( &cfg );
    BRUSHLESS33_MAP_PINS ( cfg, A5, A4, PIN_BRAKE, PIN_DIR, PIN_SPEED, PIN_FAULT );

    if ( brushless33_init ( &brushless, &cfg ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "ERROR: fallo brushless33_init" ) );
        for ( ; ; ) ;
    }
    Serial.println( F( "Driver inicializado" ) );

    // Despertar el chip antes de configurarlo: si el pin SPEED queda en LOW,
    // el MCF8316A entra en sleep a los ~20 ms y deshabilita el bus I2C, con lo
    // que los writes de default_cfg fallarian y quedaria en config de fabrica.
    brushless33_set_duty_cycle ( &brushless, 0.5f );
    brushless33_pwm_start ( &brushless );
    delay ( 100 );
    brushless33_set_duty_cycle ( &brushless, 0.0f );
    
    if ( brushless33_default_cfg ( &brushless ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "ERROR: fallo brushless33_default_cfg (revisar I2C/alimentacion)" ) );
    }
    else
    {
        Serial.println( F( "Configuracion por defecto aplicada" ) );
    }

    print_help( );
}

static char cmd_buf[ 24 ];
static uint8_t cmd_len = 0;

void loop ( void )
{
    while ( Serial.available( ) > 0 )
    {
        char ch = Serial.read( );
        if ( ( ch == '\n' ) || ( ch == '\r' ) )
        {
            if ( cmd_len > 0 )
            {
                cmd_buf[ cmd_len ] = '\0';
                handle_command ( cmd_buf );
                cmd_len = 0;
            }
        }
        else if ( cmd_len < sizeof ( cmd_buf ) - 1 )
        {
            cmd_buf[ cmd_len++ ] = ch;
        }
    }

    if ( motor_running && ( brushless33_get_fault_pin ( &brushless ) == 0 ) )
    {
        Serial.println( F( "!!! FALLA: pin FAULT en bajo -> motor detenido" ) );
        brushless33_set_duty_cycle ( &brushless, 0.0f );
        cur_duty = 0.0f;
        ramp_active = false;
        motor_running = false;
        print_faults( );
    }

    if ( motor_running && !ramp_active && ( millis( ) - wake_start_ms ) >= WAKE_MS )
    {
        begin_ramp ( WAKE_DUTY, 1.0f, RAMP_MS );
    }

    update_ramp( );

    if ( tele_stream && ( millis( ) - last_tele_ms ) >= 100UL )
    {
        last_tele_ms = millis( );
        Serial.print  ( brushless33_read_speed_rpm ( &brushless ) );
        Serial.print  ( F( "," ) );
        Serial.print  ( brushless33_read_vm_voltage ( &brushless ), 2 );
        Serial.print  ( F( "," ) );
        Serial.println( brushless33_read_bus_current ( &brushless ) * 1000.0f, 1 );
    }
}
