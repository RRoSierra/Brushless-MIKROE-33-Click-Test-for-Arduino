/****************************************************************************
 * main.cpp
 * ---------------------------------------------------------------------
 * Menu serial de debug / configuracion / operacion para el driver
 * MCF8316A (Brushless 33 Click - MikroE) sobre Arduino Nano.
 *
 * Motor objetivo: 930 KV, 7 pares de polos.
 *
 * Pines usados (definidos por el usuario):
 *   PIN_SPEED = 9  -> PWM Timer1 (OCR1A) hacia SPEED del click
 *   PIN_BRAKE = 4  -> BRAKE (AN),  activo alto
 *   PIN_DIR   = 5  -> DIR   (RST), bajo = CCW, alto = CW
 *   PIN_FAULT = 6  -> FAULT (INT), activo bajo
 *   I2C       -> A4 (SDA) / A5 (SCL), manejado por Wire dentro de la libreria
 *
 * Conjunto de comandos (linea terminada en '\n', se puede usar el monitor
 * serie de Arduino IDE con "Newline" o "Both NL & CR"):
 *
 *   h                 - Muestra este menu
 *   i                 - Inicializa el driver (pines + I2C)
 *   d                 - Carga configuracion por defecto (EEPROM) del driver
 *   m                 - Ejecuta auto-configuracion MPET (mide R, L, Ke)
 *   s                 - Arranca PWM (motor gira con el duty actual)
 *   x                 - Detiene PWM (duty 0, motor en freewheel)
 *   v <0-100>         - Fija el duty cycle en % (ej: "v 25")
 *   +                 - Incrementa duty 5%
 *   -                 - Decrementa duty 5%
 *   f                 - Alterna direccion (CW <-> CCW)
 *   fw                - Fuerza direccion CW
 *   fc                - Fuerza direccion CCW
 *   b                 - Activa freno (BRAKE = alto)
 *   r                 - Libera freno (BRAKE = bajo)
 *   c                 - Limpia fallas latentes (CLR_FLT)
 *   t                 - Lee y decodifica registros de falla + pin FAULT
 *   l                 - Lee telemetria puntual (RPM, VM, Ibus, estado algo)
 *   k                 - Alterna modo monitor continuo (telemetria cada 500 ms)
 *   w <addr_hex> <data_hex> - Escribe un registro de 32 bits (debug)
 *   g <addr_hex>      - Lee un registro de 32 bits y lo imprime (debug)
 *   e                 - Vuelca (dump) los registros EEPROM principales
 *   ?                 - Estado general resumido (duty, dir, freno, fault pin)
 *
 * NOTA: este archivo asume que brushless33.h / brushless33.cpp (version
 * adaptada a Arduino, HAL MikroE reemplazado por Wire + Timer1) estan en
 * la misma carpeta del sketch.
 ****************************************************************************/

#include <Arduino.h>
#include "brushless33.h"

// ------------------------------------------------------------------------
// Definicion de pines (segun hardware del usuario)
// ------------------------------------------------------------------------
#define PIN_SPEED   9    // PWM del Timer1 (OCR1A) hacia el pin SPEED del click
#define PIN_BRAKE   4    // BRAKE (AN en MikroBUS), activo alto
#define PIN_DIR     5    // DIR (RST), bajo = CCW, alto = CW
#define PIN_FAULT   6    // FAULT (INT), activo bajo

// ------------------------------------------------------------------------
// Datos del motor (solo para mostrar en pantalla / referencia de calculo,
// el MCF8316A obtiene R, L y Ke reales mediante la rutina MPET)
// ------------------------------------------------------------------------
#define MOTOR_KV          930
#define MOTOR_POLE_PAIRS  7

// ------------------------------------------------------------------------
// Parametros de motor medidos MANUALMENTE con tester/osciloscopio
// (alternativa u complemento a la auto-configuracion MPET).
//
//   R_PH (fase-fase)   = 0.42333 Ohm  ->  R fase-neutro = 0.2116 Ohm -> codigo 0x4D
//   L_PH (fase-fase)   = 0.027 mH     ->  L fase-neutro = 0.0135 mH  -> codigo 0x08 (0x09 alterno)
//   Kt_PH_N (BEMF)     = E=352mV, tE=27.3ms -> 5.54 mV/Hz            -> codigo 0x21
//
// Estos codigos van en:
//   CLOSED_LOOP2 (0x8A): MOTOR_RES bits[15:8], MOTOR_IND bits[7:0]
//   CLOSED_LOOP3 (0x8C): MOTOR_BEMF_CONST bits[30:23]
// Se pueden ajustar en caliente desde el menu serial con el comando 'p'.
// ------------------------------------------------------------------------
static uint8_t g_motor_res_code  = 0x4D;  // MOTOR_RES  (0.2116 Ohm medido)
static uint8_t g_motor_ind_code  = 0x08;  // MOTOR_IND  (0.0135 mH medido; alterno 0x09)
static uint8_t g_motor_bemf_code = 0x21;  // MOTOR_BEMF_CONST (5.54 mV/Hz medido)

// ------------------------------------------------------------------------
// Objetos del driver
// ------------------------------------------------------------------------
static brushless33_t     motor_ctx;
static brushless33_cfg_t motor_cfg;

// ------------------------------------------------------------------------
// Estado local de la aplicacion
// ------------------------------------------------------------------------
static bool     g_initialized   = false;
static bool     g_monitor_mode  = false;
static float    g_duty          = 0.0f;      // 0.0 .. 1.0
static uint8_t  g_dir           = BRUSHLESS33_DIR_CW;
static uint32_t g_last_monitor  = 0;
static const uint32_t MONITOR_PERIOD_MS = 500;

// ------------------------------------------------------------------------
// Buffer de linea serial
// ------------------------------------------------------------------------
static char     g_line[64];
static uint8_t  g_line_len = 0;

// =========================================================================
// Utilidades de impresion
// =========================================================================
static void print_hex32( const __FlashStringHelper *label, uint32_t val )
{
    Serial.print( label );
    Serial.print( F( "0x" ) );
    if ( val < 0x10000000ul ) Serial.print( '0' );
    if ( val < 0x1000000ul )  Serial.print( '0' );
    if ( val < 0x100000ul )   Serial.print( '0' );
    if ( val < 0x10000ul )    Serial.print( '0' );
    if ( val < 0x1000ul )     Serial.print( '0' );
    if ( val < 0x100ul )      Serial.print( '0' );
    if ( val < 0x10ul )       Serial.print( '0' );
    Serial.println( val, HEX );
}

static void print_menu( void )
{
    Serial.println( F( "\r\n==================================================" ) );
    Serial.println( F( " MCF8316A - Brushless 33 Click - Menu Serial (Nano)" ) );
    Serial.print  ( F( " Motor: " ) );
    Serial.print  ( MOTOR_KV );
    Serial.print  ( F( " KV, " ) );
    Serial.print  ( MOTOR_POLE_PAIRS );
    Serial.println( F( " pares de polos" ) );
    Serial.println( F( "==================================================" ) );
    Serial.println( F( " h            Mostrar este menu" ) );
    Serial.println( F( " i            Inicializar driver (pines + I2C)" ) );
    Serial.println( F( " d            Cargar configuracion por defecto (EEPROM)" ) );
    Serial.println( F( " m            Ejecutar auto-configuracion MPET" ) );
    Serial.println( F( " s            Arrancar PWM" ) );
    Serial.println( F( " x            Detener PWM (duty 0)" ) );
    Serial.println( F( " v <0-100>    Fijar duty cycle en %  (ej: v 25)" ) );
    Serial.println( F( " +  / -       Duty +5% / -5%" ) );
    Serial.println( F( " f            Alternar direccion CW/CCW" ) );
    Serial.println( F( " fw / fc      Forzar direccion CW / CCW" ) );
    Serial.println( F( " b  / r       Activar / liberar freno" ) );
    Serial.println( F( " c            Limpiar fallas (CLR_FLT)" ) );
    Serial.println( F( " t            Leer y decodificar fallas" ) );
    Serial.println( F( " l            Telemetria puntual (RPM, VM, Ibus)" ) );
    Serial.println( F( " k            Alternar monitor continuo (cada 500ms)" ) );
    Serial.println( F( " w AAAA DDDDDDDD   Escribir registro 32b (hex, sin 0x)" ) );
    Serial.println( F( " g AAAA            Leer registro 32b (hex, sin 0x)" ) );
    Serial.println( F( " e            Dump de registros EEPROM principales" ) );
    Serial.println( F( " ?            Estado general resumido" ) );
    Serial.println( F( "--- Parametros de motor medidos manualmente (R/L/Ke) ---" ) );
    Serial.println( F( " p            Mostrar codigos pendientes vs. los activos en el chip" ) );
    Serial.println( F( " p r <hex>    Fijar MOTOR_RES  y aplicar   (ej: p r 4D)" ) );
    Serial.println( F( " p l <hex>    Fijar MOTOR_IND  y aplicar   (ej: p l 08)" ) );
    Serial.println( F( " p k <hex>    Fijar MOTOR_BEMF_CONST y aplicar (ej: p k 21)" ) );
    Serial.println( F( " p r+ / p r-  Ajustar MOTOR_RES  un paso y reaplicar" ) );
    Serial.println( F( " p l+ / p l-  Ajustar MOTOR_IND  un paso y reaplicar" ) );
    Serial.println( F( " p k+ / p k-  Ajustar MOTOR_BEMF_CONST un paso y reaplicar" ) );
    Serial.println( F( " p apply      Reescribir los 3 codigos pendientes en CLOSED_LOOP2/3" ) );
    Serial.println( F( "--- Configuracion de Limites de Velocidad y Corriente ---" ) );
    Serial.println( F( " p m <hz>     Ajustar Velocidad Maxima (MAX_SPEED) en Hz electricos (ej: p m 1300)" ) );
    Serial.println( F( " p i <amp>    Ajustar Limite de Corriente (ILIMIT) en Amperios (ej: p i 3.5)" ) );
    Serial.println( F( " p c          Maximizar umbrales de falla de corriente (LOCK_ILIMIT a 8A y mayor deglitch)" ) );
    Serial.println( F( "--- Control de velocidad por I2C (alternativa al PWM en D9) ---" ) );
    Serial.println( F( " z            Mostrar el SPEED_MODE actual (PIN_CONFIG)" ) );
    Serial.println( F( " z on         Cambiar SPEED_MODE a I2C (10b); D9 deja de controlar velocidad" ) );
    Serial.println( F( " z off        Volver a SPEED_MODE = PWM (01b), D9 vuelve a controlar" ) );
    Serial.println( F( " z <0-100>    En modo I2C, fija velocidad via ALGO_CTRL1.DIGITAL_SPEED_CTRL" ) );
    Serial.println( F( "==================================================" ) );
}

static void print_status_line( void )
{
    Serial.print  ( F( "[Estado] duty=" ) );
    Serial.print  ( g_duty * 100.0f, 1 );
    Serial.print  ( F( "%  dir=" ) );
    Serial.print  ( g_dir == BRUSHLESS33_DIR_CW ? F( "CW" ) : F( "CCW" ) );
    Serial.print  ( F( "  FAULTn=" ) );
    Serial.print  ( g_initialized ? brushless33_get_fault_pin( &motor_ctx ) : 1 );
    Serial.print  ( F( "  init=" ) );
    Serial.println( g_initialized ? F( "SI" ) : F( "NO" ) );
}

static bool require_init( void )
{
    if ( !g_initialized )
    {
        Serial.println( F( "Error: primero ejecute 'i' para inicializar el driver." ) );
        return false;
    }
    return true;
}

// =========================================================================
// Acciones de alto nivel
// =========================================================================
static void do_init( void )
{
    brushless33_cfg_setup( &motor_cfg );

    // Mapeo manual de pines (equivalente a BRUSHLESS33_MAP_PINS)
    motor_cfg.speed = PIN_SPEED;
    motor_cfg.brake = PIN_BRAKE;
    motor_cfg.dir   = PIN_DIR;
    motor_cfg.fault = PIN_FAULT;
    motor_cfg.scl   = HAL_PIN_NC;   // documental: Wire usa A5
    motor_cfg.sda   = HAL_PIN_NC;   // documental: Wire usa A4

    motor_cfg.i2c_speed    = BRUSHLESS33_I2C_STANDARD; // 100 kHz
    motor_cfg.i2c_address  = BRUSHLESS33_DEVICE_ADDRESS;
    motor_cfg.dev_pwm_freq = BRUSHLESS33_DEF_FREQ;      // 5 kHz

    if ( brushless33_init( &motor_ctx, &motor_cfg ) == BRUSHLESS33_OK )
    {
        g_initialized = true;
        g_duty = 0.0f;
        g_dir  = BRUSHLESS33_DIR_CW;
        Serial.println( F( "OK: driver inicializado (I2C 100kHz, PWM 5kHz en D9)." ) );
    }
    else
    {
        Serial.println( F( "Error al inicializar el driver." ) );
    }
}

static void do_default_cfg( void )
{
    if ( !require_init( ) ) return;

    Serial.println( F( "Cargando configuracion por defecto en EEPROM del MCF8316A..." ) );
    err_t err = brushless33_default_cfg( &motor_ctx );
    if ( err == BRUSHLESS33_OK )
    {
        Serial.println( F( "OK: configuracion por defecto aplicada y verificada." ) );
    }
    else
    {
        Serial.println( F( "Error: fallo al aplicar/verificar la configuracion por defecto." ) );
        Serial.println( F( "Revise alimentacion de VM, direccion I2C y cableado SDA/SCL." ) );
    }
}

static void do_mpet( void )
{
    if ( !require_init( ) ) return;

    Serial.println( F( "\r\n*** Asegurese de que el motor este libre para girar y con VM aplicado ***" ) );
    Serial.println( F( "Iniciando MPET (esto puede tardar varios segundos)..." ) );

    err_t err = brushless33_run_auto_mpet( &motor_ctx );
    g_duty = 0.0f; // la rutina deja el duty en 0 al terminar

    if ( err == BRUSHLESS33_OK )
    {
        Serial.println( F( "MPET finalizado correctamente. Parametros R/L/Ke guardados en shadow regs." ) );
        Serial.println( F( "Sugerencia: use 'e' para revisar CLOSED_LOOP2/3 (MOTOR_RES/IND/BEMF_CONST)." ) );
    }
    else
    {
        Serial.println( F( "MPET fallo o expiro el timeout. Revise 't' para ver el registro de fallas." ) );
    }
}

static void do_start( void )
{
    if ( !require_init( ) ) return;
    brushless33_pwm_start( &motor_ctx );
    brushless33_set_duty_cycle( &motor_ctx, g_duty );
    Serial.println( F( "PWM iniciado." ) );
}

static void do_stop( void )
{
    if ( !require_init( ) ) return;
    g_duty = 0.0f;
    brushless33_set_duty_cycle( &motor_ctx, g_duty );
    brushless33_pwm_stop( &motor_ctx );
    Serial.println( F( "PWM detenido (duty 0)." ) );
}

static void do_set_duty( float percent )
{
    if ( !require_init( ) ) return;
    if ( percent < 0.0f )   percent = 0.0f;
    if ( percent > 100.0f ) percent = 100.0f;
    g_duty = percent / 100.0f;
    brushless33_set_duty_cycle( &motor_ctx, g_duty );
    Serial.print( F( "Duty fijado a " ) );
    Serial.print( percent, 1 );
    Serial.println( F( " %" ) );
}

static void do_dir_toggle( void )
{
    if ( !require_init( ) ) return;
    brushless33_switch_direction( &motor_ctx );
    g_dir = digitalRead( motor_ctx.dir );
    Serial.print( F( "Direccion: " ) );
    Serial.println( g_dir == BRUSHLESS33_DIR_CW ? F( "CW" ) : F( "CCW" ) );
}

static void do_dir_set( uint8_t dir )
{
    if ( !require_init( ) ) return;
    brushless33_set_direction( &motor_ctx, dir );
    g_dir = dir;
    Serial.print( F( "Direccion forzada: " ) );
    Serial.println( g_dir == BRUSHLESS33_DIR_CW ? F( "CW" ) : F( "CCW" ) );
}

static void do_brake( bool on )
{
    if ( !require_init( ) ) return;
    if ( on )
    {
        brushless33_pull_brake( &motor_ctx );
        Serial.println( F( "Freno ACTIVADO." ) );
    }
    else
    {
        brushless33_release_brake( &motor_ctx );
        Serial.println( F( "Freno LIBERADO." ) );
    }
}

static void do_clear_fault( void )
{
    if ( !require_init( ) ) return;
    if ( brushless33_clear_fault( &motor_ctx ) == BRUSHLESS33_OK )
    {
        Serial.println( F( "Fallas limpiadas (CLR_FLT + CLR_FLT_RETRY_CNT)." ) );
    }
    else
    {
        Serial.println( F( "Error I2C al limpiar fallas." ) );
    }
}

static void print_fault_bit( bool set, const __FlashStringHelper *name )
{
    if ( set )
    {
        Serial.print( F( "   [X] " ) );
        Serial.println( name );
    }
}

static void do_read_faults( void )
{
    if ( !require_init( ) ) return;

    uint8_t fault_pin = brushless33_get_fault_pin( &motor_ctx );
    Serial.print( F( "Pin FAULT (activo bajo): " ) );
    Serial.println( fault_pin ? F( "OK (alto)" ) : F( "FALLA ACTIVA (bajo)" ) );

    uint32_t gate_flt = 0, ctrl_flt = 0;
    if ( brushless33_read_fault( &motor_ctx, &gate_flt, &ctrl_flt ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C al leer registros de falla." ) );
        return;
    }

    print_hex32( F( "FAULT_STATUS_GATE_DRIVER = " ), gate_flt );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_DRIVER_FLT, F( "DRIVER_FLT" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BK_FLT,     F( "BK_FLT (freno)" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP,       F( "OCP (sobrecorriente)" ) );
    print_fault_bit( !( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_NPOR ), F( "NPOR (hubo power-on-reset)" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OVP,       F( "OVP (sobretension)" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OT,        F( "OT (sobretemperatura)" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OTW,       F( "OTW (aviso de temperatura)" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_TSD,       F( "TSD (thermal shutdown)" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HC,    F( "OCP fase C high-side" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LC,    F( "OCP fase C low-side" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HB,    F( "OCP fase B high-side" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LB,    F( "OCP fase B low-side" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_HA,    F( "OCP fase A high-side" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_OCP_LA,    F( "OCP fase A low-side" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_OCP,  F( "BUCK_OCP" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_BUCK_UV,   F( "BUCK_UV" ) );
    print_fault_bit( gate_flt & BRUSHLESS33_FAULT_STATUS_GATE_DRIVER_VCP_UV,    F( "VCP_UV (carga bomba baja)" ) );

    print_hex32( F( "FAULT_STATUS_CONTROLLER = " ), ctrl_flt );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_CONTROLLER_FLT, F( "CONTROLLER_FLT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_FREQ_FLT,   F( "IPD_FREQ_FLT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_T1_FLT,     F( "IPD_T1_FLT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_IPD_T2_FLT,     F( "IPD_T2_FLT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_IPD_FLT,   F( "MPET_IPD_FLT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MPET_BEMF_FLT,  F( "MPET_BEMF_FLT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_SPEED,      F( "ABN_SPEED (velocidad anormal)" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_ABN_BEMF,       F( "ABN_BEMF" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_NO_MTR,         F( "NO_MTR (motor no detectado)" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_LCK,        F( "MTR_LCK (motor bloqueado)" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_LCK_ILIMIT,     F( "LCK_ILIMIT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_HW_LOCK_ILIMIT, F( "HW_LOCK_ILIMIT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_UNDER_V,    F( "MTR_UNDER_V" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_MTR_OVER_V,     F( "MTR_OVER_V" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_SPEED_LOOP_SAT, F( "SPEED_LOOP_SAT" ) );
    print_fault_bit( ctrl_flt & BRUSHLESS33_FAULT_STATUS_CONTROLLER_CURR_LOOP_SAT,  F( "CURR_LOOP_SAT" ) );

    if ( gate_flt == 0 && ctrl_flt == 0 )
    {
        Serial.println( F( "Sin fallas registradas." ) );
    }
}

static void do_telemetry( void )
{
    if ( !require_init( ) ) return;

    uint32_t speed_raw  = brushless33_read_speed_rpm( &motor_ctx );
    float    vm         = brushless33_read_vm_voltage( &motor_ctx );
    float    ibus       = brushless33_read_bus_current( &motor_ctx );
    
    // --- Calculo real de RPM ---
    // 1. Leer MAX_SPEED configurado (CLOSED_LOOP4) para saber la escala
    uint32_t cl4 = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4 );
    float max_speed_hz = (float)( cl4 & BRUSHLESS33_CLOSED_LOOP4_MAX_SPEED_MASK ) / 6.0f;
    
    // 2. Convertir speed_raw (formato IQ27) a Hz y luego a RPM mecanicas
    float speed_hz = ( ( float )( int32_t )speed_raw / 134217728.0f ) * max_speed_hz;
    float rpm = ( speed_hz * 60.0f ) / MOTOR_POLE_PAIRS;

    uint32_t algo_state  = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &algo_state );

    Serial.print  ( F( "RPM(motor)= " ) );
    Serial.print  ( rpm, 0 );
    Serial.print  ( F( "   VM= " ) );
    Serial.print  ( vm, 2 );
    Serial.print  ( F( " V   Ibus= " ) );
    Serial.print  ( ibus, 3 );
    Serial.print  ( F( " A   ALGO_STATE= 0x" ) );
    Serial.println( ( uint16_t )( algo_state & 0xFFFF ), HEX );
}

static void do_dump_eeprom( void )
{
    if ( !require_init( ) ) return;

    struct { uint32_t addr; const __FlashStringHelper *name; } regs[] = {
        { BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG,        F( "ISD_CONFIG        " ) },
        { BRUSHLESS33_EREG_ALG_CFG_REV_DRIVE_CONFIG,  F( "REV_DRIVE_CONFIG  " ) },
        { BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP1,    F( "MOTOR_STARTUP1    " ) },
        { BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP2,    F( "MOTOR_STARTUP2    " ) },
        { BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP1,      F( "CLOSED_LOOP1      " ) },
        { BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2,      F( "CLOSED_LOOP2 (R/L)" ) },
        { BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3,      F( "CLOSED_LOOP3 (Ke) " ) },
        { BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4,      F( "CLOSED_LOOP4      " ) },
        { BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1,   F( "FAULT_CONFIG1     " ) },
        { BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2,   F( "FAULT_CONFIG2     " ) },
        { BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG,         F( "PIN_CONFIG        " ) },
        { BRUSHLESS33_EREG_HW_CFG_DEVICE_CONFIG1,     F( "DEVICE_CONFIG1    " ) },
        { BRUSHLESS33_EREG_HW_CFG_DEVICE_CONFIG2,     F( "DEVICE_CONFIG2    " ) },
        { BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1,       F( "PERI_CONFIG1      " ) },
        { BRUSHLESS33_EREG_HW_CFG_GD_CONFIG1,         F( "GD_CONFIG1        " ) },
        { BRUSHLESS33_EREG_HW_CFG_GD_CONFIG2,         F( "GD_CONFIG2        " ) },
    };

    Serial.println( F( "--- Dump EEPROM (ALG_CFG / FAULT_CFG / HW_CFG) ---" ) );
    for ( uint8_t idx = 0; idx < ( sizeof( regs ) / sizeof( regs[ 0 ] ) ); idx++ )
    {
        uint32_t val = 0;
        err_t err = brushless33_read_reg_32( &motor_ctx, regs[ idx ].addr, &val );
        Serial.print( regs[ idx ].name );
        Serial.print( F( " : " ) );
        if ( err == BRUSHLESS33_OK )
        {
            print_hex32( F( "" ), val );
        }
        else
        {
            Serial.println( F( "ERROR I2C" ) );
        }
    }

    // CLOSED_LOOP2 y CLOSED_LOOP3 traen los parametros MPET (R, L, Ke) medidos
    uint32_t cl2 = 0, cl3 = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2 );
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3 );
    uint8_t motor_res  = ( uint8_t )( ( cl2 >> 8 ) & 0xFF );
    uint8_t motor_ind  = ( uint8_t )(  cl2         & 0xFF );
    uint8_t motor_bemf = ( uint8_t )( ( cl3 >> 23 ) & 0xFF );
    Serial.print( F( "MOTOR_RES (codigo)= 0x" ) );  Serial.println( motor_res, HEX );
    Serial.print( F( "MOTOR_IND (codigo)= 0x" ) );  Serial.println( motor_ind, HEX );
    Serial.print( F( "MOTOR_BEMF_CONST (codigo)= 0x" ) ); Serial.println( motor_bemf, HEX );
}

// Forward declarations (definidas mas abajo, en la seccion de parser)
static bool parse_hex_u32( const char *s, uint32_t *out );

// =========================================================================
// Parametros de motor medidos manualmente (R / L / Ke) -> CLOSED_LOOP2/3
// =========================================================================

// Convierte un codigo MOTOR_RES/MOTOR_IND/MOTOR_BEMF_CONST a su valor fisico
// aproximado, siguiendo la misma escala usada en la tabla de calculo:
//   R  [Ohm]   ~ codigo * (0.210 / 0x4D)   (referencia: 0x4D = 0.210 Ohm)
//   L  [mH]    ~ codigo * (0.013 / 0x08)   (referencia: 0x08 = 0.013 mH)
//   Ke [mV/Hz] ~ codigo * (5.6   / 0x21)   (referencia: 0x21 = 5.6 mV/Hz)
// Son solo para mostrar en pantalla una referencia rapida; el chip usa el
// codigo crudo internamente.
static float code_to_res_ohm( uint8_t code )  { return ( float )code * ( 0.210f / 0x4D ); }
static float code_to_ind_mh( uint8_t code )   { return ( float )code * ( 0.013f / 0x08 ); }
static float code_to_bemf_mvhz( uint8_t code ){ return ( float )code * ( 5.6f   / 0x21 ); }

// Lectura-modificacion-escritura generica de un campo dentro de un registro
// de 32 bits, preservando el resto de los bits.
static bool rmw_field32( uint32_t addr, uint32_t mask, uint8_t shift, uint8_t value, uint32_t *result )
{
    uint32_t cur = 0;
    if ( brushless33_read_reg_32( &motor_ctx, addr, &cur ) != BRUSHLESS33_OK )
    {
        return false;
    }
    cur &= ~mask;
    cur |= ( ( uint32_t )value << shift ) & mask;
    if ( brushless33_write_reg_32( &motor_ctx, addr, cur ) != BRUSHLESS33_OK )
    {
        return false;
    }
    if ( result ) *result = cur;
    return true;
}

// Aplica MOTOR_RES + MOTOR_IND (CLOSED_LOOP2) y MOTOR_BEMF_CONST (CLOSED_LOOP3)
// con los codigos pendientes (g_motor_res_code / g_motor_ind_code / g_motor_bemf_code).
static void do_apply_motor_params( void )
{
    if ( !require_init( ) ) return;

    uint32_t cur2 = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cur2 ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo CLOSED_LOOP2." ) );
        return;
    }
    cur2 &= ~( BRUSHLESS33_CLOSED_LOOP2_MOTOR_RES_MASK | BRUSHLESS33_CLOSED_LOOP2_MOTOR_IND_MASK );
    cur2 |= ( ( uint32_t )g_motor_res_code << 8 ) & BRUSHLESS33_CLOSED_LOOP2_MOTOR_RES_MASK;
    cur2 |= ( ( uint32_t )g_motor_ind_code << 0 ) & BRUSHLESS33_CLOSED_LOOP2_MOTOR_IND_MASK;
    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, cur2 ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C escribiendo CLOSED_LOOP2." ) );
        return;
    }

    uint32_t cur3 = 0;
    if ( !rmw_field32( BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3,
                        BRUSHLESS33_CLOSED_LOOP3_MOTOR_BEMF_CONST_MASK, 23,
                        g_motor_bemf_code, &cur3 ) )
    {
        Serial.println( F( "Error I2C escribiendo CLOSED_LOOP3." ) );
        return;
    }

    Serial.println( F( "OK: parametros de motor (R/L/Ke medidos) aplicados." ) );
    print_hex32( F( "CLOSED_LOOP2 = " ), cur2 );
    print_hex32( F( "CLOSED_LOOP3 = " ), cur3 );
}

// Configura la velocidad máxima en el registro CLOSED_LOOP4
static void do_set_max_speed( uint32_t hz_electrical )
{
    if ( !require_init( ) ) return;

    // Fórmula del datasheet: MAX_SPEED_REG_VAL = Hz * 6
    uint32_t max_speed_val = hz_electrical * 6;

    if ( max_speed_val > 0x3FFF ) // Límite de 14 bits según datasheet
    {
         Serial.println( F("Error: Valor de MAX_SPEED excede el máximo permitido (16383).") );
         return;
    }

    uint32_t cur = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cur ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo CLOSED_LOOP4." ) );
        return;
    }

    cur &= ~BRUSHLESS33_CLOSED_LOOP4_MAX_SPEED_MASK;
    cur |= ( max_speed_val & BRUSHLESS33_CLOSED_LOOP4_MAX_SPEED_MASK );

    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, cur ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C escribiendo CLOSED_LOOP4." ) );
        return;
    }

    Serial.print( F( "OK: Velocidad Máxima (MAX_SPEED) configurada a " ) );
    Serial.print( hz_electrical );
    Serial.println( F( " Hz eléctricos." ) );
}

// Configura el límite de corriente en el registro FAULT_CONFIG1
static void do_set_ilimit( float amps )
{
    if ( !require_init( ) ) return;

    uint8_t code = 0;
    
    // Tabla de correspondencia para ILIMIT según datasheet
    if ( amps <= 0.125f ) code = 0x0;
    else if ( amps <= 0.25f ) code = 0x1;
    else if ( amps <= 0.5f ) code = 0x2;
    else if ( amps <= 1.0f ) code = 0x3;
    else if ( amps <= 1.5f ) code = 0x4;
    else if ( amps <= 2.0f ) code = 0x5;
    else if ( amps <= 2.5f ) code = 0x6;
    else if ( amps <= 3.0f ) code = 0x7;
    else if ( amps <= 3.5f ) code = 0x8;
    else if ( amps <= 4.0f ) code = 0x9;
    else if ( amps <= 4.5f ) code = 0xA;
    else if ( amps <= 5.0f ) code = 0xB;
    else if ( amps <= 5.5f ) code = 0xC;
    else if ( amps <= 6.0f ) code = 0xD;
    else if ( amps <= 7.0f ) code = 0xE;
    else code = 0xF; // Max 8.0A

    uint32_t cur = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, &cur ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo FAULT_CONFIG1." ) );
        return;
    }

    cur &= ~BRUSHLESS33_FAULT_CONFIG1_ILIMIT_MASK;
    cur |= ( ( uint32_t )code << 27 ) & BRUSHLESS33_FAULT_CONFIG1_ILIMIT_MASK;

    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, cur ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C escribiendo FAULT_CONFIG1." ) );
        return;
    }

    Serial.print( F( "OK: Límite de Corriente (ILIMIT) configurado al nivel " ) );
    Serial.print( code, HEX );
    Serial.println( F( " (Referencia Datasheet)." ) );
}

// Maximiza los umbrales de LOCK_ILIMIT y HW_LOCK_ILIMIT para evitar falsos positivos
// por picos de corriente durante aceleraciones fuertes.
static void do_maximize_lock_ilimits( void )
{
    if ( !require_init( ) ) return;

    uint32_t cur = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, &cur ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo FAULT_CONFIG1." ) );
        return;
    }

    // Bits 26:23 = HW_LOCK_ILIMIT (Fh = 8.0A)
    // Bits 22:19 = LOCK_ILIMIT (Fh = 8.0A)
    // Bits 14:11 = LOCK_ILIMIT_DEG (Eh = 500us deglitch en lugar de 50us)
    
    cur &= ~( 0x07800000ul | 0x00780000ul | 0x00007800ul ); 
    cur |= ( 0xFul << 23 ) | ( 0xFul << 19 ) | ( 0xEul << 11 );

    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, cur ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C escribiendo FAULT_CONFIG1." ) );
        return;
    }

    uint32_t cur2 = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2, &cur2 ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo FAULT_CONFIG2." ) );
        return;
    }

    // Bits 14:11 = HW_LOCK_ILIMIT_DEG (Fh = 15us deglitch)
    cur2 &= ~( 0x00007800ul );
    cur2 |= ( 0xFul << 11 );

    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2, cur2 ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C escribiendo FAULT_CONFIG2." ) );
        return;
    }

    Serial.println( F( "OK: Umbrales LOCK_ILIMIT y HW_LOCK_ILIMIT maximizados a 8.0A con mayor tolerancia a picos." ) );
}

// Muestra los codigos pendientes (los que se aplicarian con 'p apply' o que
// ya se escribieron con 'p r/l/k') y, si el driver esta inicializado, lo que
// realmente hay guardado en CLOSED_LOOP2/3 del chip para comparar.
static void do_show_motor_params( void )
{
    Serial.println( F( "--- Parametros de motor medidos manualmente (pendientes) ---" ) );
    Serial.print  ( F( " MOTOR_RES  = 0x" ) ); Serial.print( g_motor_res_code, HEX );
    Serial.print  ( F( "  (~" ) ); Serial.print( code_to_res_ohm( g_motor_res_code ), 4 ); Serial.println( F( " Ohm fase-neutro)" ) );
    Serial.print  ( F( " MOTOR_IND  = 0x" ) ); Serial.print( g_motor_ind_code, HEX );
    Serial.print  ( F( "  (~" ) ); Serial.print( code_to_ind_mh( g_motor_ind_code ), 4 ); Serial.println( F( " mH fase-neutro)" ) );
    Serial.print  ( F( " MOTOR_BEMF_CONST = 0x" ) ); Serial.print( g_motor_bemf_code, HEX );
    Serial.print  ( F( "  (~" ) ); Serial.print( code_to_bemf_mvhz( g_motor_bemf_code ), 2 ); Serial.println( F( " mV/Hz)" ) );

    if ( !g_initialized )
    {
        Serial.println( F( "(driver no inicializado, no se puede leer lo que hay en el chip; use 'i')" ) );
        return;
    }

    uint32_t cl2 = 0, cl3 = 0, cl4 = 0, fault1 = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, &cl2 ) == BRUSHLESS33_OK &&
         brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, &cl3 ) == BRUSHLESS33_OK &&
         brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4 ) == BRUSHLESS33_OK &&
         brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, &fault1 ) == BRUSHLESS33_OK)
    {
        uint8_t res_active  = ( uint8_t )( ( cl2 & BRUSHLESS33_CLOSED_LOOP2_MOTOR_RES_MASK ) >> 8 );
        uint8_t ind_active  = ( uint8_t )(   cl2 & BRUSHLESS33_CLOSED_LOOP2_MOTOR_IND_MASK );
        uint8_t bemf_active = ( uint8_t )( ( cl3 & BRUSHLESS33_CLOSED_LOOP3_MOTOR_BEMF_CONST_MASK ) >> 23 );
        uint16_t max_speed_val = ( uint16_t )( cl4 & BRUSHLESS33_CLOSED_LOOP4_MAX_SPEED_MASK );
        uint8_t ilimit_val = ( uint8_t )( ( fault1 & BRUSHLESS33_FAULT_CONFIG1_ILIMIT_MASK ) >> 27 );

        Serial.println( F( "--- Valores ACTIVOS actualmente en el chip ---" ) );
        Serial.print  ( F( " MOTOR_RES  activo = 0x" ) ); Serial.println( res_active, HEX );
        Serial.print  ( F( " MOTOR_IND  activo = 0x" ) ); Serial.println( ind_active, HEX );
        Serial.print  ( F( " MOTOR_BEMF_CONST activo = 0x" ) ); Serial.println( bemf_active, HEX );
        Serial.print  ( F( " MAX_SPEED activo = " ) ); Serial.print( max_speed_val / 6 ); Serial.println( F( " Hz eléctricos" ) );
        Serial.print  ( F( " ILIMIT activo = Código 0x" ) ); Serial.println( ilimit_val, HEX );

    }
    else
    {
        Serial.println( F( "Error I2C leyendo CLOSED_LOOP2/3/4 o FAULT_CONFIG1." ) );
    }
}

// Procesa el subcomando de 'p' (parametros de motor medidos manualmente).
static void handle_motor_param_cmd( char *rest )
{
    char *sub = strtok( rest, " " );
    if ( !sub || *sub == '\0' )
    {
        do_show_motor_params( );
        return;
    }

    if ( sub[ 0 ] == 'a' || sub[ 0 ] == 'A' )              // "apply"
    {
        do_apply_motor_params( );
        return;
    }

    if ( sub[ 0 ] == 'r' || sub[ 0 ] == 'R' )              // resistencia
    {
        if ( sub[ 1 ] == '+' ) { g_motor_res_code++; }
        else if ( sub[ 1 ] == '-' ) { g_motor_res_code--; }
        else
        {
            char *val = strtok( NULL, " " );
            uint32_t v;
            if ( !val || !parse_hex_u32( val, &v ) || v > 0xFF )
            {
                Serial.println( F( "Uso: p r <hex 00-FF>  |  p r+  |  p r-" ) );
                return;
            }
            g_motor_res_code = ( uint8_t )v;
        }
        do_apply_motor_params( );
        return;
    }

    if ( sub[ 0 ] == 'l' || sub[ 0 ] == 'L' )              // inductancia
    {
        if ( sub[ 1 ] == '+' ) { g_motor_ind_code++; }
        else if ( sub[ 1 ] == '-' ) { g_motor_ind_code--; }
        else
        {
            char *val = strtok( NULL, " " );
            uint32_t v;
            if ( !val || !parse_hex_u32( val, &v ) || v > 0xFF )
            {
                Serial.println( F( "Uso: p l <hex 00-FF>  |  p l+  |  p l-" ) );
                return;
            }
            g_motor_ind_code = ( uint8_t )v;
        }
        do_apply_motor_params( );
        return;
    }

    if ( sub[ 0 ] == 'k' || sub[ 0 ] == 'K' )              // constante BEMF (Ke)
    {
        if ( sub[ 1 ] == '+' ) { g_motor_bemf_code++; }
        else if ( sub[ 1 ] == '-' ) { g_motor_bemf_code--; }
        else
        {
            char *val = strtok( NULL, " " );
            uint32_t v;
            if ( !val || !parse_hex_u32( val, &v ) || v > 0xFF )
            {
                Serial.println( F( "Uso: p k <hex 00-FF>  |  p k+  |  p k-" ) );
                return;
            }
            g_motor_bemf_code = ( uint8_t )v;
        }
        do_apply_motor_params( );
        return;
    }

    if ( sub[ 0 ] == 'm' || sub[ 0 ] == 'M' )              // MAX_SPEED
    {
        char *val = strtok( NULL, " " );
        if ( !val )
        {
             Serial.println( F( "Uso: p m <hz_electricos> (ej: p m 1300)" ) );
             return;
        }
        uint32_t hz = strtoul(val, NULL, 10);
        do_set_max_speed(hz);
        return;
    }

    if ( sub[ 0 ] == 'i' || sub[ 0 ] == 'I' )              // ILIMIT
    {
        char *val = strtok( NULL, " " );
        if ( !val )
        {
             Serial.println( F( "Uso: p i <amperios> (ej: p i 3.5)" ) );
             return;
        }
        float amps = atof(val);
        do_set_ilimit(amps);
        return;
    }

    if ( sub[ 0 ] == 'c' || sub[ 0 ] == 'C' )              // Configurar fallas Lock a maximo
    {
        do_maximize_lock_ilimits();
        return;
    }

    Serial.println( F( "Subcomando desconocido. Use: p | p r|l|k <hex> | p m <hz> | p i <amps> | p c | p apply" ) );
}

// =========================================================================
// Control de velocidad por I2C (alternativa al PWM en el pin SPEED/D9)
// -------------------------------------------------------------------------
// El SPEED pin del MCF8316A puede aceptar PWM, tension analogica, frecuencia
// o comando por I2C, seleccionado por PIN_CONFIG.SPEED_MODE (2 bits):
//   00b = analogico   01b = PWM (default)   10b = I2C   11b = frecuencia
// En modo I2C, la velocidad se escribe directamente en el registro RAM
// ALGO_CTRL1 (0xEC), campo DIGITAL_SPEED_CTRL: 15 bits en la posicion
// [30:16], rango 0..32767 = 0..100%. Formula: valor = (pct/100*32767) << 16.
//
// *** ADVERTENCIA (errata conocida del MCF8316A) ***
// Escribir repetidamente ALGO_CTRL1/ALGO_CTRL2 por I2C mientras el motor
// esta girando puede colgar el bus I2C (las lecturas devuelven 0xFFFFFFFF).
// Escriba la velocidad una vez por cambio deseado, no en un loop rapido; si
// el I2C se cuelga, corte y reponga alimentacion del click (o resetee el
// MCF8316A) para recuperarlo.
// =========================================================================
#define SPEED_MODE_ANALOG  0
#define SPEED_MODE_PWM     1
#define SPEED_MODE_I2C     2
#define SPEED_MODE_FREQ    3

static void do_speed_mode_status( void )
{
    if ( !require_init( ) ) return;

    uint32_t pin_cfg = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, &pin_cfg ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo PIN_CONFIG." ) );
        return;
    }
    uint8_t mode = ( uint8_t )( pin_cfg & BRUSHLESS33_PIN_CONFIG_SPEED_MODE_MASK );

    Serial.print( F( "SPEED_MODE actual = " ) );
    switch ( mode )
    {
        case SPEED_MODE_ANALOG: Serial.println( F( "Analogico (00b)" ) ); break;
        case SPEED_MODE_PWM:    Serial.println( F( "PWM en pin D9 (01b) [default]" ) ); break;
        case SPEED_MODE_I2C:    Serial.println( F( "I2C - ALGO_CTRL1.DIGITAL_SPEED_CTRL (10b)" ) ); break;
        case SPEED_MODE_FREQ:   Serial.println( F( "Frecuencia (11b)" ) ); break;
    }
    print_hex32( F( "PIN_CONFIG = " ), pin_cfg );
}

// Cambia PIN_CONFIG.SPEED_MODE preservando el resto de los bits del registro.
static bool do_speed_mode_set( uint8_t mode )
{
    if ( !require_init( ) ) return false;

    uint32_t pin_cfg = 0;
    if ( brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, &pin_cfg ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C leyendo PIN_CONFIG." ) );
        return false;
    }
    pin_cfg &= ~( ( uint32_t )BRUSHLESS33_PIN_CONFIG_SPEED_MODE_MASK );
    pin_cfg |= ( ( uint32_t )mode ) & BRUSHLESS33_PIN_CONFIG_SPEED_MODE_MASK;

    if ( brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, pin_cfg ) != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error I2C escribiendo PIN_CONFIG." ) );
        return false;
    }
    return true;
}

// Escribe la velocidad deseada (0..100 %) en ALGO_CTRL1.DIGITAL_SPEED_CTRL.
// Solo tiene efecto si SPEED_MODE ya esta en I2C (10b); ver 'z on'.
static void do_i2c_speed_set( float percent )
{
    if ( !require_init( ) ) return;
    if ( percent < 0.0f )   percent = 0.0f;
    if ( percent > 100.0f ) percent = 100.0f;

    uint32_t speed_code = ( uint32_t )( ( percent / 100.0f ) * 32767.0f );
    
    // El bit 31 (OVERRIDE) debe estar en 1 para que el driver tome la velocidad desde I2C
    uint32_t reg_val = (1UL << 31) | (speed_code << 16);

    err_t err = brushless33_write_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_CTRL_ALGO_CTRL1, reg_val );
    if ( err == BRUSHLESS33_OK )
    {
        Serial.print( F( "Velocidad I2C fijada a " ) );
        Serial.print( percent, 1 );
        Serial.print( F( " % (DIGITAL_SPEED_CTRL=" ) );
        Serial.print( speed_code );
        Serial.println( F( ")" ) );
    }
    else
    {
        Serial.println( F( "Error I2C escribiendo ALGO_CTRL1. Si persiste, el bus pudo" ) );
        Serial.println( F( "haberse colgado por la errata del MCF8316A (ver nota arriba)." ) );
    }
}

// Procesa el subcomando de 'z' (control de velocidad por I2C).
static void handle_i2c_speed_cmd( char *rest )
{
    char *sub = strtok( rest, " " );
    if ( !sub || *sub == '\0' )
    {
        do_speed_mode_status( );
        return;
    }

    if ( ( sub[ 0 ] == 'o' || sub[ 0 ] == 'O' ) && ( sub[ 1 ] == 'n' || sub[ 1 ] == 'N' ) )
    {
        if ( do_speed_mode_set( SPEED_MODE_I2C ) )
        {
            Serial.println( F( "OK: SPEED_MODE = I2C. El pin D9 ya no controla la velocidad." ) );
            Serial.println( F( "Use 'z <0-100>' para fijar la velocidad. Escriba con moderacion" ) );
            Serial.println( F( "(ver advertencia de errata en 'h')." ) );
        }
        return;
    }

    if ( ( sub[ 0 ] == 'o' || sub[ 0 ] == 'O' ) && ( sub[ 1 ] == 'f' || sub[ 1 ] == 'F' ) )
    {
        if ( do_speed_mode_set( SPEED_MODE_PWM ) )
        {
            Serial.println( F( "OK: SPEED_MODE = PWM. El pin D9 vuelve a controlar la velocidad." ) );
        }
        return;
    }

    float pct = atof( sub );
    do_i2c_speed_set( pct );
}

// =========================================================================
// Parser de comandos
// =========================================================================
static char *skip_spaces( char *p )
{
    while ( *p == ' ' ) p++;
    return p;
}

static bool parse_hex_u32( const char *s, uint32_t *out )
{
    if ( !s || !*s ) return false;
    uint32_t val = 0;
    while ( *s )
    {
        char c = *s;
        uint8_t nib;
        if ( c >= '0' && c <= '9' )      nib = c - '0';
        else if ( c >= 'a' && c <= 'f' ) nib = c - 'a' + 10;
        else if ( c >= 'A' && c <= 'F' ) nib = c - 'A' + 10;
        else if ( c == ' ' ) break;
        else return false;
        val = ( val << 4 ) | nib;
        s++;
    }
    *out = val;
    return true;
}

static void handle_command( char *line )
{
    line = skip_spaces( line );
    if ( *line == '\0' ) return;

    char cmd = line[ 0 ];
    char *rest = skip_spaces( line + 1 );

    switch ( cmd )
    {
        case 'h': case 'H': case '?':
            if ( cmd == '?' ) { print_status_line( ); }
            else              { print_menu( ); }
            break;

        case 'i': case 'I':
            do_init( );
            break;

        case 'd': case 'D':
            do_default_cfg( );
            break;

        case 'm': case 'M':
            do_mpet( );
            break;

        case 's': case 'S':
            do_start( );
            break;

        case 'x': case 'X':
            do_stop( );
            break;

        case 'v': case 'V':
        {
            float pct = atof( rest );
            do_set_duty( pct );
            break;
        }

        case '+':
            do_set_duty( ( g_duty * 100.0f ) + 5.0f );
            break;

        case '-':
            do_set_duty( ( g_duty * 100.0f ) - 5.0f );
            break;

        case 'f': case 'F':
            if ( rest[ 0 ] == 'w' || rest[ 0 ] == 'W' )      do_dir_set( BRUSHLESS33_DIR_CW );
            else if ( rest[ 0 ] == 'c' || rest[ 0 ] == 'C' ) do_dir_set( BRUSHLESS33_DIR_CCW );
            else                                              do_dir_toggle( );
            break;

        case 'b': case 'B':
            do_brake( true );
            break;

        case 'r': case 'R':
            do_brake( false );
            break;

        case 'c': case 'C':
            do_clear_fault( );
            break;

        case 't': case 'T':
            do_read_faults( );
            break;

        case 'l': case 'L':
            do_telemetry( );
            break;

        case 'k': case 'K':
            g_monitor_mode = !g_monitor_mode;
            Serial.print( F( "Monitor continuo: " ) );
            Serial.println( g_monitor_mode ? F( "ACTIVADO" ) : F( "DESACTIVADO" ) );
            break;

        case 'e': case 'E':
            do_dump_eeprom( );
            break;

        case 'p': case 'P':
            handle_motor_param_cmd( rest );
            break;

        case 'z': case 'Z':
            handle_i2c_speed_cmd( rest );
            break;

        case 'w': case 'W':
        {
            if ( !require_init( ) ) break;
            char *tok_addr = strtok( rest, " " );
            char *tok_data = strtok( NULL, " " );
            uint32_t addr, data;
            if ( tok_addr && tok_data &&
                 parse_hex_u32( tok_addr, &addr ) &&
                 parse_hex_u32( tok_data, &data ) )
            {
                err_t err = brushless33_write_reg_32( &motor_ctx, addr, data );
                if ( err == BRUSHLESS33_OK )
                {
                    Serial.println( F( "Escritura OK." ) );
                }
                else
                {
                    Serial.println( F( "Error I2C en escritura." ) );
                }
            }
            else
            {
                Serial.println( F( "Uso: w <addr_hex> <data_hex>  (ej: w 00088 1C9981B4)" ) );
            }
            break;
        }

        case 'g': case 'G':
        {
            if ( !require_init( ) ) break;
            char *tok_addr = strtok( rest, " " );
            uint32_t addr, data = 0;
            if ( tok_addr && parse_hex_u32( tok_addr, &addr ) )
            {
                err_t err = brushless33_read_reg_32( &motor_ctx, addr, &data );
                if ( err == BRUSHLESS33_OK )
                {
                    print_hex32( F( "Valor = " ), data );
                }
                else
                {
                    Serial.println( F( "Error I2C en lectura." ) );
                }
            }
            else
            {
                Serial.println( F( "Uso: g <addr_hex>  (ej: g 000E4)" ) );
            }
            break;
        }

        default:
            Serial.print( F( "Comando desconocido: '" ) );
            Serial.print( cmd );
            Serial.println( F( "'  (use 'h' para ayuda)" ) );
            break;
    }
}

// =========================================================================
// setup / loop
// =========================================================================
void setup( void )
{
    Serial.begin( 115200 );
    while ( !Serial ) { ; }

    delay( 300 );
    print_menu( );
    Serial.println( F( "Inicializando automaticamente el driver..." ) );
    do_init(); // <-- Inicializacion automatica agregada aqui
}


void loop( void )
{
    // --- Lectura no bloqueante de linea serial ---
    while ( Serial.available( ) > 0 )
    {
        char c = ( char )Serial.read( );
        if ( c == '\r' ) continue;
        if ( c == '\n' )
        {
            g_line[ g_line_len ] = '\0';
            handle_command( g_line );
            g_line_len = 0;
        }
        else if ( g_line_len < ( sizeof( g_line ) - 1 ) )
        {
            g_line[ g_line_len++ ] = c;
        }
    }

    // --- Aviso automatico si el pin FAULT cae mientras el motor gira ---
    static uint8_t last_fault_pin = 1;
    if ( g_initialized )
    {
        uint8_t fp = brushless33_get_fault_pin( &motor_ctx );
        if ( fp == 0 && last_fault_pin == 1 )
        {
            Serial.println( F( "!!! FAULT detectado (pin bajo). Use 't' para diagnosticar." ) );
        }
        last_fault_pin = fp;
    }

    // --- Monitor continuo opcional ---
    if ( g_monitor_mode && g_initialized )
    {
        uint32_t now = millis( );
        if ( ( now - g_last_monitor ) >= MONITOR_PERIOD_MS )
        {
            g_last_monitor = now;
            do_telemetry( );
        }
    }
}

// ------------------------------------------------------------------------ END