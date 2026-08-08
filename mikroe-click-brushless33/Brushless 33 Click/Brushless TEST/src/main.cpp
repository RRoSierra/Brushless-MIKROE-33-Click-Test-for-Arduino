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

    uint32_t rpm_raw   = brushless33_read_speed_rpm( &motor_ctx );
    float    vm         = brushless33_read_vm_voltage( &motor_ctx );
    float    ibus        = brushless33_read_bus_current( &motor_ctx );
    uint32_t algo_state  = 0;
    brushless33_read_reg_32( &motor_ctx, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &algo_state );

    Serial.print  ( F( "RPM(motor)= " ) );
    Serial.print  ( ( int32_t )rpm_raw );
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
    Serial.println( F( "Listo. Escriba 'i' para inicializar el driver." ) );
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