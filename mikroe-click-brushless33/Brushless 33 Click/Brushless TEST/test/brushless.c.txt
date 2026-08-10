/*!
 * @file brushless33.cpp
 * @brief Brushless 33 Click driver - Port a Arduino (v2.2.1).
 * @details Puerto del driver MikroE original: el I2C usa Wire (20-bit
 * mem_addr + control word + CRC8 identico al original) y el PWM usa el
 * Timer1 del ATmega328P (Fast PWM modo 14, salida en el pin 9, 5 kHz).
 */

#include "brushless33.h"

/**
 * @brief Calcula el CRC8 (poly 0x07, init 0xFF) del paquete MCF8316A.
 * @details data_buf[0] es el byte de direccion de 7 bits desplazado a la
 * izquierda (NUNCA se transmite; el HAL de Arduino inyecta la direccion
 * por separado) pero SI participa en el calculo del CRC.
 */
static uint8_t brushless33_calculate_crc8 ( uint8_t *data_buf, uint8_t len )
{
    uint8_t crc = 0xFF;
    uint8_t i, j;
    for ( i = 0; i < len; i++ )
    {
        crc ^= data_buf[ i ];
        for ( j = 0; j < 8; j++ )
        {
            if ( crc & 0x80 )
            {
                crc = ( crc << 1 ) ^ 0x07;
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Escribe len bytes a partir de data_buf[1] (la direccion la pone Wire).
 */
static err_t brushless33_i2c_write ( brushless33_t *ctx, uint8_t *data_buf, uint8_t len )
{
    Wire.beginTransmission( ctx->slave_address );
    Wire.write( &data_buf[ 1 ], len );
    return ( Wire.endTransmission( ) == 0 ) ? BRUSHLESS33_OK : BRUSHLESS33_ERROR;
}

/**
 * @brief Envia el control word (3 bytes, repeated start) y lee rlen bytes
 * en data_buf[5..]. El MCF8316A puede NACKear el primer intento de lectura:
 * se reintenta hasta 3 veces con un pequeno retardo.
 */
static err_t brushless33_i2c_read ( brushless33_t *ctx, uint8_t *data_buf, uint8_t rlen )
{
    uint8_t retries;
    for ( retries = 0; retries < 3; retries++ )
    {
        Wire.beginTransmission( ctx->slave_address );
        Wire.write( &data_buf[ 1 ], 3 );
        if ( Wire.endTransmission( false ) != 0 )
        {
            delay( 2 );
            continue;
        }
        if ( Wire.requestFrom( ctx->slave_address, rlen ) == rlen )
        {
            uint8_t i;
            for ( i = 0; i < rlen; i++ )
            {
                data_buf[ 5 + i ] = Wire.read( );
            }
            return BRUSHLESS33_OK;
        }
        while ( Wire.available( ) )
        {
            Wire.read( );
        }
        delay( 2 );
    }
    return BRUSHLESS33_ERROR;
}

void brushless33_cfg_setup ( brushless33_cfg_t *cfg )
{
    cfg->scl = HAL_PIN_NC;
    cfg->sda = HAL_PIN_NC;
    cfg->speed = HAL_PIN_NC;
    cfg->brake = HAL_PIN_NC;
    cfg->dir = HAL_PIN_NC;
    cfg->fault = HAL_PIN_NC;

    cfg->i2c_speed = BRUSHLESS33_I2C_STANDARD;
    cfg->i2c_address = BRUSHLESS33_DEVICE_ADDRESS;
    cfg->dev_pwm_freq = BRUSHLESS33_DEF_FREQ;
}

err_t brushless33_init ( brushless33_t *ctx, brushless33_cfg_t *cfg )
{
    err_t error_flag = BRUSHLESS33_OK;

    ctx->brake = cfg->brake;
    ctx->dir = cfg->dir;
    ctx->fault = cfg->fault;
    ctx->speed_pin = cfg->speed;
    ctx->slave_address = cfg->i2c_address;
    ctx->crc_en = BRUSHLESS33_CTRL_CRC_DISABLE;
    ctx->pwm_freq = cfg->dev_pwm_freq;
    if ( ( ctx->pwm_freq < 1000 ) || ( ctx->pwm_freq > 40000 ) )
    {
        ctx->pwm_freq = BRUSHLESS33_DEF_FREQ;
    }
    ctx->pwm_max = ( uint16_t )( ( 16000000UL / ctx->pwm_freq ) - 1 );

    Wire.begin( );
    Wire.setClock( ( cfg->i2c_speed == BRUSHLESS33_I2C_FAST ) ? 400000UL : 100000UL );

    pinMode( ctx->speed_pin, OUTPUT );
    pinMode( ctx->brake, OUTPUT );
    pinMode( ctx->dir, OUTPUT );
    pinMode( ctx->fault, INPUT );

    digitalWrite( ctx->speed_pin, LOW );
    digitalWrite( ctx->brake, LOW );
    digitalWrite( ctx->dir, BRUSHLESS33_DIR_CW );

    return error_flag;
}

err_t brushless33_default_cfg ( brushless33_t *ctx )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint32_t tmp = 0;

    brushless33_set_duty_cycle ( ctx, 0.0 );
    brushless33_pwm_start ( ctx );
    brushless33_set_direction ( ctx, BRUSHLESS33_DIR_CW );
    brushless33_release_brake ( ctx );

    ctx->crc_en = BRUSHLESS33_CTRL_CRC_ENABLE;
    brushless33_clear_fault ( ctx );

    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, BRUSHLESS33_DEFAULT_ISD_CONFIG );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_REV_DRIVE_CONFIG, BRUSHLESS33_DEFAULT_REV_DRIVE_CONFIG );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP1, BRUSHLESS33_DEFAULT_MOTOR_STARTUP1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_MOTOR_STARTUP2, BRUSHLESS33_DEFAULT_MOTOR_STARTUP2 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP1, BRUSHLESS33_DEFAULT_CLOSED_LOOP1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP2, BRUSHLESS33_DEFAULT_CLOSED_LOOP2 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP3, BRUSHLESS33_DEFAULT_CLOSED_LOOP3 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, BRUSHLESS33_DEFAULT_CLOSED_LOOP4 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_SPEED_PROFILES1, BRUSHLESS33_DEFAULT_SPEED_PROFILES1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_SPEED_PROFILES2, BRUSHLESS33_DEFAULT_SPEED_PROFILES2 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_SPEED_PROFILES3, BRUSHLESS33_DEFAULT_SPEED_PROFILES3 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_SPEED_PROFILES4, BRUSHLESS33_DEFAULT_SPEED_PROFILES4 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_SPEED_PROFILES5, BRUSHLESS33_DEFAULT_SPEED_PROFILES5 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_SPEED_PROFILES6, BRUSHLESS33_DEFAULT_SPEED_PROFILES6 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG1, BRUSHLESS33_DEFAULT_FAULT_CONFIG1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_FAULT_CFG_FAULT_CONFIG2, BRUSHLESS33_DEFAULT_FAULT_CONFIG2 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_HW_CFG_PIN_CONFIG, BRUSHLESS33_DEFAULT_PIN_CONFIG );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_HW_CFG_DEVICE_CONFIG1, BRUSHLESS33_DEFAULT_DEVICE_CONFIG1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_HW_CFG_DEVICE_CONFIG2, BRUSHLESS33_DEFAULT_DEVICE_CONFIG2 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_HW_CFG_PERI_CONFIG1, BRUSHLESS33_DEFAULT_PERI_CONFIG1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_HW_CFG_GD_CONFIG1, BRUSHLESS33_DEFAULT_GD_CONFIG1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_HW_CFG_GD_CONFIG2, BRUSHLESS33_DEFAULT_GD_CONFIG2 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_1, BRUSHLESS33_DEFAULT_INT_ALGO_1 );
    error_flag |= brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_INT_ALG_CFG_INT_ALGO_2, BRUSHLESS33_DEFAULT_INT_ALGO_2 );

    error_flag |= brushless33_read_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, &tmp );
    if ( BRUSHLESS33_DEFAULT_ISD_CONFIG != tmp )
    {
        error_flag |= BRUSHLESS33_ERROR;
    }

    delay ( 1000 );

    return error_flag;
}

err_t brushless33_write_reg_16 ( brushless33_t *ctx, uint32_t mem_addr, uint16_t data_in )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint8_t data_buf[ 7 ] = { 0 };
    uint8_t ctrl = 0;

    data_buf[ 0 ] = ctx->slave_address << 1;
    ctrl = ( ( ctx->crc_en & 1 ) << 6 ) | ( BRUSHLESS33_CTRL_DLEN_16_BIT << 4 ) | ( ( mem_addr >> 16 ) & 0x0F );
    data_buf[ 1 ] = ctrl;
    data_buf[ 2 ] = ( uint8_t )( ( mem_addr >> 8 ) & 0xFF );
    data_buf[ 3 ] = ( uint8_t )( mem_addr & 0xFF );
    data_buf[ 4 ] = ( uint8_t )( data_in & 0xFF );
    data_buf[ 5 ] = ( uint8_t )( ( data_in >> 8 ) & 0xFF );

    if ( ctx->crc_en )
    {
        data_buf[ 6 ] = brushless33_calculate_crc8 ( data_buf, 6 );
        error_flag |= brushless33_i2c_write ( ctx, data_buf, 6 );
    }
    else
    {
        error_flag |= brushless33_i2c_write ( ctx, data_buf, 5 );
    }

    return error_flag;
}

err_t brushless33_write_reg_32 ( brushless33_t *ctx, uint32_t mem_addr, uint32_t data_in )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint8_t data_buf[ 9 ] = { 0 };
    uint8_t ctrl = 0;

    data_buf[ 0 ] = ctx->slave_address << 1;
    ctrl = ( ( ctx->crc_en & 1 ) << 6 ) | ( BRUSHLESS33_CTRL_DLEN_32_BIT << 4 ) | ( ( mem_addr >> 16 ) & 0x0F );
    data_buf[ 1 ] = ctrl;
    data_buf[ 2 ] = ( uint8_t )( ( mem_addr >> 8 ) & 0xFF );
    data_buf[ 3 ] = ( uint8_t )( mem_addr & 0xFF );
    data_buf[ 4 ] = ( uint8_t )( data_in & 0xFF );
    data_buf[ 5 ] = ( uint8_t )( ( data_in >> 8 ) & 0xFF );
    data_buf[ 6 ] = ( uint8_t )( ( data_in >> 16 ) & 0xFF );
    data_buf[ 7 ] = ( uint8_t )( ( data_in >> 24 ) & 0xFF );

    if ( ctx->crc_en )
    {
        data_buf[ 8 ] = brushless33_calculate_crc8 ( data_buf, 8 );
        error_flag |= brushless33_i2c_write ( ctx, data_buf, 8 );
    }
    else
    {
        error_flag |= brushless33_i2c_write ( ctx, data_buf, 7 );
    }

    return error_flag;
}

err_t brushless33_write_reg_64 ( brushless33_t *ctx, uint32_t mem_addr, uint32_t data_in_msb, uint32_t data_in_lsb )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint8_t data_buf[ 13 ] = { 0 };
    uint8_t ctrl = 0;

    data_buf[ 0 ] = ctx->slave_address << 1;
    ctrl = ( ( ctx->crc_en & 1 ) << 6 ) | ( BRUSHLESS33_CTRL_DLEN_64_BIT << 4 ) | ( ( mem_addr >> 16 ) & 0x0F );
    data_buf[ 1 ] = ctrl;
    data_buf[ 2 ] = ( uint8_t )( ( mem_addr >> 8 ) & 0xFF );
    data_buf[ 3 ] = ( uint8_t )( mem_addr & 0xFF );
    data_buf[ 4 ] = ( uint8_t )( data_in_lsb & 0xFF );
    data_buf[ 5 ] = ( uint8_t )( ( data_in_lsb >> 8 ) & 0xFF );
    data_buf[ 6 ] = ( uint8_t )( ( data_in_lsb >> 16 ) & 0xFF );
    data_buf[ 7 ] = ( uint8_t )( ( data_in_lsb >> 24 ) & 0xFF );
    data_buf[ 8 ] = ( uint8_t )( data_in_msb & 0xFF );
    data_buf[ 9 ] = ( uint8_t )( ( data_in_msb >> 8 ) & 0xFF );
    data_buf[ 10 ] = ( uint8_t )( ( data_in_msb >> 16 ) & 0xFF );
    data_buf[ 11 ] = ( uint8_t )( ( data_in_msb >> 24 ) & 0xFF );

    if ( ctx->crc_en )
    {
        data_buf[ 12 ] = brushless33_calculate_crc8 ( data_buf, 12 );
        error_flag |= brushless33_i2c_write ( ctx, data_buf, 12 );
    }
    else
    {
        error_flag |= brushless33_i2c_write ( ctx, data_buf, 11 );
    }

    return error_flag;
}

err_t brushless33_read_reg_16 ( brushless33_t *ctx, uint32_t mem_addr, uint16_t *data_out )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint8_t data_buf[ 8 ] = { 0 };
    uint8_t ctrl = 0;
    uint8_t rlen = 0;

    data_buf[ 0 ] = ctx->slave_address << 1;
    ctrl = ( ( ctx->crc_en & 1 ) << 6 ) | ( BRUSHLESS33_CTRL_DLEN_16_BIT << 4 ) | ( ( mem_addr >> 16 ) & 0x0F );
    data_buf[ 1 ] = BRUSHLESS33_CTRL_READ_BIT | ctrl;
    data_buf[ 2 ] = ( uint8_t )( ( mem_addr >> 8 ) & 0xFF );
    data_buf[ 3 ] = ( uint8_t )( mem_addr & 0xFF );
    data_buf[ 4 ] = ( ctx->slave_address << 1 ) | BRUSHLESS33_I2C_READ_BIT;

    if ( ctx->crc_en )
    {
        rlen = 3;
    }
    else
    {
        rlen = 2;
    }

    error_flag |= brushless33_i2c_read ( ctx, data_buf, rlen );

    if ( ctx->crc_en )
    {
        uint8_t crc_calc = brushless33_calculate_crc8 ( data_buf, 7 );
        if ( data_buf[ 7 ] != crc_calc )
        {
            error_flag |= BRUSHLESS33_ERROR;
        }
    }

    *data_out = ( uint16_t )( ( ( uint16_t )data_buf[ 6 ] << 8 ) | data_buf[ 5 ] );

    return error_flag;
}

err_t brushless33_read_reg_32 ( brushless33_t *ctx, uint32_t mem_addr, uint32_t *data_out )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint8_t data_buf[ 10 ] = { 0 };
    uint8_t ctrl = 0;
    uint8_t rlen = 0;

    data_buf[ 0 ] = ctx->slave_address << 1;
    ctrl = ( ( ctx->crc_en & 1 ) << 6 ) | ( BRUSHLESS33_CTRL_DLEN_32_BIT << 4 ) | ( ( mem_addr >> 16 ) & 0x0F );
    data_buf[ 1 ] = BRUSHLESS33_CTRL_READ_BIT | ctrl;
    data_buf[ 2 ] = ( uint8_t )( ( mem_addr >> 8 ) & 0xFF );
    data_buf[ 3 ] = ( uint8_t )( mem_addr & 0xFF );
    data_buf[ 4 ] = ( ctx->slave_address << 1 ) | BRUSHLESS33_I2C_READ_BIT;

    if ( ctx->crc_en )
    {
        rlen = 5;
    }
    else
    {
        rlen = 4;
    }

    error_flag |= brushless33_i2c_read ( ctx, data_buf, rlen );

    if ( ctx->crc_en )
    {
        uint8_t crc_calc = brushless33_calculate_crc8 ( data_buf, 9 );
        if ( data_buf[ 9 ] != crc_calc )
        {
            error_flag |= BRUSHLESS33_ERROR;
        }
    }

    *data_out = ( uint32_t )data_buf[ 5 ] |
                ( ( uint32_t )data_buf[ 6 ] << 8 ) |
                ( ( uint32_t )data_buf[ 7 ] << 16 ) |
                ( ( uint32_t )data_buf[ 8 ] << 24 );

    return error_flag;
}

err_t brushless33_read_reg_64 ( brushless33_t *ctx, uint32_t mem_addr, uint32_t *data_out_msb, uint32_t *data_out_lsb )
{
    err_t error_flag = BRUSHLESS33_OK;
    uint8_t data_buf[ 14 ] = { 0 };
    uint8_t ctrl = 0;
    uint8_t rlen = 0;

    data_buf[ 0 ] = ctx->slave_address << 1;
    ctrl = ( ( ctx->crc_en & 1 ) << 6 ) | ( BRUSHLESS33_CTRL_DLEN_64_BIT << 4 ) | ( ( mem_addr >> 16 ) & 0x0F );
    data_buf[ 1 ] = BRUSHLESS33_CTRL_READ_BIT | ctrl;
    data_buf[ 2 ] = ( uint8_t )( ( mem_addr >> 8 ) & 0xFF );
    data_buf[ 3 ] = ( uint8_t )( mem_addr & 0xFF );
    data_buf[ 4 ] = ( ctx->slave_address << 1 ) | BRUSHLESS33_I2C_READ_BIT;

    if ( ctx->crc_en )
    {
        rlen = 9;
    }
    else
    {
        rlen = 8;
    }

    error_flag |= brushless33_i2c_read ( ctx, data_buf, rlen );

    if ( ctx->crc_en )
    {
        uint8_t crc_calc = brushless33_calculate_crc8 ( data_buf, 13 );
        if ( data_buf[ 13 ] != crc_calc )
        {
            error_flag |= BRUSHLESS33_ERROR;
        }
    }

    *data_out_lsb = ( uint32_t )data_buf[ 5 ] |
                    ( ( uint32_t )data_buf[ 6 ] << 8 ) |
                    ( ( uint32_t )data_buf[ 7 ] << 16 ) |
                    ( ( uint32_t )data_buf[ 8 ] << 24 );

    *data_out_msb = ( uint32_t )data_buf[ 9 ] |
                    ( ( uint32_t )data_buf[ 10 ] << 8 ) |
                    ( ( uint32_t )data_buf[ 11 ] << 16 ) |
                    ( ( uint32_t )data_buf[ 12 ] << 24 );

    return error_flag;
}

err_t brushless33_set_duty_cycle ( brushless33_t *ctx, float duty_cycle )
{
    if ( duty_cycle < 0.0 )
    {
        duty_cycle = 0.0;
    }
    if ( duty_cycle > 1.0 )
    {
        duty_cycle = 1.0;
    }

    uint16_t ocr = ( uint16_t )( duty_cycle * ( ctx->pwm_max + 1 ) );
    if ( ocr > ctx->pwm_max )
    {
        ocr = ctx->pwm_max;
    }
    OCR1A = ocr;

    return BRUSHLESS33_OK;
}

err_t brushless33_pwm_start ( brushless33_t *ctx )
{
    ICR1 = ctx->pwm_max;
    TCNT1 = 0;
    TCCR1A = ( 1 << WGM11 ) | ( 1 << COM1A1 );
    TCCR1B = ( 1 << WGM13 ) | ( 1 << WGM12 ) | ( 1 << CS10 );
    return BRUSHLESS33_OK;
}

err_t brushless33_pwm_stop ( brushless33_t *ctx )
{
    TCCR1A &= ~( 1 << COM1A1 );
    digitalWrite( ctx->speed_pin, LOW );
    return BRUSHLESS33_OK;
}

void brushless33_set_direction ( brushless33_t *ctx, uint8_t dir )
{
    digitalWrite( ctx->dir, dir );
}

void brushless33_switch_direction ( brushless33_t *ctx )
{
    if ( digitalRead( ctx->dir ) == BRUSHLESS33_DIR_CW )
    {
        digitalWrite( ctx->dir, BRUSHLESS33_DIR_CCW );
    }
    else
    {
        digitalWrite( ctx->dir, BRUSHLESS33_DIR_CW );
    }
}

void brushless33_pull_brake ( brushless33_t *ctx )
{
    digitalWrite( ctx->brake, 1 );
}

void brushless33_release_brake ( brushless33_t *ctx )
{
    digitalWrite( ctx->brake, 0 );
}

uint8_t brushless33_get_fault_pin ( brushless33_t *ctx )
{
    return digitalRead( ctx->fault );
}

err_t brushless33_read_fault ( brushless33_t *ctx, uint32_t *gate_drv_flt, uint32_t *controller_flt )
{
    return brushless33_read_reg_64 ( ctx, BRUSHLESS33_RREG_FAULT_STATUS_GATE_DRIVER, controller_flt, gate_drv_flt );
}

err_t brushless33_clear_fault ( brushless33_t *ctx )
{
    return brushless33_write_reg_32 ( ctx, BRUSHLESS33_RREG_DEV_CTRL, BRUSHLESS33_DEV_CTRL_CLR_FLT |
                                                                      BRUSHLESS33_DEV_CTRL_CLR_FLT_RETRY_CNT );
}

err_t brushless33_run_auto_mpet ( brushless33_t *ctx )
{
    uint32_t mtr_params = 0;
    uint32_t reg_state = 0;
    err_t err = BRUSHLESS33_OK;
    unsigned long start_time = 0;
    bool completed = false;

    Serial.println( F( "\n=== Preparando Parametros de Calibracion ===" ) );

    // Detener el motor y liberar frenos para una medicion en reposo
    brushless33_release_brake ( ctx );
    brushless33_set_duty_cycle ( ctx, 0.0f );
    delay ( 200 );

    // Limpiar cualquier falla latente en el chip
    brushless33_clear_fault ( ctx );
    delay ( 100 );

    // CLOSED_LOOP4 (0x8E): MAX_SPEED = 6000 (1000 Hz electricos) para que las rampas
    // del MPET no calculen un objetivo de 0 Hz; se conservan KP/KI del default_cfg
    err = brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, BRUSHLESS33_MPET_CLOSED_LOOP4_CFG );
    if ( err != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error: No se pudo configurar MAX_SPEED (CLOSED_LOOP4)." ) );
        return err;
    }
    delay ( 50 );

    // ISD_CONFIG (0x80): STAT_DETECT_THR = 7 para que el MPET no se quede
    // esperando en la fase de freno (estado 0x11) por ruido residual del motor
    err = brushless33_write_reg_32 ( ctx, BRUSHLESS33_EREG_ALG_CFG_ISD_CONFIG, BRUSHLESS33_MPET_ISD_CONFIG_CFG );
    if ( err != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error: No se pudo ajustar ISD_CONFIG." ) );
        return err;
    }
    delay ( 50 );

    Serial.println( F( "=== Iniciando Rutina de Auto-Configuracion MPET ===" ) );

    // ALGO_CTRL2 (0xEE): activa la medicion completa y guarda en shadow registers.
    // Bits: MPET_CMD (5), MPET_R (4), MPET_L (3), MPET_KE (2), MPET_MECH (1), MPET_WRITE_SHADOW (0).
    err = brushless33_write_reg_32 ( ctx, BRUSHLESS33_RREG_ALG_CTRL_ALGO_CTRL2, BRUSHLESS33_MPET_CMD_VALUE );
    if ( err != BRUSHLESS33_OK )
    {
        Serial.println( F( "Error: No se pudo iniciar el comando MPET por I2C." ) );
        return err;
    }

    // Duty moderado (15 %) para dar energia a la aceleracion de la fase de Ke
    brushless33_set_duty_cycle ( ctx, BRUSHLESS33_MPET_KE_DUTY );
    delay ( 300 ); // dar tiempo a que el chip salga de MOTOR_IDLE

    // Monitorear ALGORITHM_STATE (0x210) hasta MPET_DONE o timeout
    start_time = millis( );
    while ( ( millis( ) - start_time ) < BRUSHLESS33_MPET_TIMEOUT_MS )
    {
        err = brushless33_read_reg_32 ( ctx, BRUSHLESS33_RREG_ALG_VAR_ALGORITHM_STATE, &reg_state );
        if ( err == BRUSHLESS33_OK )
        {
            uint16_t current_state = ( uint16_t )( reg_state & 0xFFFF );

            Serial.print( F( "Estado del Algoritmo: 0x" ) );
            Serial.println( current_state, HEX );

            if ( current_state == BRUSHLESS33_ALGO_STATE_MPET_STOP_WAIT )
            {
                Serial.println( F( " -> Esperando que el motor se detenga por completo..." ) );
            }
            else if ( current_state == BRUSHLESS33_ALGO_STATE_MPET_BRAKE )
            {
                Serial.println( F( " -> Aplicando freno para asegurar que el motor quede quieto..." ) );
            }
            else if ( current_state == BRUSHLESS33_ALGO_STATE_MPET_RL_MEASURE )
            {
                Serial.println( F( " -> Midiendo Resistencia e Inductancia (R y L)..." ) );
            }
            else if ( current_state == BRUSHLESS33_ALGO_STATE_MPET_KE_MEASURE )
            {
                Serial.println( F( " -> Acelerando motor para medir constante Back-EMF (Ke)..." ) );
            }
            else if ( current_state == BRUSHLESS33_ALGO_STATE_MPET_DONE )
            {
                Serial.println( F( " -> Rutina MPET completada con EXITO!" ) );
                completed = true;
                break;
            }
            else if ( current_state == BRUSHLESS33_ALGO_STATE_MPET_FAULT )
            {
                Serial.println( F( " -> ERROR: Rutina MPET fallo (MOTOR_MPET_FAULT)." ) );
                break;
            }
            else if ( current_state == 0x00 )
            {
                // MOTOR_IDLE: el chip aun no arranca la rutina, se sigue esperando
                Serial.println( F( " -> MOTOR_IDLE: esperando inicio de la rutina MPET..." ) );
            }
        }
        delay ( 500 );
    }

    // Apagar el PWM al terminar la prueba
    brushless33_set_duty_cycle ( ctx, 0.0f );

    if ( !completed )
    {
        Serial.println( F( "Error: Tiempo de espera agotado para el MPET." ) );
        return BRUSHLESS33_ERROR;
    }

    // Leer los parametros que el chip ha calculado y guardado en MTR_PARAMS (0xE6)
    err = brushless33_read_reg_32 ( ctx, BRUSHLESS33_RREG_SYS_STATUS_MTR_PARAMS, &mtr_params );
    if ( err == BRUSHLESS33_OK )
    {
        uint8_t r_measured = ( uint8_t )( ( mtr_params >> 24 ) & 0xFF );
        uint8_t ke_measured = ( uint8_t )( ( mtr_params >> 16 ) & 0xFF );
        uint8_t l_measured = ( uint8_t )( ( mtr_params >> 8 ) & 0xFF );

        Serial.println( F( "\n=== Parametros medidos y aplicados ===" ) );
        Serial.print  ( F( " Codigo Resistencia (MOTOR_R): 0x" ) );
        Serial.println( r_measured, HEX );
        Serial.print  ( F( " Codigo Inductancia (MOTOR_L): 0x" ) );
        Serial.println( l_measured, HEX );
        Serial.print  ( F( " Codigo BEMF Const (MOTOR_BEMF_CONST): 0x" ) );
        Serial.println( ke_measured, HEX );
        Serial.println( F( "======================================\n" ) );
    }

    return BRUSHLESS33_OK;
}

// 2. Lectura de Velocidad Mecánica Corregida (IQ27, MAX_SPEED y 7 pares de polos)
uint32_t brushless33_read_speed_rpm ( brushless33_t *ctx ) {
    uint32_t cl4_val = 0;
    uint32_t speed_fdbk_raw = 0;
    
    // Leer el registro CLOSED_LOOP4 (0x8E) para obtener la referencia de velocidad máxima activa
    if ( brushless33_read_reg_32( ctx, BRUSHLESS33_EREG_ALG_CFG_CLOSED_LOOP4, &cl4_val ) != BRUSHLESS33_OK ) {
        return 0;
    }
    
    // Extraer el campo MAX_SPEED de 14 bits inferiores
    uint32_t max_speed_reg = cl4_val & BRUSHLESS33_CLOSED_LOOP4_MAX_SPEED_MASK;
    if ( max_speed_reg == 0 ) {
        return 0; // Protegemos contra divisiones por cero antes de que el chip esté inicializado
    }
    
    // Convertir el valor del registro a Hercios eléctricos reales (1 LSB = 1/6 Hz)
    float max_speed_hz = ( float )max_speed_reg / 6.0f;
    
    // Leer la velocidad de lazo cerrado estimada actual en SPEED_FDBK (0x752)
    if ( brushless33_read_reg_32( ctx, BRUSHLESS33_RREG_ALG_VAR_SPEED_FDBK, &speed_fdbk_raw ) != BRUSHLESS33_OK ) {
        return 0;
    }
    
    // Traducir el estimador IQ27 a frecuencia eléctrica real en Hz
    float speed_hz = ( ( float )( int32_t )speed_fdbk_raw / 134217728.0f ) * max_speed_hz;
    
    // Convertir frecuencia eléctrica a revoluciones mecánicas por minuto (RPM)
    // RPM = (Hz_eléctricos * 60) / pares_de_polos (en tu motor de 930KV son 7 pares de polos)
    float rpm = ( speed_hz * 60.0f ) / 7.0f;
    
    return ( uint32_t )abs( rpm );
}

float brushless33_read_vm_voltage ( brushless33_t *ctx )
{
    uint32_t raw = 0;
    if ( brushless33_read_reg_32 ( ctx, BRUSHLESS33_RREG_ALG_VAR_VM_VOLTAGE, &raw ) != BRUSHLESS33_OK )
    {
        return 0.0f;
    }
    // El registro VM_VOLTAGE (0x478) esta en formato IQ27: V = raw * 60 / 2^27
    return ( ( float )raw * 60.0f ) / 134217728.0f;
}

float brushless33_read_bus_current ( brushless33_t *ctx ) {
    uint32_t raw = 0;
    if ( brushless33_read_reg_32( ctx, BRUSHLESS33_RREG_ALG_VAR_BUS_CURRENT, &raw ) == BRUSHLESS33_OK ) {
        // Forzamos el casteo a un entero con signo de 32 bits (permite leer corrientes negativas de frenado)
        int32_t signed_raw = ( int32_t )raw;
        return ( ( float )signed_raw * 1.25f ) / 134217728.0f; // 134217728 es 2^27
    }
    return 0.0f;
}

// ------------------------------------------------------------------------- END
