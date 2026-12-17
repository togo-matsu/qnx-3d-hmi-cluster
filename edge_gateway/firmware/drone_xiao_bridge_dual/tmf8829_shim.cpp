/**************************************************************************************************
* Copyright © 2024 ams-OSRAM AG                                                                   *
* All rights are reserved.                                                                        *
*                                                                                                 *
* FOR FULL LICENSE TEXT SEE LICENSES-MIT.TXT                                                      *
*                                                                                                 *
**************************************************************************************************/

#include "tmf8829_shim.h"
#include <SPI.h>
static SPISettings tmfSpi(1000000, MSBFIRST, SPI_MODE0);
#include "tmf8829.h"
#include "Arduino.h"
#include <Wire.h>


void delayInMicroseconds(uint32_t w){if(w>=1000)delay(w/1000);delayMicroseconds(w%1000);}

uint32_t getSysTick ( )
{
  return micros( );
}

uint8_t readProgramMemoryByte ( uint32_t address )
{
  return pgm_read_byte( address );
}

void enablePinHigh(void *d) {
  (void)d;
  digitalWrite(ENABLE_PIN, HIGH);
  delay(15);
  uint8_t id = 0, f8 = 0, w1 = 0x01, r1 = 0, w0 = 0x00;
  i2cRxReg(d, 0, 0xE3, 1, &id);
  i2cRxReg(d, 0, 0xF8, 1, &f8);
  i2cTxReg(d, 0, 0xE2, 1, &w1);
  i2cRxReg(d, 0, 0xE2, 1, &r1);
  i2cTxReg(d, 0, 0xE2, 1, &w0);
  Serial.printf("[DBG] EN=HIGH ID=0x%02X F8=0x%02X E2_WR=0x%02X\n", id, f8, r1);
}

void enablePinLow ( void * dptr )
{
  (void)dptr; // not used here
  digitalWrite( ENABLE_PIN, LOW );   
}

void configurePins ( void * dptr )
{
  (void)dptr; // not used here
  // configure ENABLE pin and interupt pin
  pinOutput( ENABLE_PIN );
  pinInput( INTERRUPT_PIN );
  pinInput( TRIGGER_INTERRUPT_PIN );                 // if interrupt PIN is used
}

void i2cOpen(void *d, uint32_t c){(void)d;(void)c;pinMode(2,OUTPUT);digitalWrite(2,HIGH);SPI.begin(7,8,9,-1);}

void i2cClose(void *d){(void)d;SPI.end();}

void printChar ( char c ) 
{
  Serial.print( c );
}

void printInt ( int32_t i )
{
  Serial.print( i, DEC );
}

void printUint ( uint32_t i )
{
  Serial.print( i, DEC );
}

void printUintHex ( uint32_t i )
{
  Serial.print( i, HEX );
}

void printStr ( char * str )
{
  Serial.print( str );    // use only for printing zero-terminated strings: (const char *)
}

void printLn ( void )
{
  Serial.print( '\n' );
}

void inputOpen ( uint32_t baudrate )
{
  Serial.end( );                                     // this clears any old pending data 
  Serial.begin( baudrate );
}

void inputClose ( )
{
  Serial.end( );
}

int8_t inputGetKey ( char *c )
{
  *c = 0;
  if ( Serial.available() )
  {
    *c = Serial.read();
    return 1;
  }
  return 0;
}

void printConstStr ( const char * str )
{
  /* casting back to Arduino specific memory */
  Serial.print( reinterpret_cast<const __FlashStringHelper *>( str ) );
}

void pinOutput ( uint8_t pin )
{
  pinMode( pin, OUTPUT );      /* define a pin as output */
}

void pinInput ( uint8_t pin )
{ 
  pinMode( pin, INPUT );      /* define a pin as input */
}

void setInterruptHandler( void (* handler)( void ) )
{
  attachInterrupt( digitalPinToInterrupt( INTERRUPT_PIN ), handler, FALLING );
}

void disableInterruptHandler( uint8_t pin )
{
  detachInterrupt( digitalPinToInterrupt( pin ) );
}

void disableInterrupts ( void )
{
  noInterrupts( );
}

void enableInterrupts ( void )
{
  interrupts( );
}

char inputGetKey ( )
{
  if ( Serial.available() )
  {
    char c = Serial.read();
    return c;
  }
  return 0;
}

// ----------------------------------------- rx/tx ---------------------------------------
int8_t txReg ( void *dptr, uint8_t slaveAddr, uint8_t regAddr, uint16_t toTx, const uint8_t *txData )
{
    return i2cTxReg(dptr, slaveAddr, regAddr, toTx, txData);
}

int8_t rxReg ( void *dptr, uint8_t slaveAddr, uint8_t regAddr, uint16_t toRx, uint8_t *rxData )
{
    return i2cRxReg(dptr, slaveAddr, regAddr, toRx, rxData);
}

// ----------------------------------------- i2c ---------------------------------------

static int8_t i2cTxOnly ( uint8_t logLevel, uint8_t slaveAddr, uint8_t regAddr, uint16_t toTx, const uint8_t * txData )
{  // split long transfers into max of 32-bytes: 1 byte is register address, up to 31 are payload.
  int8_t res = I2C_SUCCESS;
  uint16_t addr = regAddr;
  do 
  {
    uint8_t tx;
    if ( toTx > ARDUINO_MAX_I2C_TRANSFER - 1) 
    {
      tx = ARDUINO_MAX_I2C_TRANSFER - 1;
    }
    else 
    {
      tx = toTx; // less than 31 bytes 
    }
    if ( logLevel & TMF8829_LOG_LEVEL_I2C ) 
    {
      PRINT_STR( "I2C-TX (0x" );
      PRINT_UINT_HEX( slaveAddr );
      PRINT_STR( ")" );
      PRINT_STR( " tx=" );
      PRINT_INT( tx+1 );          // +1 for regAddr
      PRINT_STR( " 0x" );
      PRINT_UINT_HEX( regAddr );
      if ( logLevel >= TMF8829_LOG_LEVEL_DEBUG ) 
      {
        uint8_t dumpTx = tx;
        const uint8_t * dump = txData;
        while ( dumpTx-- )
        {
          PRINT_STR( " 0x" );
          PRINT_UINT_HEX( *dump );
          dump++;
        }
      }
      PRINT_LN( );
    }

    Wire.beginTransmission( slaveAddr );
    Wire.write( regAddr );
    if ( tx )
    {
      Wire.write( txData, tx );
    }
    toTx -= tx;
    txData += tx;
    if ((addr <= 0xFF) && (addr+tx >=0xFF  ))
    {
      regAddr = 0xFF;
    }
    else
    {
      regAddr += tx;
    }
    addr = regAddr;
    res = Wire.endTransmission( );
  } while ( toTx && res == I2C_SUCCESS );
  return I2C_SUCCESS;
}

static int8_t i2cRxOnly ( uint8_t logLevel, uint8_t slaveAddr, uint16_t toRx, uint8_t * rxData )
{   // split long transfers into max of 32-bytes
  uint8_t expected = 0;
  uint8_t rx = 0;
  int8_t res = I2C_SUCCESS;
  do 
  {
    uint8_t * dump = rxData; // in case we dump on uart, we need the pointer
    if ( toRx > ARDUINO_MAX_I2C_TRANSFER ) 
    {
      expected = ARDUINO_MAX_I2C_TRANSFER;
    }
    else 
    {
      expected = toRx; // less than 32 bytes 
    }
    Wire.requestFrom( slaveAddr, expected );
    rx = 0;
    while ( Wire.available() ) 
    {  // read in all available bytes
      *rxData = Wire.read();
      rxData++;
      toRx--;
      rx++;
    }
    if ( logLevel & TMF8829_LOG_LEVEL_I2C ) 
    {
      PRINT_STR( "I2C-RX (0x" );
      PRINT_UINT_HEX( slaveAddr );
      PRINT_STR( ")" );
      PRINT_STR( " toRx=" );
      PRINT_INT( rx );
      if ( logLevel >= TMF8829_LOG_LEVEL_DEBUG ) 
      {
        uint8_t dumpRx = rx;
        while ( dumpRx-- )
        {
          PRINT_STR( " 0x" );
          PRINT_UINT_HEX( *dump );
          dump++;
        }
      }
      PRINT_LN( );
    }
  } while ( toRx && expected == rx );
  if ( toRx || expected != rx )
  {
    res = I2C_ERR_TIMEOUT;
  }
  return res;
}

int8_t i2cTxReg(void *d, uint8_t a, uint8_t r, uint16_t n, const uint8_t *b) {
  (void)d; (void)a;
  if (!n) return 0;
  static uint8_t txBuf[1026];
  uint16_t c = (n > 1024) ? 1024 : n;
  txBuf[0] = 0x02; txBuf[1] = r;
  memcpy(txBuf + 2, b, c);
  SPI.beginTransaction(tmfSpi);
  digitalWrite(2, LOW);
  SPI.writeBytes(txBuf, c + 2);
  if (n > 1024) SPI.writeBytes(b + 1024, n - 1024);
  digitalWrite(2, HIGH);
  SPI.endTransaction();
  if (r == 0xF8) delay(10);
  return 0;
}

int8_t i2cRxReg(void *d, uint8_t a, uint8_t r, uint16_t n, uint8_t *b) {
  (void)d; (void)a;
  uint8_t hdr[3] = {0x03, r, 0x00};
  SPI.beginTransaction(tmfSpi);
  digitalWrite(2, LOW);
  SPI.writeBytes(hdr, 3);
  for (uint16_t i = 0; i < n; i++) b[i] = SPI.transfer(0x00);
  digitalWrite(2, HIGH);
  SPI.endTransaction();
  return 0;
}

int8_t i2cTxRx(void *d,uint8_t a,uint16_t nt,const uint8_t *bt,uint16_t nr,uint8_t *br){if(nt>1)i2cTxReg(d,a,bt[0],nt-1,bt+1);if(nt>0&&nr>0)return i2cRxReg(d,a,bt[0],nr,br);return 0;}

static uint8_t  gTmfBuf[1024];
static uint16_t gTmfLen = 0;
static uint8_t  gTmfIsRes = 0;
static uint8_t  gTmfLayout = 0;
static uint16_t gTmfPayload = 0;
static uint32_t gTmfFrameNum = 0;
static uint32_t gTmfCnt = 0;

extern "C" {
volatile uint8_t  gTmfDualReady = 0;
volatile uint8_t  gTmfDualStatus = 0;
volatile uint16_t gTmfDualValid = 0;
volatile uint16_t gTmfDualMinMm = 0;
volatile uint32_t gTmfDualFNum = 0;
uint16_t gTmfDualDistMm[256] = {0};
}

void handleReceivedFrameHeaderData ( void * dptr, uint8_t * data )
{
  (void)dptr;
  uint8_t fid  = data[TMF8829_PRE_HEADER_SIZE];
  gTmfIsRes    = ((fid & 0xF0) == 0x10) ? 1 : 0;
  gTmfLayout   = data[TMF8829_PRE_HEADER_SIZE + 1];
  gTmfPayload  = (uint16_t)data[TMF8829_PRE_HEADER_SIZE + 2]
               | ((uint16_t)data[TMF8829_PRE_HEADER_SIZE + 3] << 8);
  gTmfFrameNum = (uint32_t)data[TMF8829_PRE_HEADER_SIZE + 4]
               | ((uint32_t)data[TMF8829_PRE_HEADER_SIZE + 5] << 8)
               | ((uint32_t)data[TMF8829_PRE_HEADER_SIZE + 6] << 16)
               | ((uint32_t)data[TMF8829_PRE_HEADER_SIZE + 7] << 24);
  gTmfLen = 0;
}

void handleReceivedResultData ( void * dptr, uint8_t * data, uint16_t size )
{
  (void)dptr;
  if (!gTmfIsRes) return;
  if (gTmfLen + size <= sizeof(gTmfBuf)) {
    memcpy(gTmfBuf + gTmfLen, data, size);
    gTmfLen += size;
  } else {
    gTmfIsRes = 0;
  }
}

void handleReceivedHistogramData( void * dptr, uint8_t * data, uint16_t size )
{
  tmf8829Driver * driver = (tmf8829Driver *)dptr;
  (void)size;
  if ( driver->logLevel >= TMF8829_LOG_LEVEL_RESULTS )
  {
    printHistogram( driver, data, size );
  }
  // Note: data size ==1 Error for EOF check, change buffer size !
}

void handleReceivedResultDataEnd ( void * dptr )
{
  (void)dptr;
  if (!gTmfIsRes) return;
  gTmfIsRes = 0;
  if (gTmfLayout != 1 || gTmfLen != 780) return;

  uint8_t  st  = gTmfBuf[776];
  uint16_t eof = (uint16_t)gTmfBuf[778] | ((uint16_t)gTmfBuf[779] << 8);
  if (eof != TMF8829_FRAME_EOF || !(st & 0x01)) return;

  uint16_t minMm = 65535;
  uint16_t validCnt = 0;
  for (uint16_t i = 0; i < 256; i++) {
    uint16_t dq = (uint16_t)gTmfBuf[i * 3] | ((uint16_t)gTmfBuf[i * 3 + 1] << 8);
    uint16_t mm = dq >> 2;
    uint8_t  sn = gTmfBuf[i * 3 + 2];
    if (mm > 0 && sn > 0) {
      gTmfDualDistMm[i] = mm;
      validCnt++;
      if (mm < minMm) minMm = mm;
    } else {
      gTmfDualDistMm[i] = 0;
    }
  }
  gTmfDualStatus = st;
  gTmfDualValid  = validCnt;
  gTmfDualMinMm  = (minMm == 65535) ? 0 : minMm;
  gTmfDualFNum   = gTmfFrameNum;
  gTmfDualReady  = 1;
}

void handleReceivedHistogramDataEnd( void * dptr )
{
  tmf8829Driver * driver = (tmf8829Driver *)dptr;

  if (driver->logLevel >= TMF8829_LOG_LEVEL_RESULTS_HEADER )
  {
    PRINT_LN( );
  }
}

// Result Header printing:
// #Obj,<i2c_slave_address>,<fifostatus>,<systick>,
//      <frame_identifier>,<result_layout>,<payload>,<frameNumber>,
//      <temperature0>,<temperature1>,<temperature2>,<bdv_value>,<ref_peak_position1>, <ref_peak_position2>
void printResultHeader ( void * dptr, uint8_t * data, uint8_t len )
{
  tmf8829Driver * driver = (tmf8829Driver *)dptr;  
  if ( len == (TMF8829_PRE_HEADER_SIZE + TMF8829_FRAME_HEADER_SIZE) )
  {
    uint32_t sysTick = tmf8829GetUint32( data + 1 );
    uint16_t payload = tmf8829GetUint16( data + TMF8829_PRE_HEADER_SIZE + 2 );
    uint32_t frameNum = tmf8829GetUint32( data + TMF8829_PRE_HEADER_SIZE + 4 );
    uint16_t refPos1 = tmf8829GetUint16( data + TMF8829_PRE_HEADER_SIZE + 12 );
    uint16_t refPos2 = tmf8829GetUint16( data + TMF8829_PRE_HEADER_SIZE + 14 );
    PRINT_STR( "#Obj" );
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( driver->i2cSlaveAddress );
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ 0 ] );
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( sysTick );
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ TMF8829_PRE_HEADER_SIZE ] ); //ID
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ TMF8829_PRE_HEADER_SIZE + 1 ] ); // Layout
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( payload ); // Payload
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( frameNum ); // Frame Number
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ TMF8829_PRE_HEADER_SIZE + 8 ] ); // Temp0
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ TMF8829_PRE_HEADER_SIZE + 9 ] ); // Temp1
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ TMF8829_PRE_HEADER_SIZE + 10 ] ); // Temp2
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( data[ TMF8829_PRE_HEADER_SIZE + 11 ] ); // BDV
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( refPos1 ); // Ref Pos 1
    PRINT_CHAR( SEPARATOR );
    PRINT_UINT( refPos2 ); // Ref Pos 2
  }
  else // result structure too short
  {
    PRINT_STR( "#Err" );
    PRINT_CHAR( SEPARATOR );
    PRINT_STR( "header size length wrong" );
    PRINT_CHAR( SEPARATOR );
    PRINT_INT( len );
    PRINT_LN( );
  }
}

void printResults ( void * dptr, uint8_t * data, uint16_t len )
{
  (void) dptr; // not used for this platform
  uint16_t cnt;
  
  for ( cnt = 0 ; cnt < len ; cnt ++ )
  {
    PRINT_INT( data[cnt] );
    PRINT_CHAR( SEPARATOR );
  }
}

void printHistogram ( void * dptr, uint8_t * data, uint16_t len )
{
  (void) dptr; // not used for this platform
  uint16_t cnt;

  for ( cnt = 0 ; cnt < len ; cnt ++ )
  {
    PRINT_INT( data[cnt] );
    PRINT_CHAR( SEPARATOR );
  }

}
