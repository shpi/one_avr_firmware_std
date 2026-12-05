/*
 *  SHPI.one Basic Firmware v2.0
 *
 *  TEST BRANCH test/vgh-vgl-vcom: panel VGH, VGL and VCOM adjustable over
 *  I2C (0x9A/0x9B/0x9C), reset cause readable (0x26). Not a release build.
 *
 *
 *
 * Basic Firmware for ATmega32u4 slave,  no radio module support included
 *
 * Jul    15th, 2019  v 1.1b initial Version
 * October 4th, 2019  v1.2  Beta
 *    NEW: implemented CRC Check via CRC8  CCITT

 * Aug 28th, 2020 v2.0
 *
 *
 *
 *
 * Author: Lutz Harder
 * License: GNU GPL
 */

#define FW_VERSION  0x03
#define LED_COUNT 2
#define FAN_SAMPLE_TICKS (F_CPU / 256UL / 2UL)
#define I2C_ADDR 0x2A
#define LCD_WRITE_DELAY 0.5
#define LCD_WAIT 200
#define ws2812_resettime  300
#define ws2812_port D
#define ws2812_pin  5

#define SDA_LINE  (PIND & (1<<PD1))
#define SCL_LINE  (PIND & (1<<PD0))

#include <util/crc16.h>
#include <avr/wdt.h>
#include <avr/power.h>
#include <avr/io.h>
#include <stdlib.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <util/twi.h>
#include <util/atomic.h>
#include "light_ws2812.c"
#include "light_ws2812.h"
#include "current_rms.h"

#define CURRENT_ADC_CHANNEL 9
#define CURRENT_SAMPLE_TICKS (F_CPU / 8UL / 2000UL)
#include "fan_control.h"

/* State shared with interrupt handlers must be visible to both contexts. */
volatile struct cRGB led[LED_COUNT];
volatile uint8_t displaychange, jumptobootloader, watchdog, display = 0xff;
volatile uint8_t display_pixels = 1, led_position, crc_active = 0xff;
/* SHPI.one has the active-low heater switch on PE2. */
volatile uint8_t heater_control_enabled = 0xff;
volatile uint8_t commandbyte = 0xff, twdrbuffer, buffer_address = 0xff;
volatile uint8_t bllevel = 31, newbllevel = 31, changeled, i2cerror, fanlevel = 254;
volatile uint16_t freeram, a0, a1, a2, a3, a4, a5, a7, a7avg, vcc, temp, rpm, fanspin;
volatile uint32_t isrtimer;
static volatile struct fan_control fan_state = { .duty = FAN_AUTO_INITIAL_DUTY };
static volatile uint8_t fan_generation;
uint16_t watchi2c;
volatile uint8_t current_status, current_active, current_ready;
volatile struct current_rms_accumulator current_window;
/* TWI transaction state is owned by the TWI ISR. */
static uint8_t crc, write_accepted, write_crc_mode, dfu_ack_sent;
static uint8_t read_data[3], read_length, read_crc, read_position;

/* Test branch: reset cause from MCUSR (PORF=1, EXTRF=2, BORF=4, WDRF=8,
 * JTRF=16). Captured in .init3 before main; the watchdog is switched off
 * there, because after a watchdog reset it would otherwise keep running with
 * its 16 ms reset timeout and setup() (>0.5 s) could never finish.
 */
uint8_t reset_cause __attribute__((section(".noinit")));
void get_mcusr(void) __attribute__((naked, used, section(".init3")));
void get_mcusr(void)
{
    reset_cause = MCUSR;
    MCUSR = 0;
    wdt_disable();
}

/* Test branch: ILI9806E page 1 power registers, adjustable over I2C. */
#define LCD_VGH_DEFAULT  0x84 /* 0x43: VGH clamp on, 12.5 V */
#define LCD_VGL_DEFAULT  0x84 /* 0x44: VGL clamp on, -9.0 V */
#define LCD_VCOM_DEFAULT 0x77 /* 0x53: VCOM -1.675 V (0x52 = 0) */
/* Datasheet 4.4.26: VCOM >= VCL + 0.3 V; VCL is clamped to -3.0 V. */
#define LCD_VCOM_MAX     0xC9 /* -2.700 V */
static volatile uint8_t lcd_vgh = LCD_VGH_DEFAULT, lcd_vgl = LCD_VGL_DEFAULT;
static volatile uint8_t lcd_vcom = LCD_VCOM_DEFAULT;
static volatile uint8_t lcd_power_pending, lcd_ready;


uint16_t data_lcd_shpi397[] =
{

0x0FF,0x1FF,0x198,0x106,0x104,0x101,
0x008,0x110,
0x021,0x10D, /* DPL=0: data at rising PCLK; the Pi inverts PCLK (0x06F216). */
0x030,0x102,
0x031,0x100,
0x040,0x110,
0x041,0x155,
0x042,0x102,    
0x043,0x100 | LCD_VGH_DEFAULT,
0x044,0x100 | LCD_VGL_DEFAULT,
0x050,0x178,  
0x051,0x178, 
0x052,0x100,
0x053,0x100 | LCD_VCOM_DEFAULT,
0x057,0x160,
0x060,0x107,
0x061,0x100, 
0x062,0x108, 
0x063,0x100, 
0x0A0,0x100,
0x0A1,0x107,
0x0A2,0x10C,
0x0A3,0x10B,
0x0A4,0x103,
0x0A5,0x107,
0x0A6,0x106,
0x0A7,0x104,
0x0A8,0x108,
0x0A9,0x10C,
0x0AA,0x113,
0x0AB,0x106,
0x0AC,0x10D,
0x0AD,0x119,
0x0AE,0x110,
0x0AF,0x100, 
0x0C0,0x100,
0x0C1,0x107,
0x0C2,0x10C,
0x0C3,0x10B,
0x0C4,0x103,
0x0C5,0x107,
0x0C6,0x107,
0x0C7,0x104,
0x0C8,0x108,
0x0C9,0x10C,
0x0CA,0x113,
0x0CB,0x106,
0x0CC,0x10D,
0x0CD,0x118,
0x0CE,0x110,
0x0CF,0x100,
0x0FF,0x1FF,0x198,0x106,0x104,0x106, 
0x000,0x120,
0x001,0x10A,
0x002,0x100,
0x003,0x100,
0x004,0x101,
0x005,0x101,
0x006,0x198,
0x007,0x106,
0x008,0x101,
0x009,0x180,
0x00A,0x100,
0x00B,0x100,
0x00C,0x101,
0x00D,0x101,
0x00E,0x100,
0x00F,0x100,
0x010,0x1F0,
0x011,0x1F4,
0x012,0x101,
0x013,0x100,
0x014,0x100,
0x015,0x1C0,
0x016,0x108,
0x017,0x100,
0x018,0x100,
0x019,0x100,
0x01A,0x100,
0x01B,0x100,
0x01C,0x100,
0x01D,0x100,
0x020,0x101,
0x021,0x123,
0x022,0x145,
0x023,0x167,
0x024,0x101,
0x025,0x123,
0x026,0x145,
0x027,0x167,
0x030,0x111,
0x031,0x111,
0x032,0x100,
0x033,0x1EE,
0x034,0x1FF,
0x035,0x1BB,
0x036,0x1AA,
0x037,0x1DD,
0x038,0x1CC,
0x039,0x166,
0x03A,0x177,
0x03B,0x122,
0x03C,0x122,
0x03D,0x122,
0x03E,0x122,
0x03F,0x122,
0x040,0x122,
0x052,0x110,
0x053,0x110,
0x054,0x113,
0x0FF,0x1FF,0x198,0x106,0x104,0x107,
0x018,0x11D,  
0x017,0x122,
0x002,0x177,
0x026,0x1B2,
0x0E1,0x179,
0x0FF,0x1FF,0x198,0x106,0x104,0x100,   
0x03A,0x160, 
0x035,0x100,
0x011,0x100, 
0xffff,          
0x029,0x100,

};





								
/* Publish only the completed sample; ADC conversion runs with IRQs enabled. */
static void publish_sample(volatile uint16_t *target, uint16_t value)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { *target = value; }
}

/* Clear the pending flag before sending, so a new IRQ update stays pending. */
static void send_leds(void)
{
    struct cRGB snapshot[LED_COUNT];
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        for (uint8_t i = 0; i < LED_COUNT; i++) {
            snapshot[i].r = led[i].r;
            snapshot[i].g = led[i].g;
            snapshot[i].b = led[i].b;
        }
        changeled = 0;
    }
    ws2812_setleds(snapshot, LED_COUNT);
}

/* Called by the TWI ISR; running duty updates retain the stall timer. */
static void set_fan_level(uint8_t value)
{
    OCR0A = fan_control_request(&fan_state, fanlevel, value);
    if (value != fanlevel) {
        fan_generation++;
        if (value == 255 || fanlevel == 255) {
            fanspin = 0;
            isrtimer = 0;
            rpm = 0;
        }
    }
    fanlevel = value;
}

static void update_fan(void)
{
    uint32_t ticks = 0;
    uint16_t pulses = 0;
    uint8_t generation = 0;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (isrtimer >= FAN_SAMPLE_TICKS) {
            ticks = isrtimer;
            pulses = fanspin;
            generation = fan_generation;
            isrtimer = 0;
            fanspin = 0;
        }
    }
    if (ticks) {
        /* Two falling tach edges per revolution; use the actual elapsed time. */
        uint64_t measured = (uint64_t)pulses * 30UL * (F_CPU / 256UL) / ticks;
        uint16_t value = measured > UINT16_MAX ? UINT16_MAX : (uint16_t)measured;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            /* Ignore an old-mode sample if TWI changed the request meanwhile. */
            if (generation == fan_generation) {
                rpm = value;
                OCR0A = fan_control_tick(&fan_state, fanlevel, pulses, value, ticks);
            }
        }
    }
}

void write_backlight(uint8_t data)
{
	uint8_t count = 8;
	do
	{
		PORTD &= ~_BV(PD4);
		_delay_us(50);
		if (!(data & (1 << (count - 1))))
		{
			_delay_us(50);
		}
		PORTD |= _BV(PD4);
		_delay_us(50);
		if ((data & (1 << (count - 1))) != 0)
		{
			_delay_us(50);
		}
		count--;
	} while (count);

	PORTD &= ~_BV(PD4);
	_delay_us(50);
	PORTD |= _BV(PD4);
	_delay_us(50);
}


void init_backlight(void)		 // init AL3050 single wire dimming
{
	PORTD &= ~_BV(PD4);
	_delay_us(3000);
	PORTD |= _BV(PD4);
	_delay_us(120);
	PORTD &= ~_BV(PD4);
	_delay_us(500);
	PORTD |= _BV(PD4);
	_delay_us(5);
	bllevel = 31;
}



								 //  write routine for LCD setup
void write_lcd(uint16_t data, uint8_t count)
{
	PORTD &= ~_BV(PD4);

	do
	{
		PORTB &= ~_BV(PB2);
								 // BITWISE AND -> PB2
		PORTB |= (((data & (1 << (count - 1))) != 0) << 2);
		PORTB &= ~_BV(PB1);
		_delay_us(LCD_WRITE_DELAY);
		PORTB |= _BV(PB1);
		_delay_us(LCD_WRITE_DELAY);
		count--;
	} while (count);
	PORTB &= ~_BV(PB2);
	PORTD |= _BV(PD4);
	_delay_us(LCD_WRITE_DELAY);

}


static void write_lcd_page(uint8_t page)
{
    write_lcd(0x0FF, 9); write_lcd(0x1FF, 9); write_lcd(0x198, 9);
    write_lcd(0x106, 9); write_lcd(0x104, 9); write_lcd(0x100 | page, 9);
}

/* Test branch: send changed power registers to the running panel. The
 * registers are writable in Normal Mode/Sleep Out (datasheet 4.4.19, 4.4.20,
 * 4.4.26). Interrupts stay off for about 0.25 ms, so the TWI display commands
 * (0x98/0x99), which also drive the LCD lines, cannot interleave. PD4 is the
 * LCD chip select and the AL3050 control line: re-initialize the backlight
 * afterwards, like the display commands do.
 */
static void service_lcd_power(void)
{
    if (!lcd_power_pending || current_active) return;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        lcd_power_pending = 0;
        write_lcd_page(1);
        write_lcd(0x043, 9); write_lcd(0x100 | lcd_vgh, 9);
        write_lcd(0x044, 9); write_lcd(0x100 | lcd_vgl, 9);
        write_lcd(0x052, 9); write_lcd(0x100, 9);
        write_lcd(0x053, 9); write_lcd(0x100 | lcd_vcom, 9);
        write_lcd_page(0);
        displaychange = 1;
    }
}

void setup_lcd(void)
{
    PORTD |= _BV(PD4);
    _delay_us(5);

    for (uint16_t x = 0; x < sizeof(data_lcd_shpi397) / sizeof(uint16_t); x++) {
        if (data_lcd_shpi397[x] == 0xffff) {
            /* ILI9806E needs at least 120 ms after Sleep-Out. */
            _delay_ms(LCD_WAIT);
        } else {
            write_lcd(data_lcd_shpi397[x], 9);
        }
    }
    /* Finish Display-On settling before enabling the backlight. */
    _delay_ms(LCD_WAIT);
}


uint16_t read_analog(uint8_t channel)
{
	uint8_t low, high;
	ADCSRA |= _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
	ADCSRB = 0x40;
	ADMUX = ((0 << REFS1) | (1 << REFS0) | (0 << ADLAR));

	if (channel >= 8)			 //
	{
		channel -= 0x08;		 //ch - 8
		ADCSRB |= (1 << MUX5);	 // set MUX5 on ADCSRB to read upper bit ADC8-ADC13
	}
	else
	{
		ADCSRB &= ~(1 << MUX5);	 // clear MUX 5
	}
	channel &= 0x07;
	ADMUX |= channel;			 // selecting channel

	ADCSRA |= _BV(ADEN);
	_delay_ms(2);
	ADCSRA |= (1 << ADSC);

	while ((ADCSRA & _BV(ADSC)));// measuring
	low = ADCL;
	high = ADCH;
	return (high << 8) | low;

}


uint16_t readVcc(void)
{
	ADMUX = _BV(REFS0) | _BV(MUX4) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
	ADCSRA |= _BV(ADEN);
	ADCSRB &= ~_BV(MUX5);
	_delay_ms(2);
	ADCSRA |= 1 << ADSC;
	while ((ADCSRA & _BV(ADSC)));// measuring
	ADCSRA |= 1 << ADSC;
	while ((ADCSRA & _BV(ADSC)));
	/* AVR requires ADCL to be read before ADCH. A zero sample is invalid. */
    uint8_t low = ADCL;
    uint8_t high = ADCH;
    uint16_t sample = (uint16_t)low | ((uint16_t)high << 8);
    uint32_t millivolts = sample ? 1125300UL / sample : 0;
    return millivolts > UINT16_MAX ? 0 : (uint16_t)millivolts;
}


uint16_t GetTemp(void)
{

								 // Set internal V reference, temperature reading
	ADMUX = _BV(REFS1) | _BV(REFS0) | 7;
	ADCSRB = 0x20;				 // ref  24.6
								 // Clear auto trigger and interrupt enable
	ADCSRA &= ~(_BV(ADATE) | _BV(ADIE));
	ADCSRA |= _BV(ADEN);		 // enable the ADC
	_delay_ms(2);				 // delay for voltages to become stable.

	ADCSRA |= _BV(ADSC);		 // measuring
	while ((ADCSRA & _BV(ADSC)));

	ADCSRA |= _BV(ADSC);
	while ((ADCSRA & _BV(ADSC)));

	uint8_t low = ADCL;
    uint8_t high = ADCH;
    return (uint16_t)low | ((uint16_t)high << 8);
}


/* Timer1 compare B triggers the ADC in hardware every 500 us. The next
 * absolute compare is armed by ADC_vect, well before its deadline; Timer0
 * remains dedicated to fan PWM/tach timing. No timer output pin is enabled.
 */
static void current_stop(uint8_t fault)
{
    TCCR1B = 0;
    /* Abort any conversion on timeout and return ADC ownership to main. */
    ADCSRA = _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0) | _BV(ADIF);
    current_active = 0;
    if (fault) {
        current_window.clipped = 1;
        current_status = CURRENT_RMS_FAULT;
    }
    current_ready = 1;
}

static uint8_t current_start(void)
{
    if (current_active || displaychange || lcd_power_pending ||
        (newbllevel < 32 && newbllevel != bllevel)) return 0;
    /* Settle AVCC/channel after internal-temperature conversions and discard
     * one conversion. Only main owns the ADC between acquisition windows.
     */
    (void)read_analog(CURRENT_ADC_CHANNEL);
    current_rms_reset(&current_window);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        TCCR1B = 0;
        TCCR1A = 0;
        TIMSK1 = 0;
        TCNT1 = 0;
        OCR1B = CURRENT_SAMPLE_TICKS;
        TIFR1 = _BV(OCF1B);
        ADCSRB = _BV(MUX5) | _BV(ADTS2) | _BV(ADTS0);
        ADMUX = _BV(REFS0) | (CURRENT_ADC_CHANNEL - 8);
        current_ready = 0;
        current_active = 1;
        /* Do not set ADSC: the first accepted sample must be timer-triggered. */
        ADCSRA = _BV(ADEN) | _BV(ADATE) | _BV(ADIE) | _BV(ADIF) |
                  _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
        TCCR1B = _BV(CS11);
    }
    return 1;
}

ISR(ADC_vect)
{
    uint8_t low = ADCL;
    uint16_t sample = (uint16_t)low | ((uint16_t)ADCH << 8);
    if (!current_active) return;
    a7 = sample;
    current_rms_add(&current_window, sample);
    /* 32 us margin covers scheduling/flag-clear instructions. A late handler
     * must not silently turn this into unevenly spaced samples.
     */
    if ((uint16_t)(TCNT1 - OCR1B) >= CURRENT_SAMPLE_TICKS - 64U ||
        current_window.clipped) {
        current_stop(1);
    } else if (current_window.count == CURRENT_RMS_SAMPLES) {
        current_stop(0);
    } else {
        OCR1B += CURRENT_SAMPLE_TICKS;
        /* W1C: the ADC trigger needs a new rising edge of this flag. */
        TIFR1 = _BV(OCF1B);
    }
}

/* Return nonzero while the ADC belongs to the timed acquisition. */
static uint8_t current_poll(void)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        /* Catch missing ADC interrupts too. Polling occurs about every 2 ms;
         * signed subtraction is wrap-safe for this sub-16 ms deadline.
         */
        if (current_active && (int16_t)(TCNT1 - OCR1B) >
                              (int16_t)(2U * CURRENT_SAMPLE_TICKS))
            current_stop(1);
    }
    if (current_active) return 1;
    if (current_ready) {
        uint16_t result = current_rms_result(&current_window);
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            a7avg = result;
            current_status = result == CURRENT_RMS_INVALID ?
                             CURRENT_RMS_FAULT : CURRENT_RMS_VALID;
            current_ready = 0;
        }
    }
    return 0;
}


uint16_t freeRam(void)
{
	extern char __heap_start, * __brkval;
	int v;
	return (uint16_t) & v - (__brkval == 0 ? (int) & __heap_start : (int) __brkval);
}


void I2C_init(uint8_t address)	 // setup ATmega as I2C slave
{
	cli();

	TWAR = (address << 1);
	TWCR = (1 << TWEN) |		 // TWI Interface enabled.
		(1 << TWIE) | (1 << TWINT) |// Enable TWI Interupt and clear the flag.
								 // Prepare to ACK next time the Slave is addressed.
		(1 << TWEA) | (0 << TWSTA) | (0 << TWSTO) |
		(0 << TWWC);

	buffer_address = 0xFF;

}


ISR(PCINT0_vect)
{
    if (bit_is_clear(PINB, PB4) && fanspin < UINT16_MAX) fanspin++;
}

ISR(TIMER0_OVF_vect)
{
    if (isrtimer < UINT32_MAX) isrtimer++;
}

/* Return success only for an implemented command with a valid value. */
static uint8_t apply_write(uint8_t command, uint8_t value)
{
    switch (command) {
    case 0x87:
        if (value > 31) return 0;
        newbllevel = value;
        break;
    case 0x8d:
        if (value != 0 && value != 0xff) return 0;
        if (value) PORTC |= _BV(PC6); else PORTC &= ~_BV(PC6);
        break;
    case 0x8e:
        if (value != 0 && value != 0xff) return 0;
        if (value) PORTD |= _BV(PD7); else PORTD &= ~_BV(PD7);
        break;
    case 0x8f:
        if (value != 0 && value != 0xff) return 0;
        if (value) PORTB |= _BV(PB6); else PORTB &= ~_BV(PB6);
        break;
    case 0x90:
        /* A timed Pi reset is not implemented; never accept a pretend pulse. */
        if (value != 0 && value != 0xff) return 0;
        if (value) PORTC |= _BV(PC7); else PORTC &= ~_BV(PC7);
        break;
    case 0x91:
        if (!heater_control_enabled) return 0;
        if (value != 0 && value != 0xff) return 0;
        if (value) PORTE &= ~_BV(PE2); else PORTE |= _BV(PE2);
        break;
    case 0x92:
        if (value != 0 && value != 1 && value != 0xff) return 0;
        if (value) PORTB |= _BV(PB5); else PORTB &= ~_BV(PB5);
        if (value == 1) { _delay_us(25); PORTB &= ~_BV(PB5); }
        break;
    case 0x93:
        set_fan_level(value);
        break;
    case 0x94: case 0x95: case 0x96:
        if (led_position >= LED_COUNT) return 0;
        if (command == 0x94) led[led_position].r = value;
        if (command == 0x95) led[led_position].g = value;
        if (command == 0x96) led[led_position].b = value;
        changeled = 1;
        break;
    case 0x98:
        if (value != 0 && value != 0xff) return 0;
        if (value) { write_lcd(0x029, 9); write_lcd(0x013, 9); } else { write_lcd(0x028, 9); }
        display = value;
        displaychange = 1;
        break;
    case 0x99:
        if (value != 0 && value != 1 && value != 0xff) return 0;
        if (value == 0xff) write_lcd(0x023, 9);
        else if (value == 0) write_lcd(0x022, 9);
        else { write_lcd(0x013, 9); }
        display_pixels = value;
        displaychange = 1;
        break;
    case 0x9a: /* Test branch: VGH, page 1 register 0x43 */
    case 0x9b: /* Test branch: VGL, page 1 register 0x44 */
        /* Only VGH_CLPEN/VGL_CLPEN (bit 7) and the level (bits 3:0) exist. */
        if (!lcd_ready || (value & 0x70)) return 0;
        if (command == 0x9a) lcd_vgh = value; else lcd_vgl = value;
        lcd_power_pending = 1;
        break;
    case 0x9c: /* Test branch: VCOM, page 1 register 0x53 (0x52 stays 0) */
        if (!lcd_ready || value > LCD_VCOM_MAX) return 0;
        lcd_vcom = value;
        lcd_power_pending = 1;
        break;
    case 0xa0:
        /* Only off and the diagnostic LED watchdog are supported. */
        if (value > 1) return 0;
        watchdog = value;
        break;
    case 0xa1:
        if (value >= LED_COUNT) return 0;
        led_position = value;
        break;
    case 0xa3:
        if (value != 0 && value != 0xff) return 0;
        if (value && !heater_control_enabled) {
            PORTE &= ~_BV(PE2);
            DDRE |= _BV(PE2);
        } else if (!value) {
            DDRE &= ~_BV(PE2);
            PORTE &= ~_BV(PE2);
        }
        heater_control_enabled = value;
        break;
    case 0xfd:
        if (value != 0xff) return 0;
        /* With CRC enabled wait until the host receives our acknowledgement. */
        if (!write_crc_mode) jumptobootloader = 1;
        break;
    case 0xfe:
        if (value != 0 && value != 0xff) return 0;
        crc_active = value;
        break;
    default:
        return 0;
    }
    return 1;
}

/* Called inside TWI ISR: no writer can interrupt the register snapshot. */
static void prepare_read(uint8_t command)
{
    uint16_t value = 0;
    uint8_t valid = 1;
    read_length = 1;
    read_position = 0;
    switch (command) {
    case 0x00: value = a0; read_length = 2; break;
    case 0x01: value = a1; read_length = 2; break;
    case 0x02: value = a2; read_length = 2; break;
    case 0x03: value = a3; read_length = 2; break;
    case 0x04: value = a4; read_length = 2; break;
    case 0x05: value = a5; read_length = 2; break;
    case 0x06: value = a7; read_length = 2; break;
    case 0x07: value = bllevel; break;
    case 0x08: value = rpm; read_length = 2; break;
    case 0x09: value = vcc; read_length = 2; break;
    case 0x0a: value = temp; read_length = 2; break;
    case 0x0b: value = freeram; read_length = 2; break;
    case 0x0c:
        if (led_position >= LED_COUNT) { valid = 0; break; }
        read_data[0] = led[led_position].r;
        read_data[1] = led[led_position].g;
        read_data[2] = led[led_position].b;
        read_length = 3;
        break;
    case 0x0d: value = bit_is_set(PINC, PC6) ? 0xff : 0; break;
    case 0x0e: value = bit_is_set(PIND, PD7) ? 0xff : 0; break;
    case 0x0f: value = bit_is_set(PINB, PB6) ? 0xff : 0; break;
    case 0x10: value = bit_is_set(PINC, PC7) ? 0xff : 0; break;
    case 0x11: value = bit_is_set(PINE, PE2) ? 0 : 0xff; break;
    case 0x12: value = bit_is_set(PINB, PB5) ? 0xff : 0; break;
    case 0x13: value = fanlevel; break;
    case 0x14: case 0x15: case 0x16:
        if (led_position >= LED_COUNT) { valid = 0; break; }
        if (command == 0x14) value = led[led_position].r;
        if (command == 0x15) value = led[led_position].g;
        if (command == 0x16) value = led[led_position].b;
        break;
    case 0x17:
        value = (current_status & CURRENT_RMS_VALID) ? a7avg : CURRENT_RMS_INVALID;
        read_length = 2;
        break;
    case 0x25: value = current_status; break;
    case 0x18: value = display; break;
    case 0x19: value = display_pixels; break;
    case 0x1a: value = lcd_vgh; break;
    case 0x1b: value = lcd_vgl; break;
    case 0x1c: value = lcd_vcom; break;
    case 0x26: value = reset_cause; break;
    case 0x20: value = watchdog; break;
    case 0x21: value = led_position; break;
    case 0x22: value = LED_COUNT; break;
    case 0x23: value = heater_control_enabled; break;
    case 0x24: value = fan_state.fault; break;
    case 0x7e: value = crc_active; break;
    case 0x7f: value = FW_VERSION; break;
    default: valid = 0; value = 0xff; break;
    }
    if (read_length != 3) {
        read_data[0] = value;
        read_data[1] = value >> 8;
    }
    read_crc = _crc8_ccitt_update(0, command);
    for (uint8_t i = 0; i < read_length; i++)
        read_crc = _crc8_ccitt_update(read_crc, read_data[i]);
    if (!valid) read_crc ^= 0xff;
}

ISR(TWI_vect)
{
    switch (TW_STATUS) {
    case TW_SR_SLA_ACK:
        buffer_address = 0xff;
        write_accepted = 0;
        dfu_ack_sent = 0;
        break;
    case TW_SR_DATA_ACK:
        if (buffer_address == 0xff) {
            commandbyte = TWDR;
            crc = _crc8_ccitt_update(0, commandbyte);
            write_crc_mode = crc_active;
            write_accepted = 0;
            buffer_address = 0;
            i2cerror = 0;
            if (commandbyte < 0x80) prepare_read(commandbyte);
        } else if (buffer_address == 0) {
            twdrbuffer = TWDR;
            crc = _crc8_ccitt_update(crc, twdrbuffer);
            /* Keep the existing two-byte CRC bootstrap used by i2cset/probe. */
            if (!write_crc_mode || commandbyte == 0xfe)
                write_accepted = apply_write(commandbyte, twdrbuffer);
            buffer_address = 1;
        } else if (buffer_address == 1) {
            if (write_crc_mode && commandbyte != 0xfe)
                write_accepted = TWDR == crc && apply_write(commandbyte, twdrbuffer);
            buffer_address = 2;
        } else {
            /* Saturate: an overlong write must not wrap into a new command. */
            write_accepted = 0;
        }
        break;
    case TW_ST_SLA_ACK:
    case TW_ST_DATA_ACK:
        if (commandbyte >= 0x80) {
            /* A rejected write must never echo the expected success checksum. */
            TWDR = write_accepted ? crc : (uint8_t)(crc ^ 0xff);
            dfu_ack_sent = commandbyte == 0xfd && write_accepted;
        } else if (read_position < read_length) {
            TWDR = read_data[read_position++];
        } else if (read_position == read_length) {
            TWDR = read_crc;
            read_position++;
        } else {
            TWDR = 0xff;
        }
        break;
    case TW_ST_DATA_NACK:
        if (dfu_ack_sent && write_accepted) jumptobootloader = 1;
        dfu_ack_sent = 0;
        break;
    case TW_BUS_ERROR:
        write_accepted = 0;
        dfu_ack_sent = 0;
        TWCR = _BV(TWSTO) | _BV(TWIE) | _BV(TWINT) | _BV(TWEA) | _BV(TWEN);
        return;
    default:
        break;
    }
    TWCR = _BV(TWIE) | _BV(TWINT) | _BV(TWEA) | _BV(TWEN);
}


void setup(void)
{
        UDCON = 1;
        USBCON = (1<<FRZCLK); 
	DDRF = 0b00000000;
	DDRD = 0b10111011;
	PORTD= 0b00000000;
	DDRE = 0b00000000;
	DDRE |= (1<<2);				 // be carefull with hwb, check if its connected to GND via 10k (prototypes!)
	DDRB = 0b11100110;
	DDRC = 0b11000000;
	OCR0A = 0;					 //    start value for FAN  0 / 255  (-> p-channel so inverted)       0x00 is ON  0xFF is OFF
	TCCR0B  =  0b00000001;
	TCCR0A  =  0b10000011;		 // 8bit  62khz
	TIMSK0 |= (1 << TOIE0);		 // init interrupt for timer0 overflow
	clock_prescale_set(clock_div_1);
	 _delay_ms(100);
	I2C_init(I2C_ADDR);
	PCICR |= _BV(PCIE0);		 // enable pin change interrupt for PB0 (rpm)
	PCMSK0 |= (1 << PCINT4);
	sei();

	led[0].r = 255;
	led[0].g = 255;
	led[0].b = 255;

	led[1].r = 255;
	led[1].g = 255;
	led[1].b = 255;

	send_leds();

	setup_lcd();

	init_backlight();

	led[0].r = 0;
	led[0].g = 0;
	led[0].b = 0;

	led[1].r = 0;
	led[1].g = 0;
	led[1].b = 0;

	send_leds();

	OCR0A = 210;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { isrtimer = 0; fanspin = 0; }
	wdt_enable(WDTO_8S);
	lcd_ready = 1;

}


/* Keep ADC completion interrupts out of the backlight pulse protocol.
 * Only main starts acquisition, so inactive remains stable throughout this
 * helper. Pending ramps finish between windows before current_start succeeds.
 */
static void service_backlight(void)
{
    if (current_active) return;
    if (displaychange) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { displaychange = 0; }
        init_backlight();
    }
    if (newbllevel != bllevel && newbllevel < 32) {
        if (newbllevel < bllevel) bllevel--;
        else bllevel++;
        write_backlight(0b01011000);
        write_backlight(0b00011111 & bllevel);
    }
}

int main(void)
{
	uint8_t adcselect = 0;
	setup();

	while(1)
	{

		if (jumptobootloader > 0)
		{
			TWCR =   (1<<TWSTO)|(1<<TWIE) | (1<<TWINT) | (1<<TWEA) | (0<<TWEN);
			cli();
			wdt_disable();
			UDCON = 1;
			USBCON = (1<<FRZCLK);  // disable USB
			UCSR1B = 0;
			_delay_ms(50);
    			EIMSK = 0; PCICR = 0; SPCR = 0; ACSR = 0; EECR = 0; ADCSRA = 0;
			TCCR1B = 0; /* Stop the RMS sampling timer before entering DFU. */
    			TIMSK0 = 0; TIMSK1 = 0; TIMSK3 = 0; TIMSK4 = 0; UCSR1B = 0; TWCR = 0;
    			DDRB = 0; DDRC = 0; DDRD = 0; DDRE = 0; DDRF = 0; TWCR = 0;
    			PORTB = 0; PORTC = 0; PORTD = 0; PORTE = 0; PORTF = 0;
    			asm volatile("jmp 0x7000");


		}

		if (watchdog == 0x01)
		{

			if (SCL_LINE)
			{
				if (watchi2c < UINT16_MAX) watchi2c++;
			}
			else
			{
				watchi2c = 0;led[0].r=0; led[0].g=0;led[0].b=0; send_leds();
			}

			if (watchi2c > 10000) {led[0].r=255; led[0].g=255;led[0].b=0; send_leds();}
		}

		if (!SDA_LINE) {i2cerror++;}

		if (i2cerror > 200)
		{
			TWCR =   (1<<TWSTO)|(1<<TWIE) | (1<<TWINT) | (1<<TWEA) | (0<<TWEN);
			I2C_init(I2C_ADDR);
			i2cerror = 0;
			sei();
		}

		wdt_reset();
		update_fan();
        service_lcd_power();
        service_backlight();
        if (changeled) send_leds();

        if (current_poll()) {
            /* Keep the established main-loop pacing while ADC ISR samples;
             * loop-count watchdog/recovery and backlight ramps depend on it.
             */
            _delay_ms(2);
            continue;
        }
        switch (adcselect) {
        case 0: publish_sample(&a0, read_analog(7)); break;
        case 1: publish_sample(&a1, read_analog(6)); break;
        case 2: publish_sample(&a2, read_analog(5)); break;
        case 3: publish_sample(&a3, read_analog(4)); break;
        case 4: publish_sample(&a4, read_analog(1)); break;
        case 5: publish_sample(&a5, read_analog(0)); break;
        case 6: publish_sample(&vcc, readVcc()); break;
        case 7: publish_sample(&freeram, freeRam()); break;
        case 8: publish_sample(&temp, GetTemp()); break;
        case 9:
            if (!current_start()) {
                /* Complete a pending brightness ramp at normal loop speed,
                 * instead of allowing only one step per 200 ms window.
                 */
                _delay_ms(2);
                continue;
            }
            break;
        }
        adcselect = adcselect == 9 ? 0 : adcselect + 1;

	}
}
