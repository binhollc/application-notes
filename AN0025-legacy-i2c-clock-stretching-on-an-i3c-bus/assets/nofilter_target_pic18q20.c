/*
 * AN0025 "I2C target without spike filter" experiment: the PIC18F16Q20 I3C1 module run as a legacy
 * I2C target at a static address (it never takes part in DAA: HJCAP = 1, no Hot-Join request).
 * The I2C1 module's 50 ns filter is not documented as switchable; the I3C module's is (FLTEN).
 * Build with -DFILTER=1 for the control (filter on), default FILTER=0 (filter off).
 *
 * Bus: I3C1 on RC0 = SCL, RC1 = SDA (fixed pads). Static address 0x2A.
 * A read at 0x2A returns 8 bytes, little-endian counters since boot or last clear:
 *   [0..1] SADRIF (static-address matches)   [2..3] SCIF (STARTs)
 *   [4..5] RSCIF (repeated STARTs)            [6..7] BUSEIF|RXOIF (bus errors / overruns)
 * The read that delivers the counters is itself counted. Any write to 0x2A clears them.
 * Flags are polled, so counts are lower bounds when events come closer than one loop pass.
 * UART1 TX on RC4 (nEDBG CDC, 115200 8N1) prints the counters every second.
 *
 * SPDX-License-Identifier: MIT
 */
#include <xc.h>
#include <stdint.h>

#pragma config FEXTOSC = OFF, RSTOSC = HFINTOSC_64MHZ, WDTE = OFF, MCLRE = EXTMCLR, LVP = ON
#pragma config XINST = OFF, PPS1WAY = OFF

#ifndef FILTER
#define FILTER 0
#endif
#ifndef BERRDET
#define BERRDET 0	/* I3C1CON1 bit 3 (DFP 1.25.433); errata 1.2.21 needs it at 1 */
#endif
#define _XTAL_FREQ 64000000UL
#define TARGET_ADDR 0x2Au

static uint16_t n_sadr, n_start, n_rstart, n_err;

static void uart_init(void)
{
	TRISCbits.TRISC4 = 0;
	RC4PPS = 0x13;
	U1BRG = 138;
	U1CON0 = 0x00;
	U1CON0bits.BRGS = 1;
	U1CON0bits.TXEN = 1;
	U1CON1bits.ON = 1;
}
static void uart_putc(char c) { while (U1FIFObits.TXBF) { } U1TXB = (uint8_t)c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_u16(uint16_t v)
{
	char b[6]; int8_t i = 5; b[5] = 0;
	do { b[--i] = (char)('0' + v % 10); v /= 10; } while (v && i);
	uart_puts(&b[i]);
}

static void uart_hex(uint8_t v) { const char *h = "0123456789ABCDEF"; uart_putc(h[v >> 4]); uart_putc(h[v & 15]); }

static void i3c_init(void)
{
	RC0FEATbits.I3CBUF = 0b001;	/* I2C buffer: FLTEN works only with non-I3C buffers */
	RC1FEATbits.I3CBUF = 0b001;
	I3C1CLK = 0x01;			/* FOSC = 64 MHz */
	I3C1I2CCONbits.FLTEN = FILTER;
	I3C1I2CCONbits.SDAHT = 0b00;
	I3C1SADR = TARGET_ADDR;
	if (BERRDET) I3C1CON1 |= 0x08;
	I3C1FEATbits.HJCAP = 1;		/* NACK ENTDAA: stay an I2C target */
	I3C1CON0bits.EN = 1;
}

/* A read is ACKed only with data already in TXB, so byte 0 (n_sadr low) is kept preloaded:
 * it is the value from before this read's own match. The other 7 follow on demand. */
static uint8_t tx[8], tx_i;
static void snapshot(void)
{
	uint16_t v[4] = { n_sadr, n_start, n_rstart, n_err };
	for (uint8_t i = 0; i < 4; i++) { tx[2 * i] = (uint8_t)v[i]; tx[2 * i + 1] = (uint8_t)(v[i] >> 8); }
	I3C1CON0bits.CLRTXB = 1;
	I3C1TXB = tx[0];
	tx_i = 1;
}

void main(void)
{
	uart_init();
	i3c_init();
	uart_puts("\r\nboot nofilter-target FLTEN=");
	uart_putc((char)('0' + FILTER));
	uart_puts(" BERRDET="); uart_putc((char)('0' + BERRDET));
	uart_puts(" REV "); uart_hex(*(const __far uint8_t *)0x3FFFFD); uart_hex(*(const __far uint8_t *)0x3FFFFC);
	uart_puts("\r\n");
	uint32_t tick = 0;
	snapshot();

	for (;;) {
		uint8_t p = I3C1PIR0, e = I3C1ERRIR0;
		if (e) { uart_puts("E"); uart_hex(e); uart_puts(" B"); uart_hex(I3C1BSTAT); uart_puts(" S"); uart_hex(I3C1STAT0); uart_puts("\r\n"); }
		if (p) I3C1PIR0 = 0;
		if (e) I3C1ERRIR0 = 0;
		if (p & 0x80) n_start++;
		if (p & 0x20) n_rstart++;
		if (e & 0x24) n_err++;
		if (e & 0x04) {		/* bus error parks the module in HDR (OPMD=10) until an HDR Exit: restart it */
			I3C1CON0bits.EN = 0; I3C1CON0bits.RST = 1; while (I3C1CON0bits.RST) { }
			i3c_init(); snapshot();
		}
		if (p & 0x08) n_sadr++;
		if (I3C1STAT0bits.RNW == 0b01 && I3C1STAT0bits.TXBE && tx_i < 8) I3C1TXB = tx[tx_i++];
		if ((p & 0x40) || (I3C1STAT0bits.TXBE && I3C1STAT0bits.BFREE)) snapshot();	/* STOP or idle: rearm */
		if (I3C1STAT0bits.RXBF) {	/* any write clears */
			(void)I3C1RXB;
			n_sadr = n_start = n_rstart = n_err = 0;
		}
		if (++tick == 400000UL) {
			tick = 0;
			uart_puts("sadr "); uart_u16(n_sadr);
			uart_puts(" start "); uart_u16(n_start);
			uart_puts(" rstart "); uart_u16(n_rstart);
			uart_puts(" err "); uart_u16(n_err);
			uart_puts("\r\n");
		}
	}
}
