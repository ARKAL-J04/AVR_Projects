#include <mega32.h>
#include <delay.h>
#include <stdio.h>

// Software UART & RS485 Direction Pins
#define RS485_TX    PORTB.0
#define RS485_RX    PINB.1
#define RS485_DIR   PORTB.2   // 1 = Transmit, 0 = Receive

// Function prototypes
void init(void);
void term_putc(char c);
void term_puts(char *s);
void term_putsf(flash char *s);
void read_terminal_line(char *buf, unsigned char max_len);
unsigned char cmd_match(char *s1, flash char *s2);

unsigned int modbus_crc16(unsigned char *buf, unsigned char len);
void soft_uart_tx(unsigned char data);
unsigned char soft_uart_rx(unsigned char *byte_out, unsigned int timeout_ms);
void rs485_send_frame(unsigned char *buf, unsigned char len);
unsigned char rs485_recv_frame(unsigned char *buf, unsigned char expected_len);

unsigned char modbus_set_relay(unsigned char slave_id, unsigned int coil_addr, unsigned char state);
unsigned char modbus_read_temp(unsigned char slave_id, unsigned int *temp_out);

// Global variables
char cmd_buf[32];
char out_str[32];
unsigned char selected_node = 0;

void main(void)
{
    unsigned int temp_val;

    init();
    RS485_DIR = 0;
    RS485_TX = 1;

    while (1)
    {
        term_putsf("Command: ");
        read_terminal_line(cmd_buf, sizeof(cmd_buf));

        if (cmd_match(cmd_buf, "Node 1") || cmd_match(cmd_buf, "Node1"))
        {
            selected_node = 1;
            term_putsf("Node 1 Selected\r\n");
        }
        else if (cmd_match(cmd_buf, "Node 2") || cmd_match(cmd_buf, "Node2"))
        {
            selected_node = 2;
            term_putsf("Node 2 Selected\r\n");
        }
        else if (cmd_match(cmd_buf, "Relay-1 ON"))
        {
            if (selected_node == 0)
                term_putsf("Select a Node first!\r\n");
            else if (modbus_set_relay(selected_node, 0x0000, 1))
                term_putsf("Relay-1 is ON\r\n");
            else
                term_putsf("Error: No Response\r\n");
        }
        else if (cmd_match(cmd_buf, "Relay-1 OFF"))
        {
            if (selected_node == 0)
                term_putsf("Select a Node first!\r\n");
            else if (modbus_set_relay(selected_node, 0x0000, 0))
                term_putsf("Relay-1 is OFF\r\n");
            else
                term_putsf("Error: No Response\r\n");
        }
        else if (cmd_match(cmd_buf, "Relay-2 ON"))
        {
            if (selected_node == 0)
                term_putsf("Select a Node first!\r\n");
            else if (modbus_set_relay(selected_node, 0x0001, 1))
                term_putsf("Relay-2 is ON\r\n");
            else
                term_putsf("Error: No Response\r\n");
        }
        else if (cmd_match(cmd_buf, "Relay-2 OFF"))
        {
            if (selected_node == 0)
                term_putsf("Select a Node first!\r\n");
            else if (modbus_set_relay(selected_node, 0x0001, 0))
                term_putsf("Relay-2 is OFF\r\n");
            else
                term_putsf("Error: No Response\r\n");
        }
        else if (cmd_match(cmd_buf, "Temp?") || cmd_match(cmd_buf, "Temp"))
        {
            if (selected_node == 0)
                term_putsf("Select a Node first!\r\n");
            else if (modbus_read_temp(selected_node, &temp_val))
            {
                sprintf(out_str, "Temp : %u C\r\n", temp_val);
                term_puts(out_str);
            }
            else
                term_putsf("Error: No Response\r\n");
        }
        else if (cmd_buf[0] != '\0')
        {
            term_putsf("Invalid Command\r\n");
        }
    }
}

// ---------- Terminal (Hardware UART) Functions ----------

void term_putc(char c)
{
    while ((UCSRA & (1<<UDRE)) == 0);
    UDR = c;
}

void term_puts(char *s)
{
    while (*s) term_putc(*s++);
}

void term_putsf(flash char *s)
{
    while (*s) term_putc(*s++);
}

void read_terminal_line(char *buf, unsigned char max_len)
{
    unsigned char idx = 0;
    char c;

    while (1)
    {
        while ((UCSRA & (1<<RXC)) == 0);
        c = UDR;

        if (c == '\r' || c == '\n')
        {
            if (idx == 0 && c == '\n') continue; // ignore leftover LF after CR
            buf[idx] = '\0';
            term_putsf("\r\n");
            break;
        }
        else if (c == 0x08 || c == 0x7F) // Backspace
        {
            if (idx > 0)
            {
                idx--;
                term_putsf("\b \b");
            }
        }
        else if (idx < (max_len - 1))
        {
            buf[idx++] = c;
            term_putc(c); // Echo to Virtual Terminal
        }
    }
}

unsigned char to_upper(unsigned char c)
{
    if (c >= 'a' && c <= 'z') return (c - 32);
    return c;
}

unsigned char cmd_match(char *s1, flash char *s2)
{
    while (*s1 && *s2)
    {
        if (to_upper(*s1) != to_upper(*s2)) return 0;
        s1++;
        s2++;
    }
    return (*s1 == '\0' && *s2 == '\0');
}

// ---------- Software UART (9600 bps @ 8 MHz) & Modbus RTU ----------

unsigned int modbus_crc16(unsigned char *buf, unsigned char len)
{
    unsigned int crc = 0xFFFF;
    unsigned char pos, i;

    for (pos = 0; pos < len; pos++)
    {
        crc ^= (unsigned int)buf[pos];
        for (i = 0; i < 8; i++)
        {
            if (crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void soft_uart_tx(unsigned char data)
{
    unsigned char i;

    // Start bit
    RS485_TX = 0;
    delay_us(104);

    // 8 Data bits (LSB first)
    for (i = 0; i < 8; i++)
    {
        if (data & 0x01) RS485_TX = 1;
        else RS485_TX = 0;
        data >>= 1;
        delay_us(102);
    }

    // Stop bit
    RS485_TX = 1;
    delay_us(104);
}

unsigned char soft_uart_rx(unsigned char *byte_out, unsigned int timeout_ms)
{
    unsigned int ms, u;
    unsigned char i, val = 0, got_start = 0;

    // Wait for Start Bit (falling edge -> 0)
    for (ms = 0; ms < timeout_ms && !got_start; ms++)
    {
        for (u = 0; u < 250; u++)
        {
            if (RS485_RX == 0)
            {
                got_start = 1;
                break;
            }
            delay_us(3);
        }
    }
    if (!got_start) return 0;

    // Sample in the middle of Bit 0 (1.5 bit times)
    delay_us(152);
    for (i = 0; i < 8; i++)
    {
        val >>= 1;
        if (RS485_RX) val |= 0x80;
        if (i < 7) delay_us(102);
    }

    // Wait into Stop Bit without overshooting next Start Bit
    delay_us(80);
    *byte_out = val;
    return 1;
}

void rs485_send_frame(unsigned char *buf, unsigned char len)
{
    unsigned char i;

    RS485_TX = 1;
    RS485_DIR = 1;
    delay_us(50);

    for (i = 0; i < len; i++)
    {
        soft_uart_tx(buf[i]);
    }

    delay_us(50);
    RS485_DIR = 0;
}

unsigned char rs485_recv_frame(unsigned char *buf, unsigned char expected_len)
{
    unsigned char i;

    // First byte timeout: 250ms, subsequent bytes: 25ms
    if (!soft_uart_rx(&buf[0], 250)) return 0;
    for (i = 1; i < expected_len; i++)
    {
        if (!soft_uart_rx(&buf[i], 25)) return 0;
    }
    return 1;
}

unsigned char modbus_set_relay(unsigned char slave_id, unsigned int coil_addr, unsigned char state)
{
    unsigned char tx[8], rx[8];
    unsigned int crc, rx_crc;

    tx[0] = slave_id;
    tx[1] = 0x05; // Write Single Coil
    tx[2] = (unsigned char)(coil_addr >> 8);
    tx[3] = (unsigned char)(coil_addr & 0xFF);
    tx[4] = state ? 0xFF : 0x00;
    tx[5] = 0x00;
    crc = modbus_crc16(tx, 6);
    tx[6] = (unsigned char)(crc & 0xFF);
    tx[7] = (unsigned char)(crc >> 8);

    rs485_send_frame(tx, 8);
    if (!rs485_recv_frame(rx, 8)) return 0;

    rx_crc = (unsigned int)rx[6] | ((unsigned int)rx[7] << 8);
    if (rx[0] != slave_id || rx[1] != 0x05 || rx_crc != modbus_crc16(rx, 6))
        return 0;

    return 1;
}

unsigned char modbus_read_temp(unsigned char slave_id, unsigned int *temp_out)
{
    unsigned char tx[8], rx[7];
    unsigned int crc, rx_crc;

    tx[0] = slave_id;
    tx[1] = 0x04; // Read Input Registers
    tx[2] = 0x00;
    tx[3] = 0x00; // Start Address = 0
    tx[4] = 0x00;
    tx[5] = 0x01; // Quantity = 1 Register
    crc = modbus_crc16(tx, 6);
    tx[6] = (unsigned char)(crc & 0xFF);
    tx[7] = (unsigned char)(crc >> 8);

    rs485_send_frame(tx, 8);
    if (!rs485_recv_frame(rx, 7)) return 0;

    rx_crc = (unsigned int)rx[5] | ((unsigned int)rx[6] << 8);
    if (rx[0] != slave_id || rx[1] != 0x04 || rx[2] != 0x02 || rx_crc != modbus_crc16(rx, 5))
        return 0;

    *temp_out = ((unsigned int)rx[3] << 8) | (unsigned int)rx[4];
    return 1;
}

// ---------- CVAVR Wizard Initialization ----------

void init(void)
{
// Input/Output Ports initialization
// Port A initialization
DDRA=(0<<DDA7) | (0<<DDA6) | (0<<DDA5) | (0<<DDA4) | (0<<DDA3) | (0<<DDA2) | (0<<DDA1) | (0<<DDA0);
PORTA=(0<<PORTA7) | (0<<PORTA6) | (0<<PORTA5) | (0<<PORTA4) | (0<<PORTA3) | (0<<PORTA2) | (0<<PORTA1) | (0<<PORTA0);

// Port B initialization
// PB0=Out (RS485_TX), PB1=In (RS485_RX Pull-up), PB2=Out (RS485_DIR)
DDRB=(0<<DDB7) | (0<<DDB6) | (0<<DDB5) | (0<<DDB4) | (0<<DDB3) | (1<<DDB2) | (0<<DDB1) | (1<<DDB0);
PORTB=(0<<PORTB7) | (0<<PORTB6) | (0<<PORTB5) | (0<<PORTB4) | (0<<PORTB3) | (0<<PORTB2) | (1<<PORTB1) | (1<<PORTB0);

// Port C initialization
DDRC=(0<<DDC7) | (0<<DDC6) | (0<<DDC5) | (0<<DDC4) | (0<<DDC3) | (0<<DDC2) | (0<<DDC1) | (0<<DDC0);
PORTC=(0<<PORTC7) | (0<<PORTC6) | (0<<PORTC5) | (0<<PORTC4) | (0<<PORTC3) | (0<<PORTC2) | (0<<PORTC1) | (0<<PORTC0);

// Port D initialization
// PD0=In (RXD), PD1=Out (TXD)
DDRD=(0<<DDD7) | (0<<DDD6) | (0<<DDD5) | (0<<DDD4) | (0<<DDD3) | (0<<DDD2) | (1<<DDD1) | (0<<DDD0);
PORTD=(0<<PORTD7) | (0<<PORTD6) | (0<<PORTD5) | (0<<PORTD4) | (0<<PORTD3) | (0<<PORTD2) | (0<<PORTD1) | (0<<PORTD0);

// Timer/Counter 0, 1, 2 Stopped
TCCR0=0x00;
TCCR1A=0x00;
TCCR1B=0x00;
TCCR2=0x00;
TIMSK=0x00;

// External Interrupt(s) Off
MCUCR=0x00;
MCUCSR=0x00;

// USART initialization
// Communication Parameters: 8 Data, 1 Stop, No Parity
// USART Receiver: On, USART Transmitter: On
// USART Mode: Asynchronous, Baud Rate: 9600 (@ 8.000000 MHz)
UCSRA=(0<<RXC) | (0<<TXC) | (0<<UDRE) | (0<<FE) | (0<<DOR) | (0<<UPE) | (0<<U2X) | (0<<MPCM);
UCSRB=(0<<RXCIE) | (0<<TXCIE) | (0<<UDRIE) | (1<<RXEN) | (1<<TXEN) | (0<<UCSZ2) | (0<<RXB8) | (0<<TXB8);
UCSRC=(1<<URSEL) | (0<<UMSEL) | (0<<UPM1) | (0<<UPM0) | (0<<USBS) | (1<<UCSZ1) | (1<<UCSZ0) | (0<<UCPOL);
UBRRH=0x00;
UBRRL=0x33;

// Analog Comparator Off
ACSR=(1<<ACD) | (0<<ACBG) | (0<<ACO) | (0<<ACI) | (0<<ACIE) | (0<<ACIC) | (0<<ACIS1) | (0<<ACIS0);
SFIOR=(0<<ACME);

// ADC, SPI, TWI Disabled
ADCSRA=0x00;
SPCR=0x00;
TWCR=0x00;
}