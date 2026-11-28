#include <mega8.h>
#include <delay.h>

// Change to 1 for Node 1, and 2 for Node 2
#define SLAVE_ID    2

#define RELAY1      PORTB.0
#define RELAY2      PORTB.1
#define RS485_DIR   PORTD.2   // 1 = Transmit, 0 = Receive

#define ADC_VREF_TYPE ((1<<REFS1) | (1<<REFS0)) // Internal 2.56V Vref

void init(void);
unsigned int read_adc(unsigned char adc_input);
unsigned int modbus_crc16(unsigned char *buf, unsigned char len);
void rs485_send(unsigned char *buf, unsigned char len);
void process_modbus_frame(void);

volatile unsigned char rx_buf[16];
volatile unsigned char rx_len = 0;
volatile unsigned char rx_ready = 0;

// USART Receiver Interrupt: collect incoming Modbus bytes
interrupt [USART_RXC] void usart_rx_isr(void)
{
    unsigned char data = UDR;

    if (!rx_ready && rx_len < sizeof(rx_buf))
    {
        rx_buf[rx_len++] = data;
    }

    // Reset 4ms silence timer (8MHz / 256 = 31.25kHz -> 125 ticks = 4ms)
    TCNT0 = 131;
    TCCR0 = (1<<CS02) | (0<<CS01) | (0<<CS00);
}

// Timer0 Overflow Interrupt: 4ms silent interval -> Frame Complete
interrupt [TIM0_OVF] void timer0_ovf_isr(void)
{
    TCCR0 = 0x00; // Stop Timer0
    if (rx_len > 0)
    {
        rx_ready = 1;
    }
}

void main(void)
{
    init();
    RS485_DIR = 0;
    RELAY1 = 0;
    RELAY2 = 0;

    #asm("sei")

    while (1)
    {
        if (rx_ready)
        {
            process_modbus_frame();

            #asm("cli")
            rx_len = 0;
            rx_ready = 0;
            #asm("sei")
        }
    }
}

void process_modbus_frame(void)
{
    unsigned char len = rx_len;
    unsigned char tx[8];
    unsigned int calc_crc, recv_crc, addr, val, adc_val, temp_c;
    unsigned char i;

    if (len < 8) return;
    if (rx_buf[0] != SLAVE_ID) return;

    // Verify CRC-16
    calc_crc = modbus_crc16((unsigned char *)rx_buf, len - 2);
    recv_crc = (unsigned int)rx_buf[len - 2] | ((unsigned int)rx_buf[len - 1] << 8);
    if (calc_crc != recv_crc) return;

    // Function 0x05: Write Single Coil (Relays)
    if (rx_buf[1] == 0x05)
    {
        addr = ((unsigned int)rx_buf[2] << 8) | rx_buf[3];
        val  = ((unsigned int)rx_buf[4] << 8) | rx_buf[5];

        if (addr == 0x0000)
            RELAY1 = (val == 0xFF00) ? 1 : 0;
        else if (addr == 0x0001)
            RELAY2 = (val == 0xFF00) ? 1 : 0;
        else
            return;

        // Echo exact 8-byte frame as Modbus RTU response
        for (i = 0; i < 8; i++) tx[i] = rx_buf[i];
        delay_ms(4);
        rs485_send(tx, 8);
    }
    // Function 0x04: Read Input Registers (LM35 Temperature)
    else if (rx_buf[1] == 0x04)
    {
        addr = ((unsigned int)rx_buf[2] << 8) | rx_buf[3];
        if (addr != 0x0000) return;

        adc_val = read_adc(0);
        temp_c = (adc_val + 2) / 4; // 2.56V ref / 1024 = 2.5mV/step -> /10mV = /4

        tx[0] = SLAVE_ID;
        tx[1] = 0x04;
        tx[2] = 0x02; // Byte count
        tx[3] = (unsigned char)(temp_c >> 8);
        tx[4] = (unsigned char)(temp_c & 0xFF);
        calc_crc = modbus_crc16(tx, 5);
        tx[5] = (unsigned char)(calc_crc & 0xFF);
        tx[6] = (unsigned char)(calc_crc >> 8);

        delay_ms(4);
        rs485_send(tx, 7);
    }
}

void rs485_send(unsigned char *buf, unsigned char len)
{
    unsigned char i;

    // Disable RX while transmitting to avoid echo
    UCSRB &= ~(1<<RXEN);
    RS485_DIR = 1;
    delay_us(50);

    for (i = 0; i < len; i++)
    {
        while ((UCSRA & (1<<UDRE)) == 0);
        UCSRA |= (1<<TXC); // Clear TX Complete flag
        UDR = buf[i];
    }

    // Wait until the LAST bit leaves the shift register
    while ((UCSRA & (1<<TXC)) == 0);
    delay_us(50);

    RS485_DIR = 0;
    UCSRB |= (1<<RXEN);
}

unsigned int read_adc(unsigned char adc_input)
{
    ADMUX = adc_input | ADC_VREF_TYPE;
    delay_us(10);
    ADCSRA |= (1<<ADSC);
    while ((ADCSRA & (1<<ADIF)) == 0);
    ADCSRA |= (1<<ADIF);
    return ADCW;
}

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

// ---------- CVAVR Wizard Initialization ----------

void init(void)
{
// Port B initialization
// PB0=Out (RELAY1), PB1=Out (RELAY2)
DDRB=(0<<DDB7) | (0<<DDB6) | (0<<DDB5) | (0<<DDB4) | (0<<DDB3) | (0<<DDB2) | (1<<DDB1) | (1<<DDB0);
PORTB=(0<<PORTB7) | (0<<PORTB6) | (0<<PORTB5) | (0<<PORTB4) | (0<<PORTB3) | (0<<PORTB2) | (0<<PORTB1) | (0<<PORTB0);

// Port C initialization
// PC0=In (ADC0 - LM35)
DDRC=(0<<DDC6) | (0<<DDC5) | (0<<DDC4) | (0<<DDC3) | (0<<DDC2) | (0<<DDC1) | (0<<DDC0);
PORTC=(0<<PORTC6) | (0<<PORTC5) | (0<<PORTC4) | (0<<PORTC3) | (0<<PORTC2) | (0<<PORTC1) | (0<<PORTC0);

// Port D initialization
// PD0=In (RXD), PD1=Out (TXD), PD2=Out (RS485_DIR)
DDRD=(0<<DDD7) | (0<<DDD6) | (0<<DDD5) | (0<<DDD4) | (0<<DDD3) | (1<<DDD2) | (1<<DDD1) | (0<<DDD0);
PORTD=(0<<PORTD7) | (0<<PORTD6) | (0<<PORTD5) | (0<<PORTD4) | (0<<PORTD3) | (0<<PORTD2) | (0<<PORTD1) | (0<<PORTD0);

// Timer/Counter 0 initialization (Stopped initially; started inside RX ISR)
TCCR0=(0<<CS02) | (0<<CS01) | (0<<CS00);
TCNT0=0x00;

// Timer(s)/Counter(s) Interrupt(s) initialization
TIMSK=(0<<OCIE2) | (0<<TOIE2) | (0<<TICIE1) | (0<<OCIE1A) | (0<<OCIE1B) | (0<<TOIE1) | (1<<TOIE0);

// USART initialization
// 8 Data, 1 Stop, No Parity, RX Interrupt: On, Baud Rate: 9600 (@ 8.000000 MHz)
UCSRA=(0<<RXC) | (0<<TXC) | (0<<UDRE) | (0<<FE) | (0<<DOR) | (0<<UPE) | (0<<U2X) | (0<<MPCM);
UCSRB=(1<<RXCIE) | (0<<TXCIE) | (0<<UDRIE) | (1<<RXEN) | (1<<TXEN) | (0<<UCSZ2) | (0<<RXB8) | (0<<TXB8);
UCSRC=(1<<URSEL) | (0<<UMSEL) | (0<<UPM1) | (0<<UPM0) | (0<<USBS) | (1<<UCSZ1) | (1<<UCSZ0) | (0<<UCPOL);
UBRRH=0x00;
UBRRL=0x33;

// Analog Comparator Off
ACSR=(1<<ACD) | (0<<ACBG) | (0<<ACO) | (0<<ACI) | (0<<ACIE) | (0<<ACIC) | (0<<ACIS1) | (0<<ACIS0);

// ADC initialization
// ADC Clock frequency: 125.000 kHz, Voltage Reference: Int. 2.56V
ADMUX=ADC_VREF_TYPE;
ADCSRA=(1<<ADEN) | (0<<ADSC) | (0<<ADFR) | (0<<ADIF) | (0<<ADIE) | (1<<ADPS2) | (1<<ADPS1) | (0<<ADPS0);
SFIOR=0x00;

// SPI & TWI Disabled
SPCR=0x00;
TWCR=0x00;
}