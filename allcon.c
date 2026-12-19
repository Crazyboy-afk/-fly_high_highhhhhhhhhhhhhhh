/* PIC18F4520 | CONTROLLER | 8 MHz | 9600 8N1 | PCA9685 CH0/1/14/15 */
#include <xc.h>
#include <pic18f4520.h>
#include <stdint.h>
#include <stdbool.h>

#pragma config OSC = INTIO67
#pragma config WDT = OFF
#pragma config PWRT = ON
#pragma config BOREN = ON
#pragma config PBADEN = OFF
#pragma config LVP = OFF
#pragma config MCLRE = ON
#pragma config FCMEN = OFF
#pragma config IESO = OFF

#define _XTAL_FREQ 8000000UL
#define BTN_UP PORTBbits.RB0
#define BTN_DOWN PORTBbits.RB1
#define BTN_STOP PORTBbits.RB2
#define CMD_UP 'U'
#define CMD_DOWN 'J'
#define CMD_STOP '0'
#define CMD_KEEP 'K'
#define DEBOUNCE_TICKS 20U
#define REPEAT_TICKS 200U
#define KEEP_TICKS 1000U
#define ADC_SAMPLE_TICKS 250U
#define ADC_REFRESH_TICKS 1000U
#define ADC_CHANGE_THRESHOLD 5U
#define ADC_ZERO_THRESHOLD 10U

// Shared between ISR and main. Single-byte flags are atomic on PIC18.
static volatile uint8_t pending_button = 0;
static volatile bool pending_stop = false;
static volatile bool pending_keep = false;
static volatile bool stop_active = false;
static volatile uint16_t keep_count = 0;
static volatile uint16_t adc_ticks = 0;
static volatile bool adc_due = false;
static bool adc_mode = false;
static volatile uint16_t adc_age = ADC_REFRESH_TICKS;
static bool adc_sent = false;
static uint16_t last_adc = 0;
static uint8_t tx_frame[13];
static uint8_t tx_pos=0, tx_len=0;
// CRC-8 (polynomial 0x07, initial value 0), over ASCII prefix + payload.
static uint8_t crc8(const uint8_t *p, uint8_t n) {
    uint8_t crc=0;
    while(n--) {
        crc ^= *p++;
        for(uint8_t i=0;i<8;i++)
            crc=(uint8_t)((crc<<1)^((crc&0x80U)?0x07U:0U));
    }
    return crc;
}
static uint8_t hex_digit(uint8_t n) {
    return (uint8_t)(n<10U ? ('0'+(int)n) : ('A'+(int)n-10));
}
// Manual commands are single ASCII characters followed by CR LF.
static void Command_Frame(uint8_t key) {
    tx_frame[0]=key; tx_frame[1]='\r'; tx_frame[2]='\n';
    tx_len=3; tx_pos=0;
}
static void cancel_frame(void) { tx_pos=tx_len=0; }

// AN0, VDD/VSS references, right justified, 8 TAD, Fosc/32.
static void ADC_Initialize(void) {
    TRISAbits.TRISA0 = 1;
    ADCON1 = 0x0E;
    ADCON2 = 0xA2;
    ADCON0 = 0x01;
}
static uint16_t ADC_Read(void) {
    ADCON0 |= 0x02;
    while (ADCON0 & 0x02) {}
    return ((uint16_t)ADRESH << 8) | ADRESL;
}
static uint16_t ADC_Average(void) {
    uint16_t total=0;
    for(uint8_t i=0;i<8;i++) total += ADC_Read();
    return (total+4U)/8U;
}
static bool ADC_Should_Send(uint16_t raw, uint16_t age) {
    uint16_t diff=raw>last_adc ? raw-last_adc : last_adc-raw;
    return !adc_sent || diff>ADC_CHANGE_THRESHOLD || age>=ADC_REFRESH_TICKS ||
        ((raw<=ADC_ZERO_THRESHOLD)!=(last_adc<=ADC_ZERO_THRESHOLD));
}
// ADC:dddd*HH followed by CR LF. CRC covers the eight ASCII payload bytes.
static void ADC_Frame(uint16_t raw) {
    tx_frame[0]='A'; tx_frame[1]='D'; tx_frame[2]='C'; tx_frame[3]=':';
    tx_frame[4]='0'+raw/1000U;
    tx_frame[5]='0'+(raw/100U)%10U;
    tx_frame[6]='0'+(raw/10U)%10U;
    tx_frame[7]='0'+raw%10U;
    uint8_t crc=crc8(tx_frame,8);
    tx_frame[8]='*'; tx_frame[9]=hex_digit(crc>>4);
    tx_frame[10]=hex_digit(crc&15U);
    tx_frame[11]='\r'; tx_frame[12]='\n';
    tx_pos=0; tx_len=13;
    last_adc=raw; adc_sent=true;
}

// Used only by the ISR after initialization.
static bool button_active = true;
static uint8_t previous_button = 0;
static uint8_t stable_button = 0;
static uint8_t debounce_count = 0;
static uint16_t repeat_count = 0;

static uint8_t Read_Button(void)
{
    uint8_t pins = PORTB;
    if (!(pins & 0x04U) || !(pins & 0x03U)) return CMD_STOP;
    if (!(pins & 0x01U)) return CMD_UP;
    if (!(pins & 0x02U)) return CMD_DOWN;
    return 0;
}

static void SYSTEM_Initialize(void)
{
    INTCON = 0;
    INTCON3 = 0;
    RCONbits.IPEN = 0;
    OSCTUNEbits.PLLEN = 0;
    OSCCONbits.IRCF = 7;
    OSCCONbits.SCS = 2;
    while (!OSCCONbits.IOFS) {}
    ADCON1 = 0x0F;
    CMCON = 0x07;
    TRISB |= 0x07;
    INTCON2bits.RBPU = 0;
    TRISEbits.PSPMODE = 0;
    LATDbits.LATD3 = 0;
    TRISDbits.TRISD3 = 0;
}

static void UART_Initialize(void)
{
    TRISCbits.TRISC6 = 1;
    TRISCbits.TRISC7 = 1;
    RCSTA = 0; TXSTA = 0; BAUDCON = 0;
    TXSTAbits.BRGH = 1;
    BAUDCONbits.BRG16 = 1;
    SPBRGH = 0; SPBRG = 207;
    RCSTAbits.SPEN = 1;
    TXSTAbits.TXEN = 1;
    RCSTAbits.CREN = 1;
    PIE1bits.TXIE = 0;
    PIE1bits.RCIE = 0;
}

static void UART_Write(uint8_t c)
{
    while (!PIR1bits.TXIF) {}
    TXREG = c;
}

static void Timer0_Reload(void)
{
    // 8 MHz / 4 / 8 = 250 kHz; 250 counts = 1 ms nominal.
    TMR0H = 0xFF;
    TMR0L = 0x06;
    INTCONbits.TMR0IF = 0;
}

static void Interrupt_Initialize(void)
{
    INTCON2bits.INTEDG0 = 0;
    INTCON2bits.INTEDG1 = 0;
    INTCON2bits.INTEDG2 = 0;
    INTCONbits.INT0IF = 0;
    INTCON3bits.INT1IF = 0;
    INTCON3bits.INT2IF = 0;
    INTCONbits.INT0IE = 1;
    INTCON3bits.INT1IE = 1;
    INTCON3bits.INT2IE = 1;
    T0CON = 0x02; // 16-bit, internal clock, prescale 1:8, off
    Timer0_Reload();
    INTCONbits.TMR0IE = 1;
    T0CONbits.TMR0ON = 1;
    INTCONbits.GIE = 1;
}

static void Request_Stop(void)
{
    stop_active = true;
    pending_stop = true;
    pending_button = 0;
    pending_keep = false;
    repeat_count = 0;
    keep_count = 0;
}

static void Request_Button(uint8_t c)
{
    if (!stop_active && !pending_stop) {
        pending_button = c;
        pending_keep = false;
        keep_count = 0;
    }
}

static void Button_Tick(void)
{
    uint8_t raw = Read_Button();
    LATDbits.LATD3 = (raw != 0);
    if (raw == CMD_STOP && !stop_active) Request_Stop();

    if (raw != previous_button) {
        previous_button = raw;
        debounce_count = 0;
    } else if (debounce_count < DEBOUNCE_TICKS) {
        debounce_count++;
    }

    if (debounce_count >= DEBOUNCE_TICKS) {
        if (raw != stable_button) {
            stable_button = raw;
            repeat_count = 0;
            if (raw == CMD_UP || raw == CMD_DOWN) Request_Button(raw);
        }
        if (raw == 0 && stable_button == 0) {
            stop_active = false;
            button_active = false;
            repeat_count = 0;
            return;
        }
    }

    if (stop_active) {
        if (++repeat_count >= REPEAT_TICKS) Request_Stop();
    } else if (raw == stable_button &&
               (raw == CMD_UP || raw == CMD_DOWN)) {
        if (++repeat_count >= REPEAT_TICKS) {
            repeat_count = 0;
            Request_Button(raw);
        }
    } else {
        repeat_count = 0;
    }
}

void __interrupt() ISR(void)
{
    bool edge = false;
    if (INTCONbits.INT0IE && INTCONbits.INT0IF) {
        INTCONbits.INT0IF = 0; edge = true;
    }
    if (INTCON3bits.INT1IE && INTCON3bits.INT1IF) {
        INTCON3bits.INT1IF = 0; edge = true;
    }
    if (INTCON3bits.INT2IE && INTCON3bits.INT2IF) {
        INTCON3bits.INT2IF = 0; edge = true;
    }
    if (edge) {
        button_active = true;
        if (Read_Button() == CMD_STOP && !stop_active) Request_Stop();
    }
    if (INTCONbits.TMR0IE && INTCONbits.TMR0IF) {
        Timer0_Reload();
        if (button_active) Button_Tick();
        if (++adc_ticks >= ADC_SAMPLE_TICKS) { adc_ticks=0; adc_due=true; }
        if (adc_age < ADC_REFRESH_TICKS) adc_age++;
        if (!stop_active && ++keep_count >= KEEP_TICKS) {
            keep_count = 0;
            pending_keep = true;
        }
    }
}

static bool Valid_Command(uint8_t c)
{
    if (c >= '0' && c <= '9') return true;
    switch (c) {
        case 'Q': case 'A': case 'Z':
        case 'W': case 'S': case 'X':
        case 'E': case 'D': case 'C':
        case 'R': case 'F': case 'V':
        case 'I': case 'M':
        case 'U': case 'J': case '+': case '-': case 'H':
        case 'T': case 'P': case 'K': case '.': case '/': return true;
        default: return false;
    }
}

// No UART waits inside the ISR. Non-stop lines are never interleaved.
static void Service_UART(void) {
    static uint8_t key=0;
    static bool have_key=false;
    static uint8_t stop_suffix=0;
    bool sample_due=false;
    uint16_t raw=0;
    if(RCSTAbits.OERR) {
        RCSTAbits.CREN=0; RCSTAbits.CREN=1;
        INTCONbits.GIE=0;
        pending_stop=true; pending_button=0; pending_keep=false;
        INTCONbits.GIE=1;
        have_key=false;
    }
    /* Immediate keyboard commands: RC7 must be connected ONLY to the
     * USB-UART TX (keyboard). Disconnect HC-05 TXD from RC7.
     * Bluetooth telemetry is NOT safe to feed into this single-byte parser.
     * USB-UART RX can separately monitor HC-05 TXD or PIC TX.
     * Ignore CR/LF. No Enter is required. */
    if(PIR1bits.RCIF && (!have_key || stop_active)) {
        bool bad=RCSTAbits.FERR;
        uint8_t v=RCREG;
        if(bad || v=='!' || v=='0') {
            INTCONbits.GIE=0;
            pending_stop=true; pending_button=0; pending_keep=false;
            INTCONbits.GIE=1;
            have_key=false;
        } else if(!stop_active) {
            if(v>='a' && v<='z') v-='a'-'A';
            if(Valid_Command(v)) { key=v; have_key=true; }
        }
    }
    // Claim a sample request atomically; ADC conversions run with IRQ enabled.
    INTCONbits.GIE=0;
    if(adc_mode && adc_due && tx_pos==tx_len && !have_key && !pending_button &&
       !pending_stop && !stop_active && !stop_suffix) {
        adc_due=false; sample_due=true;
    }
    INTCONbits.GIE=1;
    if(sample_due) raw=ADC_Average();

    INTCONbits.GIE=0;
    if(Read_Button()==CMD_STOP && !stop_active) Request_Stop();
    if(stop_active || pending_stop) {
        adc_mode=false; adc_sent=false; cancel_frame(); have_key=false;
    }
    if(PIR1bits.TXIF) {
        if(pending_stop) {
            // ! interrupts a partial line. Finish its CRLF before new commands.
            TXREG='!'; stop_suffix=2;
            pending_stop=false; pending_button=0; pending_keep=false;
            keep_count=0; adc_mode=false; adc_sent=false;
            cancel_frame(); have_key=false;
        } else if(stop_suffix) {
            TXREG=(stop_suffix==2)?'\r':'\n'; --stop_suffix;
        } else if(!stop_active) {
            if(tx_pos==tx_len) {
                if(have_key && key=='/') {
                    adc_mode=false; adc_sent=false;
                    Command_Frame(key); have_key=false; pending_button=0;
                } else if(pending_button) {
                    adc_mode=false; adc_sent=false;
                    Command_Frame(pending_button); pending_button=0;
                } else if(have_key) {
                    if(key=='.') {
                        adc_mode=true; adc_sent=false; adc_due=true;
                        adc_ticks=0; adc_age=ADC_REFRESH_TICKS;
                    } else if(key!='P' && key!='T' && key!='K' && key!='I' && key!='M') {
                        adc_mode=false; adc_sent=false;
                    }
                    if(key!='K' || !adc_mode) Command_Frame(key);
                    have_key=false;
                } else if(sample_due && adc_mode && ADC_Should_Send(raw,adc_age)) {
                    ADC_Frame(raw); adc_age=0;
                } else if(pending_keep) {
                    pending_keep=false;
                    if(!adc_mode) Command_Frame('K');
                }
            }
            if(tx_pos<tx_len) {
                TXREG=tx_frame[tx_pos++]; keep_count=0; pending_keep=false;
            }
        }
    } else if(sample_due && adc_mode) {
        // TXREG busy: retry sampling once it is available.
        adc_due=true;
    }
    INTCONbits.GIE=1;
}

void main(void)
{
    SYSTEM_Initialize();
    UART_Initialize();
    ADC_Initialize();
    for (uint8_t i = 0; i < 3U; i++) {
        LATDbits.LATD3 = 1; __delay_ms(200);
        LATDbits.LATD3 = 0; __delay_ms(200);
    }
    RCSTAbits.CREN = 0;
    RCSTAbits.CREN = 1;
    UART_Write('!'); UART_Write('\r'); UART_Write('\n');
    Interrupt_Initialize();
    while (1) Service_UART();
}
